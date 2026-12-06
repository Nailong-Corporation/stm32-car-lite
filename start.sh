#!/bin/sh
# 无线 CMSIS-DAP 连续发车脚本：
#   - 命令启动后在 10 秒内持续向 g_control_request 写入发车指令（默认每 100 ms 一次），
#     对抗无线 DAP 丢包；
#   - 全程不 halt、不 reset，通过 SWD 后台写入内存，不打断小车 2 ms 控制周期；
#   - 每次执行生成唯一 16 位批次号 (token << 16 | 1)，固件自动无视同一批次重复信号，
#     即使小车在 10 秒内已起步或中途停机也不会误触发二次发车。
#
# 用法：
#   ./start.sh              # 默认连续发送 10 秒
#   ./start.sh 10           # 指定发送时长（秒）
#   INTERVAL_MS=80 ./start.sh
#   RAW_START=1 ./start.sh  # 兼容旧固件：发送纯 0x00000001（无批次号）
set -eu

ROOT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
ELF="${ELF:-$ROOT_DIR/.pio/build/genericSTM32F103C8/firmware.elf}"
DURATION_S="${1:-10}"
INTERVAL_MS="${INTERVAL_MS:-100}"
ADAPTER_SPEED="${ADAPTER_SPEED:-1000}"
RAW_START="${RAW_START:-0}"

case "$DURATION_S" in
    ''|*[!0-9]*)
        echo "错误：发送时长必须为正整数秒，收到 '$DURATION_S'" >&2
        exit 2
        ;;
esac
if [ "$DURATION_S" -lt 1 ]; then
    echo "错误：发送时长必须 >= 1 秒" >&2
    exit 2
fi

case "$INTERVAL_MS" in
    ''|*[!0-9]*)
        echo "错误：INTERVAL_MS 必须为正整数毫秒，收到 '$INTERVAL_MS'" >&2
        exit 2
        ;;
esac
if [ "$INTERVAL_MS" -lt 20 ]; then
    INTERVAL_MS=20
fi

if [ ! -f "$ELF" ]; then
    echo "错误：未找到固件 ELF：$ELF（请先执行 pio run）" >&2
    exit 1
fi

NM=$(command -v arm-none-eabi-nm 2>/dev/null || echo "$HOME/.platformio/packages/toolchain-gccarmnoneeabi/bin/arm-none-eabi-nm")
if [ ! -x "$NM" ]; then
    echo "错误：未找到 arm-none-eabi-nm" >&2
    exit 1
fi

OPENOCD=$(command -v openocd 2>/dev/null || echo "$HOME/.platformio/packages/tool-openocd/bin/openocd")
if [ ! -x "$OPENOCD" ]; then
    echo "错误：未找到 openocd" >&2
    exit 1
fi

REQ_ADDR=$("$NM" "$ELF" | awk '$3 == "g_control_request" { print "0x" $1; exit }')
if [ -z "$REQ_ADDR" ]; then
    echo "错误：无法从 $ELF 解析符号 g_control_request" >&2
    exit 1
fi

NOW_S=$(date +%s)
if [ "$RAW_START" = "1" ]; then
    TOKEN=0
    CMD_HEX="0x00000001"
else
    TOKEN=$(( ((NOW_S * 251 + $$) % 65535) + 1 ))
    CMD_HEX=$(printf '0x%04x0001' "$TOKEN")
fi

END_S=$((NOW_S + DURATION_S))
OCD_PID=""
STOPPED=0
CLEANED=0
LOG_FILE=$(mktemp "${TMPDIR:-/tmp}/car_start_ocd.XXXXXX")

kill_ocd_now() {
    pid="$1"
    [ -n "$pid" ] || return 0
    if kill -0 "$pid" 2>/dev/null; then
        kill -TERM "$pid" 2>/dev/null || true
        i=0
        while [ "$i" -lt 3 ] && kill -0 "$pid" 2>/dev/null; do
            sleep 0.1
            i=$((i + 1))
        done
        if kill -0 "$pid" 2>/dev/null; then
            kill -KILL "$pid" 2>/dev/null || true
        fi
        wait "$pid" 2>/dev/null || true
    fi
}

cleanup() {
    if [ "$CLEANED" -eq 1 ]; then
        return 0
    fi
    CLEANED=1
    STOPPED=1
    kill_ocd_now "$OCD_PID"
    OCD_PID=""
    rm -f "$LOG_FILE"
}

on_interrupt() {
    trap - INT TERM EXIT
    cleanup
    printf '\n已立即停止发送并释放 DAP 与端口。\n'
    exit 130
}

trap 'on_interrupt' INT TERM
trap 'cleanup' EXIT

printf '开始无线连续发车：目标 %s = %s (token=%u)，持续 %u 秒（间隔 %u ms，非暂停 SWD 写入，按 Ctrl+C 立即停止）...\n' \
    "$REQ_ADDR" "$CMD_HEX" "$TOKEN" "$DURATION_S" "$INTERVAL_MS"

ATTEMPT=0
TOTAL_SENT=0
TOTAL_OK=0

while [ "$STOPPED" -eq 0 ]; do
    CUR_S=$(date +%s)
    REM_S=$((END_S - CUR_S))
    if [ "$REM_S" -le 0 ]; then
        break
    fi

    ATTEMPT=$((ATTEMPT + 1))
    LOOPS=$(( (REM_S * 1000) / INTERVAL_MS ))
    if [ "$LOOPS" -lt 1 ]; then
        LOOPS=1
    fi

    : > "$LOG_FILE"
    "$OPENOCD" \
        -c "gdb_port disabled" \
        -c "telnet_port disabled" \
        -c "tcl_port disabled" \
        -f interface/cmsis-dap.cfg \
        -c "transport select swd" \
        -f target/stm32f1x.cfg \
        -c "adapter speed $ADAPTER_SPEED" \
        -c "
init
set sent 0
set ok 0
for {set i 0} {\$i < $LOOPS} {incr i} {
    incr sent
    if {![catch {mww $REQ_ADDR $CMD_HEX}]} {
        incr ok
    }
    after $INTERVAL_MS
}
echo [format {START_BURST_STATS sent=%d ok=%d} \$sent \$ok]
shutdown
" >"$LOG_FILE" 2>&1 &
    OCD_PID=$!
    wait "$OCD_PID" || true
    OCD_PID=""
    [ "$STOPPED" -eq 0 ] || break

    STATS_LINE=$(grep "START_BURST_STATS" "$LOG_FILE" | tail -n 1 || true)
    if [ -n "$STATS_LINE" ]; then
        S_SENT=$(printf '%s\n' "$STATS_LINE" | sed -n 's/.*sent=\([0-9]*\).*/\1/p')
        S_OK=$(printf '%s\n' "$STATS_LINE" | sed -n 's/.*ok=\([0-9]*\).*/\1/p')
        TOTAL_SENT=$((TOTAL_SENT + ${S_SENT:-0}))
        TOTAL_OK=$((TOTAL_OK + ${S_OK:-0}))
    else
        # 连接阶段无线丢包或端口暂时不可用，在 10 秒窗口内自动重试
        if [ "$(date +%s)" -lt "$END_S" ]; then
            printf '[重连 #%u] 无线 DAP 连接抖动，剩余 %u 秒内继续重试...\n' "$ATTEMPT" "$REM_S"
            sleep 0.2
        fi
    fi
done

printf '无线发车发送结束：共连接 %u 次，累计发送 %u 次，写入成功 %u 次（token=%u）。\n' \
    "$ATTEMPT" "$TOTAL_SENT" "$TOTAL_OK" "$TOKEN"
if [ "$TOTAL_OK" -eq 0 ]; then
    echo "警告：10 秒内未确认任何一次成功写入，请检查无线 CMSIS-DAP 连接或运行 sh tools/free_dap.sh。" >&2
    exit 1
fi
