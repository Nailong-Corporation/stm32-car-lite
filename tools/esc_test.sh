#!/bin/sh
# 负压无刷风扇 (PB11 / TIM2_CH4) 在线测试脚本：
#   - 软启动至指定脉宽并持续保持，车轮全程停转；
#   - 按 Ctrl+C 立即将油门归零 (1000 us) 并恢复 MCU 运行。
#
# 用法：
#   sh tools/esc_test.sh          # 默认 1150 us (15% 油门)
#   sh tools/esc_test.sh 1200     # 指定脉宽 1200 us (20% 油门，范围 1000..1800)
#   sh tools/esc_test.sh 10%      # 按百分比指定油门 (0%..80%)
set -eu

RAW_ARG="${1:-1150}"
case "$RAW_ARG" in
    *%)
        PCT="${RAW_ARG%\%}"
        case "$PCT" in
            ''|*[!0-9]*) echo "错误：无效百分比 '$RAW_ARG'（示例：10% 或 1150）" >&2; exit 2 ;;
        esac
        if [ "$PCT" -gt 80 ]; then
            echo "错误：为安全起见，测试油门上限为 80%（1800 us）" >&2
            exit 2
        fi
        TARGET_US=$((1000 + PCT * 10))
        ;;
    *)
        case "$RAW_ARG" in
            ''|*[!0-9]*) echo "错误：无效脉宽 '$RAW_ARG'（示例：1150 或 15%）" >&2; exit 2 ;;
        esac
        TARGET_US="$RAW_ARG"
        ;;
esac

if [ "$TARGET_US" -lt 1000 ] || [ "$TARGET_US" -gt 1800 ]; then
    echo "错误：脉宽超出安全测试范围 [1000, 1800] us：$TARGET_US" >&2
    exit 2
fi

OPENOCD=$(command -v openocd 2>/dev/null || echo "$HOME/.platformio/packages/tool-openocd/bin/openocd")
if [ ! -x "$OPENOCD" ]; then
    echo "错误：未找到 openocd，请先安装或确认 PlatformIO 工具链路径。" >&2
    exit 1
fi

PID=""
CLEANED=0

cleanup() {
    if [ "$CLEANED" -eq 1 ]; then
        return
    fi
    CLEANED=1
    printf '\n正在停止负压风扇并恢复 1000 us 零油门...\n'
    if [ -n "$PID" ] && kill -0 "$PID" 2>/dev/null; then
        kill "$PID" 2>/dev/null || true
        wait "$PID" 2>/dev/null || true
    fi
    "$OPENOCD" -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f1x.cfg \
        -c 'init; halt; mww 0x40000040 1000; mww 0x40003000 0xAAAA; resume; shutdown' \
        >/dev/null 2>&1 || true
    printf '已停止（CCR4=1000 us）。\n'
}

trap 'cleanup; exit 0' INT TERM

PCT_SHOW=$(( (TARGET_US - 1000) / 10 ))
printf '启动负压测试：目标 PB11(TIM2_CH4) = %u us (%u%% 油门)，车轮保持停转。\n' "$TARGET_US" "$PCT_SHOW"
printf '按 Ctrl+C 立即停止。\n'

"$OPENOCD" -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f1x.cfg -c "
init
halt
set cr1 [mrw 0x40000000]
set arr [mrw 0x4000002C]
if {(\$cr1 & 1) != 1 || \$arr != 19999} {
    echo [format {ABORT: TIM2 未就绪 (CR1=0x%08x ARR=%u)，请确认已烧录 ESC_ENABLED=1 固件} \$cr1 \$arr]
    resume
    shutdown
    exit 1
}
set cur 1000
set target $TARGET_US
while {\$cur < \$target} {
    set cur [expr {\$cur + 40}]
    if {\$cur > \$target} { set cur \$target }
    mww 0x40000040 \$cur
    mww 0x40003000 0xAAAA
    after 150
}
echo [format {ESC RUNNING: CCR4=%u us (%u%%) — 按 Ctrl+C 停止} \$target $PCT_SHOW]
while {1} {
    mww 0x40003000 0xAAAA
    after 200
}
" &
PID=$!
wait "$PID" || true
cleanup
