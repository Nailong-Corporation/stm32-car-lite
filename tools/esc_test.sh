#!/bin/sh
# 负压无刷风扇 (PA15 / TIM2_CH1) 在线测试脚本：
#   - 软启动至指定脉宽并持续保持，车轮全程停转；
#   - 按 Ctrl+C 立即将油门归零 (1000 us) 并恢复 MCU 运行。
#
# 用法：
#   sh tools/esc_test.sh          # 默认 1150 us (15% 油门)
#   sh tools/esc_test.sh 1200     # 指定脉宽 1200 us (20% 油门，范围 1000..1400)
#   sh tools/esc_test.sh 10%      # 按百分比指定油门 (0%..40%)
set -eu

RAW_ARG="${1:-1150}"
case "$RAW_ARG" in
    *%)
        PCT="${RAW_ARG%\%}"
        case "$PCT" in
            ''|*[!0-9]*) echo "错误：无效百分比 '$RAW_ARG'（示例：10% 或 1150）" >&2; exit 2 ;;
        esac
        # 去掉前导 0，避免 POSIX sh 将 08/09 当作非法八进制
        while [ "${#PCT}" -gt 1 ] && [ "${PCT#0}" != "$PCT" ]; do
            PCT="${PCT#0}"
        done
        if [ "${#PCT}" -gt 2 ] || [ "$PCT" -gt 40 ]; then
            echo "错误：测试油门上限为 40%（1400 us）" >&2
            exit 2
        fi
        TARGET_US=$((1000 + PCT * 10))
        ;;
    *)
        case "$RAW_ARG" in
            ''|*[!0-9]*) echo "错误：无效脉宽 '$RAW_ARG'（示例：1150 或 15%）" >&2; exit 2 ;;
        esac
        while [ "${#RAW_ARG}" -gt 1 ] && [ "${RAW_ARG#0}" != "$RAW_ARG" ]; do
            RAW_ARG="${RAW_ARG#0}"
        done
        TARGET_US="$RAW_ARG"
        ;;
esac

if [ "${#TARGET_US}" -ne 4 ] || [ "$TARGET_US" -lt 1000 ] || [ "$TARGET_US" -gt 1400 ]; then
    echo "错误：脉宽超出安全测试范围 [1000, 1400] us：$TARGET_US" >&2
    exit 2
fi

OPENOCD=$(command -v openocd 2>/dev/null || echo "$HOME/.platformio/packages/tool-openocd/bin/openocd")
if [ ! -x "$OPENOCD" ]; then
    echo "错误：未找到 openocd，请先安装或确认 PlatformIO 工具链路径。" >&2
    exit 1
fi

TMP_DIR=$(mktemp -d "${TMPDIR:-/tmp}/esc_test.XXXXXX")
RUN_FLAG="$TMP_DIR/running"
STOP_FLAG="$TMP_DIR/stop"
PID=""
CLEANED=0
INTERRUPTED=0
OPENOCD_RC=0

wait_for_openocd_exit() {
    local_i=0
    while [ "$local_i" -lt 20 ]; do
        if ! kill -0 "$PID" 2>/dev/null; then
            return 0
        fi
        sleep 0.1
        local_i=$((local_i + 1))
    done
    return 1
}

fallback_stop_esc() {
    "$OPENOCD" -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f1x.cfg \
        -c 'if {[catch {gdb port disabled}]} { catch {gdb_port disabled} }' \
        -c 'if {[catch {telnet port disabled}]} { catch {telnet_port disabled} }' \
        -c 'if {[catch {tcl port disabled}]} { catch {tcl_port disabled} }' \
        -c 'init; halt; mww 0x40000034 1000; mww 0x40003000 0xAAAA; resume; shutdown' \
        >/dev/null 2>&1 || true
}

cleanup() {
    if [ "$CLEANED" -eq 1 ]; then
        return
    fi
    CLEANED=1
    : > "$STOP_FLAG"
    if [ -n "$PID" ] && kill -0 "$PID" 2>/dev/null; then
        if [ -f "$RUN_FLAG" ] || [ "$INTERRUPTED" -eq 1 ]; then
            printf '\n正在停止负压风扇并恢复 1000 us 零油门...\n'
        fi
        if ! wait_for_openocd_exit; then
            kill -KILL "$PID" 2>/dev/null || true
            wait "$PID" 2>/dev/null || true
            if [ -f "$RUN_FLAG" ]; then
                fallback_stop_esc
            fi
        else
            wait "$PID" 2>/dev/null || OPENOCD_RC=$?
            if [ -f "$RUN_FLAG" ] && [ "$OPENOCD_RC" -ne 0 ]; then
                fallback_stop_esc
            fi
        fi
        if [ -f "$RUN_FLAG" ]; then
            printf '已停止（CCR1=1000 us）。\n'
        fi
    elif [ -f "$RUN_FLAG" ]; then
        if [ "$INTERRUPTED" -eq 1 ] || [ "$OPENOCD_RC" -ne 0 ]; then
            printf '\n正在停止负压风扇并恢复 1000 us 零油门...\n'
            fallback_stop_esc
            printf '已停止（CCR1=1000 us）。\n'
        fi
    fi
    rm -rf "$TMP_DIR"
}

trap 'INTERRUPTED=1; cleanup; exit 0' INT TERM

PCT_SHOW=$(( (TARGET_US - 1000) / 10 ))
printf '启动负压测试：目标 PA15(TIM2_CH1) = %u us (%u%% 油门)，车轮保持停转。\n' "$TARGET_US" "$PCT_SHOW"
printf '按 Ctrl+C 立即停止。\n'

ESC_TEST_TARGET_US="$TARGET_US" \
ESC_TEST_PCT_SHOW="$PCT_SHOW" \
ESC_TEST_RUN_FLAG="$RUN_FLAG" \
ESC_TEST_STOP_FLAG="$STOP_FLAG" \
"$OPENOCD" -f interface/cmsis-dap.cfg -c "transport select swd" -f target/stm32f1x.cfg -c '
if {[catch {gdb port disabled}]} { catch {gdb_port disabled} }
if {[catch {telnet port disabled}]} { catch {telnet_port disabled} }
if {[catch {tcl port disabled}]} { catch {tcl_port disabled} }

set target $env(ESC_TEST_TARGET_US)
set pct $env(ESC_TEST_PCT_SHOW)
set run_flag $env(ESC_TEST_RUN_FLAG)
set stop_flag $env(ESC_TEST_STOP_FLAG)

init
halt
if {[file exists $stop_flag]} {
    resume
    shutdown
}

set cr1 [mrw 0x40000000]
set ccmr1 [mrw 0x40000018]
set ccer [mrw 0x40000020]
set psc [mrw 0x40000028]
set arr [mrw 0x4000002C]
set init_ccr [mrw 0x40000034]
set mapr [mrw 0x40010004]
set pb_odr [mrw 0x40010C0C]

if {($cr1 & 1) != 1 || $psc != 63 || ($ccer & 0x0003) != 0x0001 || ($ccmr1 & 0x0073) != 0x0060 || ($mapr & 0x300) != 0x100 || $arr < 2100 || $arr > 20000 || $arr <= $target} {
    echo [format {ABORT: TIM2_CH1(PA15) 未就绪 (CR1=0x%08x PSC=%u ARR=%u CCER=0x%08x CCMR1=0x%08x MAPR=0x%08x)，请确认已烧录包含 esc_init() 的固件} $cr1 $psc $arr $ccer $ccmr1 $mapr]
    resume
    shutdown error
}
if {($pb_odr & 0x0020) != 0} {
    echo [format {ABORT: MOTOR_STBY(PB5) 为高电平 (GPIOB_ODR=0x%08x)，车轮驱动未停机，拒绝执行风扇测试} $pb_odr]
    resume
    shutdown error
}
if {$init_ccr == 1500} {
    echo {ABORT: 检测到 CCR1=1500 us（双向电调中位解锁），本测试脚本仅适用于单向 BLHeli_S 1000 us 解锁固件}
    resume
    shutdown error
}

close [open $run_flag w]
set pwm_hz [expr {1000000 / ($arr + 1)}]
echo [format {TIM2 就绪 (PWM=%u Hz, ARR=%u, 初始 CCR1=%u us)，开始软启动...} $pwm_hz $arr $init_ccr]

set cur 1000
if {$init_ccr > 1000 && $init_ccr < $target} {
    set cur $init_ccr
}
while {$cur < $target && ![file exists $stop_flag]} {
    set cur [expr {$cur + 40}]
    if {$cur > $target} { set cur $target }
    mww 0x40000034 $cur
    mww 0x40003000 0xAAAA
    after 150
}
if {![file exists $stop_flag]} {
    mww 0x40000034 $target
    mww 0x40003000 0xAAAA
    echo [format {ESC RUNNING: CCR1=%u us (%u%% @ %u Hz) — 按 Ctrl+C 停止} $target $pct $pwm_hz]
    while {![file exists $stop_flag]} {
        mww 0x40003000 0xAAAA
        after 100
    }
}

mww 0x40000034 1000
mww 0x40003000 0xAAAA
resume
shutdown
' &
PID=$!
wait "$PID" || OPENOCD_RC=$?
cleanup
if [ "${OPENOCD_RC}" -ne 0 ]; then
    echo "错误：电调在线测试未启动或异常退出（exit=${OPENOCD_RC}）。若探针被占用，请先运行 sh tools/free_dap.sh。" >&2
    exit "${OPENOCD_RC}"
fi
