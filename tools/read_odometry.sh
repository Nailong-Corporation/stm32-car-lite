#!/bin/sh
# 只读：openocd -> gdb（halt/读 odometry+flash dump/resume/detach）-> 关闭 openocd。
# 不复位、不烧录、不写内存、不操作电机。用法：sh tools/read_odometry.sh [输出文件]
set -e
cd "$(dirname "$0")/.."
OUT="${1:-${TMPDIR:-/tmp}/car_odometry_read.txt}"
ELF=.pio/build/genericSTM32F103C8/firmware.elf
BIN=.pio/build/genericSTM32F103C8/firmware.bin
[ -f "$ELF" ] || { echo "缺少 $ELF，先 pio run"; exit 1; }

sh tools/free_dap.sh --check >/dev/null 2>&1 || {
    echo "CMSIS-DAP 不可用，先运行: sh tools/free_dap.sh"; exit 1; }

LOG=${TMPDIR:-/tmp}/car_odom_ocd.log
: > "$LOG"
openocd -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg -c "adapter speed 1000" >"$LOG" 2>&1 &
OCD=$!
cleanup() { kill "$OCD" 2>/dev/null || true; wait "$OCD" 2>/dev/null || true; }
trap cleanup EXIT INT TERM
i=0
while [ "$i" -lt 50 ]; do
    grep -q "Listening on port 3333" "$LOG" && break
    sleep 0.2; i=$((i+1))
done
if ! grep -q "Listening on port 3333" "$LOG"; then
    echo "openocd 未就绪："; tail -8 "$LOG"; exit 1
fi

arm-none-eabi-gdb -q -batch -x tools/read-odometry.gdb "$ELF" >"$OUT" 2>&1 || {
    echo "gdb 读取失败："; tail -20 "$OUT"; exit 1; }
cat "$OUT"

# flash 与本地 firmware.bin 比对：确认 RAM 可以用本地 ELF 解释。
if [ -f /tmp/car_flash_dump.bin ] && [ -f "$BIN" ]; then
    N=$(wc -c < "$BIN" | tr -d ' ')
    dd if=/tmp/car_flash_dump.bin of=/tmp/car_flash_head.bin bs=1 count="$N" 2>/dev/null
    A=$(shasum -a 256 /tmp/car_flash_head.bin | awk '{print $1}')
    B=$(shasum -a 256 "$BIN" | awk '{print $1}')
    echo "=== flash vs local firmware.bin ($N B) ==="
    echo "on-chip: $A"
    echo "local  : $B"
    [ "$A" = "$B" ] && echo "IDENTICAL" || echo "MISMATCH"
fi
