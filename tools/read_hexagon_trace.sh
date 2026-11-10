#!/bin/sh
# 只读：读取环岛相关状态 + 紧凑导航轨迹（不导出/比对 Flash）。
set -e
cd "$(dirname "$0")/.."
OUT="${1:-${TMPDIR:-/tmp}/car_hexagon_trace.txt}"
ELF=.pio/build/genericSTM32F103C8/firmware.elf
sh tools/free_dap.sh --check >/dev/null 2>&1 || {
    echo "CMSIS-DAP 不可用，先运行: sh tools/free_dap.sh"; exit 1; }
LOG=${TMPDIR:-/tmp}/car_hexagon_ocd.log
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
grep -q "Listening on port 3333" "$LOG" || { echo "openocd 未就绪"; tail -8 "$LOG"; exit 1; }
arm-none-eabi-gdb -q -batch -x tools/read-hexagon-trace.gdb "$ELF" >"$OUT" 2>&1 || {
    echo "gdb 读取失败："; tail -30 "$OUT"; exit 1; }
cat "$OUT"
