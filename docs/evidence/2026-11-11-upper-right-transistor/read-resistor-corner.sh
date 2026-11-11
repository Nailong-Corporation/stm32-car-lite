#!/bin/sh
# 只读：openocd -> gdb（halt -> 读转弯/停车诊断 -> resume -> detach）-> 关闭 openocd。
# 不复位、不烧录、不写内存、不操作电机。用法：sh tools/read_turn_state.sh [输出文件]
set -e

OUT="${1:-${TMPDIR:-/tmp}/car_turn_state.txt}"
ELF=docs/evidence/2026-11-11-upper-right-transistor/read-time.elf
[ -f "$ELF" ] || { echo "缺少 $ELF，先 pio run"; exit 1; }

# Adapter-only check was run separately with visible output.

LOG=${TMPDIR:-/tmp}/car_turn_ocd.log
: > "$LOG"
openocd -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg -c "adapter speed 500" >"$LOG" 2>&1 &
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

arm-none-eabi-gdb -q -batch -x docs/evidence/2026-11-11-upper-right-transistor/read-resistor-corner.gdb "$ELF" >"$OUT" 2>&1 || {
    echo "gdb 读取失败："; tail -30 "$OUT"; exit 1; }
cat "$OUT"
