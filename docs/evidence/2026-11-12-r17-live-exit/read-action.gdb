set confirm off
set pagination off
set width 0
target extended-remote :3333
monitor halt
x/wx 0x40010c0c
p g_diagnostics.state
p g_diagnostics.control_count
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/action-live.bin 0x08008200 0x08008410
monitor resume
detach
quit
