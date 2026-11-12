set confirm off
set pagination off
set width 0
target extended-remote :3333
monitor halt
printf "=== STBY ODR before read ===\n"
x/wx 0x40010c0c
if ((*(unsigned int*)0x40010c0c) & 32) != 0
monitor resume
detach
quit 2
end
p g_diagnostics.state
p g_diagnostics.stop_reason
p g_diagnostics.control_count
monitor resume
monitor sleep 25
monitor halt
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/ram-0.bin 0x20000000 0x20000800
monitor resume
monitor sleep 25
monitor halt
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/ram-2048.bin 0x20000800 0x20001000
monitor resume
monitor sleep 25
monitor halt
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/ram-4096.bin 0x20001000 0x20001800
monitor resume
monitor sleep 25
monitor halt
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/ram-6144.bin 0x20001800 0x20002000
monitor resume
monitor sleep 25
monitor halt
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/ram-8192.bin 0x20002000 0x20002800
monitor resume
monitor sleep 25
monitor halt
dump binary memory /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-12-r17-live-exit/ram-10240.bin 0x20002800 0x20003000
monitor resume
p g_diagnostics.state
p g_diagnostics.stop_reason
p g_diagnostics.control_count
x/wx 0x40010c0c
monitor resume
detach
quit
