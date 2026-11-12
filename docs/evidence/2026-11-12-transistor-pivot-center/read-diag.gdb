set confirm off
set pagination off
set width 0
set print elements 0
set print pretty off
target extended-remote :3333
monitor halt
dump binary memory docs/evidence/2026-11-12-transistor-pivot-center/ram.bin 0x20000000 0x20005000
p g_diagnostics
p follow.route
p follow.odometry
p follow.turn_exit
p follow.turn_trace
p follow.navigation_trace
p follow.route.steps[follow.route.index]
p follow.route.steps[follow.route.index-1]
p follow.route.steps[follow.route.index+1]
monitor resume
detach
quit
