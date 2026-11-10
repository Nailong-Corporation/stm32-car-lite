set confirm off
set pagination off
set width 0
set print elements 0
target extended-remote :3333
monitor halt
p g_diagnostics
p follow.route
p follow.route.steps[8]
p follow.route.steps[9]
p follow.odometry
p follow.turn_trace
p follow.navigation_trace
p follow.turn_yaw_rate_rad_s
monitor resume
detach
quit
