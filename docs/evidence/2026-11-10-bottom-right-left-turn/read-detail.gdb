set confirm off
set pagination off
set width 0
set print elements 0
target extended-remote :3333
monitor halt
p follow.route
p follow.route.steps[7]
p follow.navigation_trace
p follow.turn_yaw_rate_rad_s
monitor resume
detach
quit
