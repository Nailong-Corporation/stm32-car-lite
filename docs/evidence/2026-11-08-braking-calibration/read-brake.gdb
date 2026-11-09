set confirm off
set pagination off
set print elements 8
target extended-remote :3333
printf "=== brake calibration (read AFTER the car has fully stopped) ===\n"
printf "-- this run's worst measured decel (negative, cm/s^2) --\n"
p g_diagnostics.braking_accel_min_cm_s2
p g_diagnostics.braking_accel_cm_s2
printf "-- stop snapshot (state at the moment STOP was latched) --\n"
p g_diagnostics.stop_snapshot.valid
p g_diagnostics.stop_snapshot.reason
p g_diagnostics.stop_snapshot.state_before_stop
p g_diagnostics.stop_snapshot.route_state
p g_diagnostics.stop_snapshot.distance_cm
p g_diagnostics.stop_snapshot.left_speed_cm_s
p g_diagnostics.stop_snapshot.right_speed_cm_s
p g_diagnostics.stop_snapshot.braking_accel_cm_s2
p g_diagnostics.stop_snapshot.braking_required_cm_s2
printf "-- final odometry distance after coasting to rest --\n"
p g_diagnostics.distance_cm
p g_diagnostics.left_speed_cm_s
p g_diagnostics.right_speed_cm_s
p g_diagnostics.state
p g_diagnostics.stop_reason
printf "-- reference: route/cruise context --\n"
p g_diagnostics.route_state
p g_diagnostics.route_index
p g_diagnostics.left_target_cm_s
p g_diagnostics.right_target_cm_s
monitor resume
detach
quit
