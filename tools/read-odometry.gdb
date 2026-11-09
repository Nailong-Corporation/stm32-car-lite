set confirm off
set pagination off
set width 0
set print elements 0
target extended-remote :3333
monitor halt
printf "=== identity: flash dump for sha256 check (64000 B) ===\n"
dump binary memory /tmp/car_flash_dump.bin 0x08000000 0x08010000
printf "=== state ===\n"
p g_diagnostics.state
p g_diagnostics.stop_reason
p g_diagnostics.control_count
p g_diagnostics.interval_ms
p g_diagnostics.odometry_ready
p g_diagnostics.encoder_control_enabled
p g_diagnostics.heading_source
p g_diagnostics.distance_cm
p g_diagnostics.left_encoder
p g_diagnostics.right_encoder
printf "=== odometry calibration actually compiled in ===\n"
p follow.odometry.calibration.left_diameter_cm
p follow.odometry.calibration.right_diameter_cm
p follow.odometry.calibration.left_counts_per_rev
p follow.odometry.calibration.right_counts_per_rev
p follow.odometry.calibration.track_cm
p follow.odometry.calibration.left_sign
p follow.odometry.calibration.right_sign
p follow.odometry.calibration.confirmed
p follow.odometry.left_cm_per_count
p follow.odometry.right_cm_per_count
printf "=== accumulated odometry (since boot) ===\n"
p follow.odometry.left_distance_cm
p follow.odometry.right_distance_cm
p follow.odometry.distance_cm
p follow.odometry.heading_rad
p follow.odometry.previous.left
p follow.odometry.previous.right
p follow.odometry.left_delta
p follow.odometry.right_delta
p follow.odometry.left_speed_cm_s
p follow.odometry.right_speed_cm_s
p follow.odometry.ready
p follow.odometry.primed
printf "=== pose (wheel-axis mid point, cm) ===\n"
p follow.odometry.x_cm
p follow.odometry.y_cm
p follow.odometry.sensor_x_cm
p follow.odometry.sensor_y_cm
p follow.odometry.sensor_distance_cm
monitor resume
detach
quit
