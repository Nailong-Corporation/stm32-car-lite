set confirm off
set pagination off
set width 0
set print elements 0
set print pretty off
target extended-remote :3333
monitor halt

printf "=== run state ===\n"
p g_diagnostics.control_count
p g_diagnostics.last_sample_ms
p g_diagnostics.state
p g_diagnostics.stop_reason
p g_diagnostics.start_result
p g_diagnostics.start_request_count
p g_diagnostics.route_state
p g_diagnostics.route_failure
p g_diagnostics.route_index
p g_diagnostics.route_junctions_seen
p g_diagnostics.route_progress_cm
p g_diagnostics.distance_cm

printf "=== heading sources ===\n"
p g_diagnostics.heading_rad
p g_diagnostics.heading_source
p g_diagnostics.heading_fallback_reason
p g_diagnostics.heading_fallback_ms
p follow.heading_source
p follow.heading_fallback_reason
p follow.heading_fallback_ms
p follow.imu_heading_offset_rad
p follow.imu_heading_last_rad
p follow.imu_heading_last_valid
p follow.imu_fault_streak
p follow.imu_sample_state
p follow.odometry.heading_rad
p follow.odometry.primed

printf "=== imu driver state ===\n"
p imu.ready
p imu.init_failure_stage
p imu.address_7bit
p imu.heading_rad
p imu.gyro_z_raw
p imu.gyro_z_bias_lsb
p imu.gyro_z_calibration_span_lsb
p imu.gyro_z_calibration_central_span_lsb
p imu.update_result
p imu.update_fail_streak
p imu.update_ok_count
p imu.update_stale_count
p imu.update_fault_count
p imu.update_retry_count
p imu.update_stale_s
p imu.last_i2c_status
p imu.last_i2c_error
p imu.last_who_am_i
p imu.bus_recovery_count
p imu.bus_line_mask

printf "=== published diagnostics ===\n"
p g_diagnostics.imu_enabled
p g_diagnostics.imu_ready
p g_diagnostics.imu_sample_state
p g_diagnostics.imu_fault_streak
p g_diagnostics.imu_ok_count
p g_diagnostics.imu_stale_count
p g_diagnostics.imu_fault_count
p g_diagnostics.imu_retry_count
p g_diagnostics.imu_gyro_z_raw
p g_diagnostics.imu_last_i2c_status
p g_diagnostics.imu_last_i2c_error

printf "=== safety / timing ===\n"
p g_diagnostics.pitch_deg
p g_diagnostics.pitch_over_threshold_ms
p g_diagnostics.pitch_stop_latched
p g_diagnostics.pitch_monitor_available
p imu.pitch_guard.pitch_deg
p imu.pitch_guard.tripped
p imu.pitch_guard.above_threshold_s
p imu.pitch_guard.can_restart
p g_diagnostics.task_duration_us
p g_diagnostics.task_overrun_peak_us
p g_diagnostics.task_timing_fault_us

printf "=== line follow / lane ===\n"
p follow.state
p follow.base
p g_diagnostics.line_mask
p g_diagnostics.raw_mask
p g_diagnostics.position
p follow.command

printf "=== compact imu struct (raw bytes) ===\n"
p imu

monitor resume
detach
quit
