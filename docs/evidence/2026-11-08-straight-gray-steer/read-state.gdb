set confirm off
set pagination off
set print elements 8
target extended-remote :3333
printf "=== core ===\n"
p g_diagnostics.control_count
p g_diagnostics.last_sample_ms
p g_diagnostics.state
p g_diagnostics.observation
p g_diagnostics.raw_mask
p g_diagnostics.line_mask
p g_diagnostics.position
p g_diagnostics.route_state
p g_diagnostics.route_index
p g_diagnostics.heading_rad
p g_diagnostics.distance_cm
p g_diagnostics.left_target_cm_s
p g_diagnostics.right_target_cm_s
p g_diagnostics.left_speed_cm_s
p g_diagnostics.right_speed_cm_s
p g_diagnostics.button_press_count
p g_diagnostics.start_request_count
p g_diagnostics.start_result
p g_diagnostics.stop_reason
printf "=== follow ===\n"
p follow.state
p follow.abnormal
p follow.route.pose_mode
p follow.route.pose_cross_valid
p follow.route.pose_cross_cm
p follow.route.pose_cross_bar_cm
p follow.route.pose_seg_heading_rad
p follow.route.pose_bearing_rad
p follow.route.pose_gap_bar_cm
p follow.pid.integral
p follow.left_target_cm_s
p follow.right_target_cm_s
p follow.base
p follow.correction
monitor resume
detach
quit
