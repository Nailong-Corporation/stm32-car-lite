set confirm off
set pagination off
set width 0
set print elements 0
target extended-remote :3333
monitor halt

printf "=== diagnostics ===\n"
p g_diagnostics.control_count
p g_diagnostics.state
p g_diagnostics.stop_reason
p g_diagnostics.start_result
p g_diagnostics.route_state
p g_diagnostics.route_failure
p g_diagnostics.route_index
p g_diagnostics.route_junctions_seen
p g_diagnostics.distance_cm
p g_diagnostics.heading_rad
p g_diagnostics.route_turn_rad
p g_diagnostics.route_progress_cm
p g_diagnostics.observation
p g_diagnostics.line_mask
p g_diagnostics.position
p g_diagnostics.left_target_cm_s
p g_diagnostics.right_target_cm_s
p g_diagnostics.left_speed_cm_s
p g_diagnostics.right_speed_cm_s

printf "=== stop snapshot ===\n"
p g_diagnostics.stop_snapshot

printf "=== route turn state ===\n"
p follow.route.state
p follow.route.index
p follow.route.entry_heading
p follow.route.action_start_heading
p follow.route.entry_cm
p follow.route.turn_approach_cm
p follow.route.turn_approach_origin_cm
p follow.route.turn_approaching
p follow.route.pose_trigger_late_cm
p follow.route.corner_arc_complete
p follow.route.turn_capturing
p follow.route.line_exit_confirmed
p follow.route.turn_rewind_active
p follow.route.turn_rewind_pending
p follow.route.arc_progress_rad
p follow.route.arc_roll_cm
p follow.route.waypoint_x_cm[0]
p follow.route.waypoint_y_cm[0]
p follow.route.origin_cm
p follow.route.pose_gap_bar_cm
p follow.route.pose_cross_cm
p follow.odometry.heading_rad
p follow.odometry.distance_cm
p follow.imu_heading_offset_rad

printf "=== on-chip table rows ===\n"
p follow.route.steps[0]
p follow.route.steps[1]
p follow.route.steps[2]
p follow.route.steps[3]
p follow.route.steps[follow.route.index]
p follow.route.steps[follow.route.index-1]
p follow.route.steps[follow.route.index+1]
p follow.route.waypoint_x_cm[follow.route.index-1]
p follow.route.waypoint_y_cm[follow.route.index-1]
p follow.route.waypoint_x_cm[follow.route.index]
p follow.route.waypoint_y_cm[follow.route.index]
p follow.route.next_segment_origin_cm
p follow.route.clear_cm
p follow.route.entry_cm
p follow.route.phase_ms
p follow.route.capture_line_ms

printf "=== turn exit diagnostics ===\n"
p follow.turn_exit[0]
p follow.turn_exit[1]

printf "=== turn trace (last samples) ===\n"
p follow.turn_trace

p follow.route
p g_diagnostics
p follow.navigation_trace
dump binary memory docs/evidence/2026-11-11-upper-right-transistor/ram.bin 0x20000000 0x20005000
monitor resume
detach
quit
