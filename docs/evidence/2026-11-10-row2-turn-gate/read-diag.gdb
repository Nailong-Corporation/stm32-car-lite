set confirm off
set pagination off
set width 0
set print elements 0
set print pretty off
target extended-remote :3333
monitor halt

printf "=== diagnostics ===\n"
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
p g_diagnostics.route_elapsed_ms
p g_diagnostics.distance_cm
p g_diagnostics.heading_rad
p g_diagnostics.route_candidate_samples
p g_diagnostics.route_candidate_kind
p g_diagnostics.route_last_confirmed_kind
p g_diagnostics.route_candidate_reject
p g_diagnostics.route_candidate_sides
p g_diagnostics.route_turn_rad
p g_diagnostics.observation
p g_diagnostics.line_mask
p g_diagnostics.raw_mask
p g_diagnostics.position
p g_diagnostics.left_target_cm_s
p g_diagnostics.right_target_cm_s
p g_diagnostics.left_speed_cm_s
p g_diagnostics.right_speed_cm_s

printf "=== stop snapshot ===\n"
p g_diagnostics.stop_snapshot

printf "=== route planner core ===\n"
p follow.route.state
p follow.route.failure
p follow.route.index
p follow.route.count
p follow.route.junctions_seen
p follow.route.origin_cm
p follow.route.final_segment_origin_cm
p follow.route.next_segment_origin_cm
p follow.route.next_segment_origin_valid
p follow.route.entry_cm
p follow.route.entry_heading
p follow.route.passing_junction
p follow.route.search_pending
p follow.route.final_segment_active
p follow.route.candidate_count
p follow.route.candidate_kind
p follow.route.candidate_sides
p follow.route.candidate_reject
p follow.route.valid

printf "=== pose navigation ===\n"
p follow.route.pose_mode
p follow.route.pose_valid
p follow.route.pose_cross_valid
p follow.route.pose_axle_x_cm
p follow.route.pose_axle_y_cm
p follow.route.pose_gap_bar_cm
p follow.route.pose_cross_cm
p follow.route.pose_cross_bar_cm
p follow.route.pose_bearing_rad
p follow.route.pose_seg_heading_rad
p follow.route.pose_trigger_late_cm
p follow.route.start_x_cm
p follow.route.start_y_cm
p follow.route.start_heading_rad

printf "=== odometry ===\n"
p follow.odometry.distance_cm
p follow.odometry.x_cm
p follow.odometry.y_cm
p follow.odometry.heading_rad
p follow.odometry.ready
p follow.odometry.primed

printf "=== angular state ===\n"
p follow.route.arc_roll_cm
p follow.route.arc_progress_rad
p follow.route.arc_active
p follow.route.arc_just_exited
p follow.route.corner_arc_complete
p follow.route.turn_approaching
p follow.route.turn_approach_cm
p follow.route.turn_approach_origin_cm
p follow.route.short_link_active
p follow.route.short_link_tracking
p follow.route.action_start_heading
p follow.route.turn_capturing
p follow.route.line_exit_confirmed
p follow.route.turn_rewind_active
p follow.route.turn_rewind_pending
p follow.imu_heading_offset_rad

printf "=== on-chip route table (via follow.route.steps pointer) ===\n"
p follow.route.steps[0]
p follow.route.steps[1]
p follow.route.steps[2]
p follow.route.steps[3]
p follow.route.steps[4]
p follow.route.steps[5]

printf "=== waypoints (computed at START) ===\n"
p follow.route.waypoint_x_cm[0]
p follow.route.waypoint_y_cm[0]
p follow.route.waypoint_x_cm[1]
p follow.route.waypoint_y_cm[1]
p follow.route.waypoint_x_cm[2]
p follow.route.waypoint_y_cm[2]
p follow.route.waypoint_x_cm[3]
p follow.route.waypoint_y_cm[3]
p follow.route.waypoint_x_cm[4]
p follow.route.waypoint_y_cm[4]

printf "=== turn exit diagnostics ===\n"
p follow.turn_exit[0]
p follow.turn_exit[1]
p follow.turn_exit[2]

printf "=== turn trace ===\n"
p follow.turn_trace

printf "=== navigation trace ===\n"
p follow.navigation_trace

monitor resume
detach
quit
