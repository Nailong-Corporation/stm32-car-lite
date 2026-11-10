set confirm off
set pagination off
set width 0
set print elements 0
set print pretty off
target extended-remote :3333
monitor halt

printf "=== control / line state ===\n"
p g_diagnostics.control_count
p g_diagnostics.last_sample_ms
p g_diagnostics.state
p g_diagnostics.stop_reason
p g_diagnostics.start_result
p g_diagnostics.start_request_count
p g_diagnostics.observation
p g_diagnostics.line_mask
p g_diagnostics.raw_mask
p g_diagnostics.position
p follow.state
p follow.stop_reason
p follow.base
p follow.left_target_cm_s
p follow.right_target_cm_s
p follow.valid_count
p follow.single_line_count
p follow.reliable_position
p follow.abnormal_origin_cm

printf "=== route ===\n"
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
p follow.route.state
p follow.route.failure
p follow.route.index
p follow.route.count
p follow.route.junctions_seen
p follow.route.origin_cm
p follow.route.entry_cm
p follow.route.entry_heading
p follow.route.passing_junction
p follow.route.search_pending
p follow.route.candidate_count
p follow.route.candidate_kind
p follow.route.candidate_sides
p follow.route.candidate_reject
p follow.route.valid
p follow.route.turn_approaching
p follow.route.turn_approach_cm
p follow.route.turn_approach_origin_cm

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
p follow.odometry.left_distance_cm
p follow.odometry.right_distance_cm

printf "=== hexagon ===\n"
p follow.route.hexagon.state
p follow.route.hexagon
p follow.route.line_exit_confirmed
p follow.route.line_exit_heading_rad

printf "=== stop snapshot ===\n"
p g_diagnostics.stop_snapshot

printf "=== on-chip route table rows 9..13 ===\n"
p follow.route.steps[9]
p follow.route.steps[10]
p follow.route.steps[11]
p follow.route.steps[12]
p follow.route.steps[13]

printf "=== waypoints 9..13 ===\n"
p follow.route.waypoint_x_cm[9]
p follow.route.waypoint_y_cm[9]
p follow.route.waypoint_x_cm[10]
p follow.route.waypoint_y_cm[10]
p follow.route.waypoint_x_cm[11]
p follow.route.waypoint_y_cm[11]
p follow.route.waypoint_x_cm[12]
p follow.route.waypoint_y_cm[12]

printf "=== navigation trace (oldest first) ===\n"
p follow.navigation_trace.count
p follow.navigation_trace

monitor resume
detach
quit
