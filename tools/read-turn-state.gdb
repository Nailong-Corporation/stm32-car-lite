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
p follow.route.arc_confirm_cm
p follow.route.corner_arc_complete
p follow.route.turn_capturing
p follow.route.line_exit_confirmed
p follow.route.arc_confirm_raw_heading_rad
p follow.route.arc_confirm_heading_rad
p follow.route.arc_base_heading_rad
p follow.route.line_exit_heading_rad
p follow.route.arc_progress_rad
p follow.route.arc_roll_cm
p follow.route.pose_axle_x_cm
p follow.route.pose_axle_y_cm
p follow.route.origin_cm
p follow.route.arc_along_cm
p follow.route.arc_across_cm
p follow.route.survey_state
p follow.route.survey_h
p follow.route.return_d
p follow.route.return_pos
p follow.route.return_lead_cm
p follow.route.ins_trigger_progress_cm
p follow.route.ins_trigger_by_distance
p follow.route.ins_trigger_mask
p follow.reliable_position
p follow.hold_heading_rad
p follow.odometry.heading_rad
p follow.odometry.distance_cm
p follow.imu_heading_offset_rad

printf "=== on-chip table rows ===\n"
p follow.route.steps[0]
p follow.route.steps[1]
p follow.route.steps[2]
p follow.route.steps[3]

printf "=== turn exit diagnostics ===\n"
p follow.turn_exit[0]
p follow.turn_exit[1]
set $grid_step = 6
while $grid_step <= 23 && $grid_step < sizeof(follow.turn_exit) / sizeof(follow.turn_exit[0])
    printf "=== grid step %d ===\n", $grid_step
    p follow.turn_exit[$grid_step]
    set $grid_step = $grid_step + 1
end
set $exit_step = 24
while $exit_step <= 31 && $exit_step < follow.route.count && $exit_step < sizeof(follow.turn_exit) / sizeof(follow.turn_exit[0])
    printf "=== stairs / figure eight, step %d ===\n", $exit_step
    p follow.route.steps[$exit_step]
    p follow.turn_exit[$exit_step]
    set $exit_step = $exit_step + 1
end

printf "=== per-cm unmodified masks on the three stair legs ===\n"
p/x follow.route.dash_mask_by_cm

printf "=== turn trace (last samples) ===\n"
p follow.turn_trace

monitor resume
detach
quit
