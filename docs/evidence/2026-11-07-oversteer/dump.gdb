set pagination off
set print pretty on
file .pio/build/genericSTM32F103C8/firmware.elf
core-file docs/evidence/2026-11-07-oversteer/ram.core
printf "\n===== controller =====\n"
p follow.state
p follow.stop_reason
p follow.start_result
p follow.stop_snapshot
printf "\n===== route =====\n"
p follow.route.state
p follow.route.failure
p follow.route.index
p follow.route.count
p follow.route.junctions_seen
p follow.route.origin_cm
p follow.route.entry_cm
p follow.route.clear_cm
p follow.route.entry_heading
p follow.route.action_start_heading
p follow.route.arc_active
p follow.route.corner_arc_complete
p follow.route.arc_just_exited
p follow.route.arc_roll_cm
p follow.route.arc_progress_rad
p follow.route.arc_desired_heading_rad
p follow.route.arc_outer_cm_s
p follow.route.arc_diff_cm_s
p follow.route.arc_lateral_cm
p follow.route.arc_along_cm
p follow.route.arc_across_cm
p follow.route.arc_heading_err_rad
p follow.route.phase_ms
p follow.route.turn_approach_cm
p follow.route.post_turn_slow
p follow.route.measured_left_cm_s
p follow.route.measured_right_cm_s
p follow.odometry
printf "\n===== turn exit diag =====\n"
p follow.turn_exit[0]
p follow.turn_exit[1]
printf "\n===== heading =====\n"
p follow.heading_source
p follow.heading_fallback_reason
p follow.heading_fallback_ms
printf "\n===== turn trace =====\n"
p follow.turn_trace.count
p follow.turn_trace.next
p follow.turn_trace.last_ms
