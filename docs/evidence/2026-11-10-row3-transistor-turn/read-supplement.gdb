set confirm off
set pagination off
set width 0
set print elements 0
target extended-remote :3333
monitor halt

printf "=== pose / segment ===\n"
p follow.route.pose_mode
p follow.route.pose_valid
p follow.route.pose_cross_valid
p follow.route.pose_axle_x_cm
p follow.route.pose_axle_y_cm
p follow.route.pose_cross_cm
p follow.route.pose_cross_bar_cm
p follow.route.pose_gap_bar_cm
p follow.route.pose_bearing_rad
p follow.route.pose_seg_heading_rad
p follow.route.start_x_cm
p follow.route.start_y_cm
p follow.route.start_heading_rad

printf "=== bar hold ===\n"
p follow.route.bar_hold_state
p follow.route.bar_hold_index
p follow.route.bar_hold_origin_cm
p follow.route.bar_hold_heading_rad
p follow.route.bar_hold_ms
p follow.route.bar_hold_clear_count
p follow.route.bar_hold_complete

printf "=== candidate / search ===\n"
p follow.route.passing_junction
p follow.route.search_pending
p follow.route.search_origin_cm
p follow.route.search_ms
p follow.route.candidate_count
p follow.route.candidate_kind
p follow.route.candidate_reject
p follow.route.candidate_sides
p follow.route.next_junction_cm
p follow.route.next_junction_samples
p follow.route.post_turn_slow
p follow.route.post_turn_samples
p follow.route.junctions_seen
p follow.route.origin_cm
p follow.route.entry_cm
p follow.route.next_segment_origin_cm
p follow.route.clear_cm

printf "=== line state ===\n"
p follow.state
p follow.abnormal
p follow.abnormal_origin_cm
p follow.have_reliable
p follow.last_reliable_ms
p follow.reliable_position

printf "=== navigation trace ===\n"
p follow.navigation_trace

printf "=== stop snapshot nav trace ms ===\n"
p follow.stop_snapshot.sample_ms

monitor resume
detach
quit
