set confirm off
set pagination off
set width 0
set print elements 0
target extended-remote :3333
monitor halt

printf "=== short link / recovery / bar hold ===\n"
p follow.route.short_link_active
p follow.route.short_link_tracking
p follow.route.short_link_heading
p follow.route.short_link_forward_cm
p follow.route.short_link_lateral_cm
p follow.route.short_link_pivot_lead_cm
p follow.route.short_link_last_cm
p follow.route.short_link_last_heading
p follow.route.turn_capturing
p follow.route.turn_exit_search
p follow.route.capture_line_seen
p follow.route.capture_line_samples
p follow.route.capture_line_ms
p follow.route.capture_line_cm
p follow.route.line_exit_confirmed
p follow.route.line_exit_heading_rad
p follow.route.component_recovery_active
p follow.route.component_recovery_ms
p follow.route.component_recovery_cm
p follow.route.clear_cm
p follow.route.bar_hold_state
p follow.route.bar_hold_index
p follow.route.bar_hold_complete
p follow.abnormal_origin_cm
p follow.route.measured_left_cm_s
p follow.route.measured_right_cm_s

printf "=== turn exit diagnostics ===\n"
p g_diagnostics.turn_exit[0]
p g_diagnostics.turn_exit[1]

printf "=== navigation trace compact (oldest first) ===\n"
set $cnt = follow.navigation_trace.count
set $cap = 128
set $start = (follow.navigation_trace.next + $cap - $cnt) % $cap
set $i = 0
while $i < $cnt
  set $s = follow.navigation_trace.samples[($start+$i)%$cap]
  printf "%3u t=%u d=%.1f h=%.2f v=%.1f/%.1f idx=%u js=%u raw=%02x line=%02x pre=%02x obs=%u rb=%u ra=%u ev=%u sd=%u rj=%u hs=%u cs=%u sr=%u\n", $i, $s.ms, $s.distance_cm, $s.heading_rad, $s.left_speed_cm_s, $s.right_speed_cm_s, $s.route_index, $s.junctions_seen, $s.raw_mask, $s.line_mask, $s.prefilter_mask, $s.observation, $s.route_before, $s.route_after, $s.evidence, $s.sides, $s.rejection, $s.heading_source, $s.candidate_samples, $s.stop_reason
  set $i = $i + 1
end

monitor resume
detach
quit
