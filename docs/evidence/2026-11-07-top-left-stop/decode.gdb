set pagination off
set print pretty on
file docs/evidence/2026-11-07-top-left-stop/local-at-read.elf
core-file docs/evidence/2026-11-07-top-left-stop/ram.core
p follow.state
p follow.stop_reason
p follow.stop_snapshot
p follow.route
p follow.odometry
p follow.component_cross_latched
p follow.component_cross_cm
p follow.component_cross_ms
p follow.heading_source
p follow.heading_fallback_reason
p follow.navigation_trace
