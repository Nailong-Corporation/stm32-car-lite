set pagination off
set print pretty on
file docs/evidence/2026-11-07-turn-early-recheck/local-at-read.elf
core-file docs/evidence/2026-11-07-turn-early-recheck/ram.core
p follow.state
p follow.stop_reason
p follow.stop_snapshot
p follow.route
p follow.turn_exit
p follow.heading_source
p follow.heading_fallback_reason
p follow.heading_fallback_ms
p follow.odometry.heading_rad
p follow.turn_trace
