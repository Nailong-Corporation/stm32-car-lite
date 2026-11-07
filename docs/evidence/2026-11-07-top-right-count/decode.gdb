set pagination off
set print pretty on
file docs/evidence/2026-11-07-top-right-count/local-at-read.elf
core-file docs/evidence/2026-11-07-top-right-count/ram.core
p follow.state
p follow.stop_reason
p follow.stop_snapshot
p follow.route
p route
p follow.navigation_trace
