set confirm off
set pagination off
set print elements 0
set print pretty off
target extended-remote :3333
printf "=== TRACE COUNT ===\n"
p follow.navigation_trace.count
p follow.navigation_trace.next
p g_diagnostics.control_count
printf "=== SAMPLES ===\n"
p follow.navigation_trace.samples
printf "=== STOP SNAPSHOT ===\n"
p follow.stop_snapshot
printf "=== STATE AFTER ===\n"
p g_diagnostics.state
p g_diagnostics.control_count
monitor resume
detach
quit
