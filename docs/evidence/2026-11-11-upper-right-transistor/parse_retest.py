import re
from pathlib import Path

text = Path(__file__).with_name('state-retest.txt').read_text()
start = text.find('=== turn exit diagnostics ===')
print(text[start:start + 1500])
planner = text.split('$56 = ', 1)[1].split('\n$57', 1)[0]
keys = ('origin_cm', 'entry_cm', 'entry_heading', 'turn_approach_origin_cm',
        'turn_approach_cm', 'capture_line_ms', 'capture_line_cm', 'clear_cm',
        'phase_ms', 'junctions_seen', 'turn_exit_search', 'line_exit_confirmed',
        'passing_junction', 'exit_candidate_ms', 'exit_candidate_cm',
        'short_link_tracking', 'short_link_forward_cm', 'short_link_lateral_cm',
        'pose_gap_bar_cm', 'pose_cross_cm', 'bar_hold_index', 'bar_hold_origin_cm',
        'bar_hold_state', 'bar_hold_complete', 'next_segment_origin_cm')
for key in keys:
    match = re.search(key + r' = ([^,}]+)', planner)
    if match:
        print(key + '=' + match[1])
