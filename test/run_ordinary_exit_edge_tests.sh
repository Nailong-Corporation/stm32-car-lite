#!/bin/sh
# Recorded inputs only: 44658..45293 ms; later controller travel is synthetic.
set -eu
exec python3 - "$0" "$@" <<'PY'
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

project = Path(sys.argv[1]).resolve().parent.parent
args = sys.argv[2:]
if args not in ([], ['--before']):
    raise SystemExit('usage: sh test/run_ordinary_exit_edge_tests.sh [--before]')
evidence = project / 'docs/evidence/2026-11-11-upper-right-transistor'
source = evidence / 'route-before.c' if args else project / 'src/route.c'
text = (evidence / 'state.txt').read_text()
nav = text.split('$58 = ', 1)[1]
pattern = (r'\{ms = (\d+), dt_s = ([^,]+), heading_rad = ([^,]+), distance_cm = ([^,]+), '
           r'left_speed_cm_s = ([^,]+), right_speed_cm_s = ([^,]+).*?'
           r'counts = \{left = (\d+), right = (\d+)\}, raw_mask = (\d+).*?'
           r'line_mask = (\d+).*?prefilter_mask = (\d+).*?observation = (\d+)')
frames = sorted(re.findall(pattern, nav), key=lambda row: int(row[0]))
assert len(frames) == 128
assert [int(r[0]) for r in frames] == list(range(44658, 45294, 5))
assert all(int(r[9]) in (224, 96) for r in frames if int(r[0]) >= 45128)
planner = text.split('$56 = ', 1)[1].split('\n$57', 1)[0]
fields = ('origin_cm', 'entry_cm', 'entry_heading', 'action_start_heading',
          'turn_approach_origin_cm', 'turn_approach_cm', 'phase_ms', 'segment_ms',
          'capture_line_ms', 'capture_line_cm', 'final_segment_origin_cm',
          'final_segment_active', 'junctions_seen', 'search_pending',
          'pose_axle_x_cm', 'pose_axle_y_cm')
values = {k: re.search(r'\b' + k + r' = ([^,}]+)', planner)[1] for k in fields}
assert values['capture_line_ms'] == '44523'
assert values['capture_line_cm'] == '1460.32153'
cases = ['field', 'synthetic', 'mirrors', 'fastcenter', 'same_side', 'minimum',
         'heading', 'priority', 'short_unchanged', 'nan_heading', 'alternating']
cases += ['break' + str(i) for i in range(12)]
failures = []
print('ordinary_exit_edge route=' + str(source), flush=True)
print('Other sources, headers and scheme 4 table = working tree; --before changes only route.c.', flush=True)
print('Checkpoint is an already-authorized search. No sparse turn_trace expansion; no hardware access.', flush=True)
print('Polarity 1 preserves physical raw GPIO; polarity 0 complements GPIO to preserve the same line input.', flush=True)
with tempfile.TemporaryDirectory(prefix='ordinary_exit_edge_') as temp:
    temp = Path(temp)
    def number(s):
        if s in ('true', 'false'):
            return s
        return s + 'f' if '.' in s or 'e' in s.lower() else s
    rows = []
    for ms, dt, h, d, vl, vr, left, right, raw, mask, prefilter, kind in frames:
        rows.append('    {' + ','.join((ms, number(dt), number(h), number(d),
            number(vl), number(vr), left, right, str(int(raw) ^ 255), mask, prefilter, kind)) + '},')
    header = 'static const FieldFrame field[] = {\n' + '\n'.join(rows) + '\n};\n'
    header += 'static void restore_field_route(RoutePlanner *p)\n{\n'
    for k, v in values.items():
        header += '    p->' + k + '=' + number(v) + ';\n'
    header += '}\n'
    (temp / 'ordinary_field_trace.h').write_text(header)
    for polarity in (0, 1):
        binary = temp / ('ordinary_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1', '-DROUTE_SCHEME_SELECT=4',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'), '-I' + str(temp),
        ] + [str(project / p) for p in (
            'test/test_ordinary_exit_edge.c', 'src/route_table.c', 'src/gray_sensor.c',
            'src/pid.c', 'src/odometry.c', 'src/braking_planner.c',
            'src/speed_control.c', 'src/line_follow.c')]
        command += [str(source), '-lm', '-o', str(binary)]
        subprocess.run(command, cwd=project, check=True, timeout=45)
        env = dict(os.environ, ASAN_OPTIONS='halt_on_error=1:detect_leaks=0',
                   UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
        for case in cases:
            result = subprocess.run([str(binary), case], cwd=project, env=env,
                                    timeout=15, capture_output=True, text=True)
            print(result.stdout + result.stderr, end='', flush=True)
            if result.returncode:
                failures.append((polarity, case))
                print('FAIL polarity=' + str(polarity) + ' case=' + case +
                      ' exit=' + str(result.returncode), flush=True)
print('RESULT PASS=' + str(len(cases)*2-len(failures)) + ' FAIL=' + str(len(failures)), flush=True)
raise SystemExit(1 if failures else 0)
PY
