#!/bin/sh
# Replay only the recorded 32313..32948 ms window. No invented earlier GPIO.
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
    raise SystemExit('usage: sh test/run_short_link_edge_tests.sh [--before]')
before = bool(args)
evidence = project / 'docs/evidence/2026-11-11-two-left-turns'
source = evidence / 'route-before.c' if before else project / 'src/route.c'
text = (evidence / 'state-short.txt').read_text()
nav = text.split('$54 = ', 1)[1]
pattern = (r'\{ms = (\d+).*?heading_rad = ([^,]+), distance_cm = ([^,]+), '
           r'left_speed_cm_s = ([^,]+), right_speed_cm_s = ([^,]+).*?'
           r'counts = \{left = (\d+), right = (\d+)\}, raw_mask = (\d+).*?line_mask = (\d+)')
frames = sorted(re.findall(pattern, nav), key=lambda row: int(row[0]))
assert len(frames) == 128
assert [int(row[0]) for row in frames] == list(range(32313, 32949, 5))
assert all(int(row[8]) == 224 for row in frames if int(row[0]) >= 32888)
planner = text.split('$52 = ', 1)[1].split('\n$53', 1)[0]
fields = ('entry_heading', 'short_link_heading', 'short_link_forward_cm',
          'short_link_lateral_cm', 'capture_line_cm')
values = {key: re.search(r'\b' + key + r' = ([^,]+)', planner)[1] for key in fields}
cases = ('field', 'mirrors', 'fast', 'interruptions', 'priority', 'scope', 'minimum')
failures = []
print('short_link_edge route=' + str(source), flush=True)
print('All other sources/headers/table=working-tree. No flash comparison.', flush=True)
print('BEFORE also predates the no-grey enter_clear guard; all edge cases start in '
      'already-authorized search, so that independent difference is bypassed.', flush=True)
with tempfile.TemporaryDirectory(prefix='short_link_edge_') as temp:
    temp = Path(temp)
    rows = []
    for ms, h, d, vl, vr, left, right, raw, mask in frames:
        rows.append('    {' + ','.join((ms, h+'f', d+'f', vl+'f', vr+'f', left, right,
                                       str(int(raw) ^ 255), mask)) + '},')
    header = 'static const FieldFrame field[] = {\n' + '\n'.join(rows) + '\n};\n'
    for key, value in values.items():
        header += 'static const float field_' + key + '=' + value + 'f;\n'
    (temp / 'edge_field_trace.h').write_text(header)
    for polarity in (0, 1):
        binary = temp / ('edge_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1', '-DROUTE_SCHEME_SELECT=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'), '-I' + str(temp),
        ] + [str(project / path) for path in (
            'test/test_short_link_edge.c', 'src/route_table.c', 'src/gray_sensor.c',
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
