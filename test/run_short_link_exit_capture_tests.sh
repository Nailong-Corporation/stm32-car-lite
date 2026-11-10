#!/bin/sh
# Only temporary artifacts; --before substitutes the archived route.c alone.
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
    raise SystemExit('usage: sh test/run_short_link_exit_capture_tests.sh [--before]')
before = bool(args)
evidence = project / 'docs/evidence/2026-11-10-q13-short-link-stop'
source = evidence / 'route-before.c' if before else project / 'src/route.c'
text = (evidence / 'state.txt').read_text().split('$7 = ', 1)[1].split('\n$8', 1)[0]
pattern = (r'\{ms = (\d+).*?heading_rad = ([^,]+), distance_cm = ([^,]+), '
           r'left_speed_cm_s = ([^,]+), right_speed_cm_s = ([^,]+).*?'
           r'counts = \{left = (\d+), right = (\d+)\}, raw_mask = (\d+).*?line_mask = (\d+)')
frames = sorted(re.findall(pattern, text), key=lambda row: int(row[0]))
assert len(frames) == 128
assert [int(row[0]) for row in frames] == list(range(39875, 40511, 5))
assert all(int(row[8]) == 0x70 for row in frames if 40405 <= int(row[0]) <= 40415)
cases = ('field', 'mirrors', 'heading-boundary', 'scope', 'interruptions', 'priority')
positive = set(cases[:3])
failures = []
print('short_link_exit_capture mode=' + ('archived-before' if before else 'working-tree'), flush=True)
print('route=' + str(source) + '; all other sources/headers/table=working-tree', flush=True)
with tempfile.TemporaryDirectory(prefix='short_link_exit_capture_') as temp:
    temp = Path(temp)
    rows = []
    for ms, h, d, vl, vr, left, right, raw, mask in frames:
        rows.append('    {' + ','.join((ms, h+'f', d+'f', vl+'f', vr+'f', left, right,
                                       str(int(raw) ^ 255), mask)) + '},')
    (temp / 'field_trace.h').write_text('static const FieldFrame field[] = {\n' + '\n'.join(rows) + '\n};\n')
    for polarity in (0, 1):
        binary = temp / ('capture_' + str(polarity))
        sources = ['test/test_short_link_exit_capture.c', 'src/route_table.c', 'src/gray_sensor.c',
                   'src/pid.c', 'src/odometry.c', 'src/braking_planner.c',
                   'src/speed_control.c', 'src/line_follow.c']
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1', '-DROUTE_SCHEME_SELECT=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'), '-I' + str(temp),
        ] + [str(project / path) for path in sources] + [str(source), '-lm', '-o', str(binary)]
        print('BUILD polarity=' + str(polarity) + ' ASan/UBSan', flush=True)
        subprocess.run(command, cwd=project, check=True, timeout=45)
        env = dict(os.environ, ASAN_OPTIONS='halt_on_error=1:detect_leaks=0',
                   UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
        for case in cases:
            result = subprocess.run([str(binary), case], cwd=project, env=env,
                                    timeout=10, capture_output=True, text=True)
            print(result.stdout + result.stderr, end='', flush=True)
            if result.returncode:
                failures.append((polarity, case))
                expected = before and case in positive and result.returncode == 1 and 'ASSERTION' in result.stderr
                print(('EXPECTED FAILURE' if expected else 'UNEXPECTED FAILURE') +
                      ' polarity=' + str(polarity) + ' case=' + case +
                      ' exit=' + str(result.returncode), flush=True)
expected_failures = [(p, c) for p in (0, 1) for c in cases if c in positive]
if before:
    print('BEFORE expected failures matched=' + str(failures == expected_failures), flush=True)
print('RESULT: PASS=' + str(12-len(failures)) + ' FAIL=' + str(len(failures)), flush=True)
raise SystemExit(1 if failures else 0)
PY
