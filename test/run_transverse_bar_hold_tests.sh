#!/bin/sh
# --before uses immutable archived sources; each case runs in its own process.
set -eu
exec python3 - "$0" "$@" <<'RUNNER'
import hashlib
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

project = Path(sys.argv[1]).resolve().parent.parent
args = sys.argv[2:]
if args not in ([], ['--before'], ['--before-side']):
    raise SystemExit('usage: sh test/run_transverse_bar_hold_tests.sh [--before|--before-side]')
before = args == ['--before']
side_before = args == ['--before-side']
evidence = project / 'docs/evidence/2026-11-10-transistor-bar-hold'
route = evidence / 'route-before.c' if before else project / 'src/route.c'
controller = evidence / 'line-follow-before.c' if before else project / 'src/line_follow.c'
if side_before:
    route = project / 'docs/evidence/2026-11-11-two-left-turns/route-before.c'
for source in (route, controller):
    if not source.is_file():
        raise SystemExit('missing source: ' + str(source))
print('transverse_bar_hold mode=' + ('archived-before' if before else 'working-tree'), flush=True)
for source in (route, controller):
    print(str(source) + ' sha256=' + hashlib.sha256(source.read_bytes()).hexdigest(), flush=True)
print('Headers and remaining dependencies are from the working tree.', flush=True)
cases = ('first_sample', 'early_pass', 'corner_bar_target', 'mid_row_bar_passing',
         'heading', 'bound_target', 'fresh_target',
         'repeated_bar', 'cancelled_candidate', 'side_change', 'deadline', 'loss_guard',
         'exclusions', 'restart', 'recovery', 'index_change',
         'late_bar', 'deadline_completion', 'completed_wait',
         'side_pass', 'side_heading_and_loss', 'field_corner_bar')
if side_before:
    cases = ('side_pass', 'side_heading_and_loss', 'field_corner_bar')
failed = []
passed = []
with tempfile.TemporaryDirectory(prefix='car_transverse_bar_hold_') as temp:
    for polarity in (0, 1):
        binary = Path(temp) / ('transverse_bar_hold_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Wno-missing-field-initializers',
            '-Werror', '-pedantic', '-g', '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'),
            str(project / 'test/test_transverse_bar_hold.c'), str(project / 'src/gray_sensor.c'),
            str(project / 'src/pid.c'), str(project / 'src/odometry.c'),
            str(project / 'src/braking_planner.c'), str(route),
            str(project / 'src/speed_control.c'), str(controller), '-lm', '-o', str(binary)]
        print('BUILD polarity=' + str(polarity), flush=True)
        try:
            subprocess.run(command, cwd=project, timeout=45, check=True)
        except (subprocess.TimeoutExpired, subprocess.CalledProcessError) as error:
            print('BUILD FAILED: ' + str(error), flush=True)
            failed.append((polarity, 'build'))
            continue
        for case in cases:
            print('RUN polarity=' + str(polarity) + ' case=' + case, flush=True)
            env = os.environ.copy()
            env['ASAN_OPTIONS'] = 'halt_on_error=1:detect_leaks=0'
            env['UBSAN_OPTIONS'] = 'halt_on_error=1:print_stacktrace=1'
            try:
                result = subprocess.run([str(binary), case], cwd=project, env=env, timeout=10)
                (failed if result.returncode else passed).append((polarity, case))
            except subprocess.TimeoutExpired:
                print('TIMEOUT (10 seconds)', flush=True)
                failed.append((polarity, case))
print('RESULT: PASS=' + str(len(passed)) + ' FAIL=' + str(len(failed)), flush=True)
if failed:
    print('FAILED: ' + repr(failed), flush=True)
raise SystemExit(bool(failed))
RUNNER
