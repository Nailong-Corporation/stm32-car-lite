#!/bin/sh
# --before compiles the archived pre-fix controller even during parallel edits.
# The caller can redirect stdout/stderr to an evidence log; this runner writes
# only temporary build artifacts and removes them before returning.
set -eu
exec python3 - "$0" "$@" <<'PY'
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

project = Path(sys.argv[1]).resolve().parent.parent
args = sys.argv[2:]
if args not in ([], ['--before']):
    raise SystemExit('usage: sh test/run_pose_exit_search_tests.sh [--before]')
before = bool(args)
evidence = project / 'docs/evidence/2026-11-10-count3-no-right'
route = evidence / 'route-before.c' if before else project / 'src/route.c'
controller = evidence / 'line-follow-before.c' if before else project / 'src/line_follow.c'
for source in (route, controller):
    if not source.is_file():
        raise SystemExit('missing source: ' + str(source))
print('pose_exit_search mode=' + ('archived-before' if before else 'working-tree'), flush=True)
print('route=' + str(route), flush=True)
print('controller=' + str(controller), flush=True)
cases = ('authorization', 'search', 'noise', 'deadline', 'handoff', 'geometry', 'reset', 'controller')
failed = []
with tempfile.TemporaryDirectory(prefix='car_pose_exit_search_') as temp:
    for polarity in (0, 1):
        binary = Path(temp) / ('pose_exit_search_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Wno-missing-field-initializers',
            '-Werror', '-pedantic', '-g', '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'),
            str(project / 'test/test_pose_exit_search.c'), str(project / 'src/gray_sensor.c'),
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
                if result.returncode:
                    failed.append((polarity, case))
            except subprocess.TimeoutExpired:
                print('TIMEOUT (10 seconds)', flush=True)
                failed.append((polarity, case))
print('RESULT: ' + ('FAIL ' + repr(failed) if failed else 'PASS all 16 case/configuration pairs'), flush=True)
raise SystemExit(bool(failed))
PY
