#!/bin/sh
# --before substitutes only the archived route.c; every other dependency is current.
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
    raise SystemExit('usage: sh test/run_pose_clear_anchor_tests.sh [--before]')
before = bool(args)
route_source = ('docs/evidence/2026-11-10-row5-turn-failure/route-before.c'
                if before else 'src/route.c')
if not (project / route_source).is_file():
    raise SystemExit('Missing route source: ' + route_source)
cases = ('right90', 'left90', 'right62', 'left62', 'timeout', 'reentry',
         'controller', 'controller_row6')
print('pose_clear_anchor mode=' + ('before' if before else 'working-tree') +
      ' route=' + route_source + '; all other dependencies=working-tree', flush=True)
passed = failed = 0
with tempfile.TemporaryDirectory(prefix='car_pose_clear_anchor_') as temp:
    for polarity in (0, 1):
        binary = Path(temp) / ('anchor_' + str(polarity))
        sources = ['test/test_pose_clear_anchor.c', 'src/gray_sensor.c', 'src/pid.c',
                   'src/odometry.c', 'src/braking_planner.c', route_source,
                   'src/speed_control.c', 'src/line_follow.c', 'src/route_table.c']
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1', '-DROUTE_SCHEME_SELECT=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'),
        ] + [str(project / source) for source in sources] + ['-lm', '-o', str(binary)]
        print('BUILD polarity=' + str(polarity) + ' ASan/UBSan', flush=True)
        try:
            build = subprocess.run(command, cwd=project, timeout=45,
                                   capture_output=True, text=True)
        except subprocess.TimeoutExpired:
            raise SystemExit('BUILD TIMEOUT polarity=' + str(polarity))
        print(build.stdout, end='', flush=True)
        print(build.stderr, end='', flush=True)
        if build.returncode:
            raise SystemExit('BUILD FAILED polarity=' + str(polarity))
        env = os.environ.copy()
        env['ASAN_OPTIONS'] = 'halt_on_error=1:detect_leaks=0'
        env['UBSAN_OPTIONS'] = 'halt_on_error=1:print_stacktrace=1'
        for case in cases:
            print('RUN polarity=' + str(polarity) + ' case=' + case, flush=True)
            try:
                result = subprocess.run([str(binary), case], cwd=project, env=env,
                                        timeout=10, capture_output=True, text=True)
                print(result.stdout, end='', flush=True)
                print(result.stderr, end='', flush=True)
                print('EXIT: ' + str(result.returncode), flush=True)
                if result.returncode:
                    failed += 1
                else:
                    passed += 1
            except subprocess.TimeoutExpired:
                print('TIMEOUT', flush=True)
                failed += 1
print('RESULT: PASS=' + str(passed) + ' FAIL=' + str(failed), flush=True)
# Preserve the same assertions and nonzero failure status in --before mode.
raise SystemExit(bool(failed))
PY
