#!/bin/sh
# --before links the archived route against the same current headers and input.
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
if args not in ([], ['--before']):
    raise SystemExit('usage: sh test/run_passing_corner_handoff_tests.sh [--before]')
route = project / ('docs/evidence/2026-11-11-two-left-turns/route-before.c'
                   if args else 'src/route.c')
cases = ('boundary', 'bar_origin', 'late_bar', 'no_corridor', 'short_corridor',
         'broken_history', 'distance_gate', 'confirmation', 'deadlines', 'target_clear')
print('route=' + str(route) + ' sha256=' + hashlib.sha256(route.read_bytes()).hexdigest(), flush=True)
print('Headers, grey filter and braking planner use the working tree.', flush=True)
passed, failed = [], []
with tempfile.TemporaryDirectory(prefix='car_passing_corner_') as temp:
    for polarity in (0, 1):
        for imu in (0, 1):
            binary = Path(temp) / ('passing_corner_' + str(polarity) + str(imu))
            command = shlex.split(os.environ.get('CC', 'cc')) + [
                '-std=c11', '-Wall', '-Wextra', '-Wno-missing-field-initializers',
                '-Werror', '-pedantic', '-g', '-fsanitize=address,undefined',
                '-fno-omit-frame-pointer', '-DPOSE_NAV_ENABLED=1',
                '-DGRAY_INVERT_ENABLED=' + str(polarity), '-DMPU6050_ENABLED=' + str(imu),
                '-I' + str(project / 'include'), str(project / 'test/test_passing_corner_handoff.c'),
                str(route), str(project / 'src/gray_sensor.c'),
                str(project / 'src/braking_planner.c'), '-lm', '-o', str(binary)]
            subprocess.run(command, cwd=project, check=True, timeout=30)
            for case in cases:
                env = os.environ.copy()
                env['ASAN_OPTIONS'] = 'halt_on_error=1:detect_leaks=0'
                env['UBSAN_OPTIONS'] = 'halt_on_error=1:print_stacktrace=1'
                result = subprocess.run([str(binary), case], cwd=project, env=env, timeout=10)
                (failed if result.returncode else passed).append((polarity, imu, case))
print('RESULT: PASS=' + str(len(passed)) + ' FAIL=' + str(len(failed)), flush=True)
if failed:
    print('FAILED: ' + repr(failed), flush=True)
raise SystemExit(bool(failed))
RUNNER
