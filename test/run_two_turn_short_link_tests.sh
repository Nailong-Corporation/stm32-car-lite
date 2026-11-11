#!/bin/sh
# Only route.c is substituted by --before; other inputs use the working tree.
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
    raise SystemExit('usage: sh test/run_two_turn_short_link_tests.sh [--before]')
before = bool(args)
source = project / ('docs/evidence/2026-11-11-two-left-turns/route-before.c'
                    if before else 'src/route.c')
cases = ('pose-evidence', 'heading-chain', 'boundaries', 'controller', 'direct-exit')
failures = []
print('two_turn_short_link route=' + str(source), flush=True)
print('Synthetic inputs; index-3 DAP snapshot is NOT Q13 evidence.', flush=True)
with tempfile.TemporaryDirectory(prefix='two_turn_short_link_') as temp:
    for polarity in (0, 1):
        binary = Path(temp) / ('pair_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity),
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-I' + str(project / 'include'),
        ] + [str(project / path) for path in (
            'test/test_two_turn_short_link.c', 'src/gray_sensor.c',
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
