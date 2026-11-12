#!/bin/sh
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
if len(args) > 1:
    raise SystemExit('usage: sh test/run_scheme9_q4_approach_tests.sh [route-source.c]')
source = Path(args[0]).resolve() if args else project / 'src/route.c'
with tempfile.TemporaryDirectory(prefix='scheme9_q4_') as temp:
    for polarity in (0, 1):
        binary = Path(temp) / ('q4_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DROUTE_SCHEME_SELECT=9',
            '-DGRAY_INVERT_ENABLED=' + str(polarity),
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-I' + str(project / 'include')]
        command += [str(project / name) for name in (
            'test/test_scheme9_q4_approach.c', 'src/route_table.c',
            'src/gray_sensor.c', 'src/braking_planner.c', 'src/pid.c',
                        'src/odometry.c', 'src/speed_control.c', 'src/line_follow.c')]
        command += [str(source), '-lm', '-o', str(binary)]
        subprocess.run(command, cwd=project, check=True, timeout=30)
        subprocess.run([str(binary)], cwd=project, check=True, timeout=15,
                       env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
                                UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1'))
PY
