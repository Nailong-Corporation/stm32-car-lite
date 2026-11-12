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
if args not in ([], ['--before'], ['--before-pivot']):
    raise SystemExit('usage: sh test/run_r17_turn_origin_tests.sh [--before|--before-pivot]')
source = project / 'src/route.c'
if args == ['--before']:
    source = project / 'docs/evidence/2026-11-12-r17-corner-match/route-before-origin.c'
elif args == ['--before-pivot']:
    source = project / 'docs/evidence/2026-11-12-r17-pivot-footprint/route-before.c'
failures = 0
schemes = (1, 4, 9)
with tempfile.TemporaryDirectory(prefix='r17_origin_') as folder:
    for scheme in schemes:
        for polarity in (0, 1):
            binary = Path(folder) / ('r17_' + str(scheme) + '_' + str(polarity))
            command = shlex.split(os.environ.get('CC', 'cc')) + [
                '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
                '-DPOSE_NAV_ENABLED=1', '-DROUTE_SCHEME_SELECT=' + str(scheme),
                '-DGRAY_INVERT_ENABLED=' + str(polarity),
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                '-I' + str(project / 'include'),
            ] + [str(project / p) for p in (
                'test/test_r17_turn_origin.c', 'src/route_table.c',
                'src/gray_sensor.c', 'src/braking_planner.c')]
            if args == ['--before']:
                command += ['-DTEST_R17_BEFORE=1']
            command += [str(source), '-lm', '-o', str(binary)]
            subprocess.run(command, cwd=project, check=True, timeout=30)
            result = subprocess.run([str(binary)], cwd=project, timeout=15,
                                    env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
                                             UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1'))
            failures += result.returncode != 0
print('RESULT R17 origin PASS=' + str(len(schemes)*2-failures) + ' FAIL=' + str(failures), flush=True)
raise SystemExit(bool(failures))
PY
