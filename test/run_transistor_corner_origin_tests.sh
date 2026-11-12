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
if args not in ([], ['--before']):
    raise SystemExit('usage: sh test/run_transistor_corner_origin_tests.sh [--before]')
before = bool(args)
table = project / ('docs/evidence/2026-11-12-transistor-pivot-center/route_table-before.c'
                   if before else 'src/route_table.c')
# The archive predates scheme 9 entirely. Use the whole archived table for the
# available schemes, without inventing a baseline suffix or replacing its hook.
schemes = (1, 4) if before else (1, 4, 9)
if before:
    print('BEFORE: archived route_table-before.c; current route/gray dependencies; '
          'scheme 9 absent from archive (skipped). Expected geometric failures.', flush=True)
failures = 0
with tempfile.TemporaryDirectory(prefix='transistor_corner_origin_') as folder:
    for scheme in schemes:
        for polarity in (0, 1):
            binary = Path(folder) / ('q18_' + str(scheme) + '_' + str(polarity))
            command = shlex.split(os.environ.get('CC', 'cc')) + [
                '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
                '-DPOSE_NAV_ENABLED=1', '-DROUTE_SCHEME_SELECT=' + str(scheme),
                '-DGRAY_INVERT_ENABLED=' + str(polarity),
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                '-I' + str(project / 'include'),
            ] + [str(project / p) for p in (
                'test/test_transistor_corner_origin.c', 'src/route.c',
                'src/gray_sensor.c', 'src/braking_planner.c')]
            command += [str(table), '-lm', '-o', str(binary)]
            subprocess.run(command, cwd=project, check=True, timeout=30)
            result = subprocess.run(
                [str(binary)], cwd=project, timeout=20,
                env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
                         UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1'))
            failures += result.returncode != 0
builds = len(schemes) * 2
print('RESULT Q18 origin ' + ('before' if before else 'current') +
      ' PASS=' + str(builds - failures) + ' FAIL=' + str(failures), flush=True)
# Baseline failures remain failures (exit 1), as in the existing origin runner.
raise SystemExit(bool(failures))
PY
