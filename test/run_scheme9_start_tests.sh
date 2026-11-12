#!/bin/sh
set -eu
exec python3 - "$0" <<'PY'
import os
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

project = Path(sys.argv[1]).resolve().parent.parent
compiler = shlex.split(os.environ.get('CC', 'cc'))
failures = 0
with tempfile.TemporaryDirectory(prefix='scheme9_start_') as folder:
    folder = Path(folder)
    for polarity in (0, 1):
        flags = ['-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
                 '-DPOSE_NAV_ENABLED=1', '-DGRAY_INVERT_ENABLED=' + str(polarity),
                 '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                 '-I' + str(project / 'include')]
        reference = folder / ('scheme4_' + str(polarity) + '.o')
        subprocess.run(compiler + flags + ['-DROUTE_SCHEME_SELECT=4',
                       '-Droute=scheme4_route', '-Droute_count=scheme4_route_count',
                       '-Droute_scenario_start_pose=scheme4_start_pose',
                       '-Droute_scenario_close_corner=scheme4_close_corner',
                       '-Droute_scenario_dashed_row=scheme4_dashed_row',
                       '-c', str(project / 'src/route_table.c'), '-o', str(reference)],
                       cwd=project, check=True, timeout=30)
        for scheme in range(10):
            table = folder / ('table_' + str(scheme) + '_' + str(polarity) + '.o')
            # The user may change the firmware default while calibrating.
            # Each fixture must explicitly select the table it claims to test.
            selection = ['-DROUTE_SCHEME_SELECT=' + str(scheme)]
            subprocess.run(compiler + flags + selection + ['-c',
                           str(project / 'src/route_table.c'), '-o', str(table)],
                           cwd=project, check=True, timeout=30)
            binary = folder / ('start_' + str(scheme) + '_' + str(polarity))
            command = compiler + flags + ['-DROUTE_SCHEME_SELECT=' + str(scheme)]
            command += [str(project / name) for name in (
                'test/test_scheme9_start.c', 'src/route.c',
                'src/gray_sensor.c', 'src/braking_planner.c')]
            command += [str(table)]
            if scheme == 9:
                command += [str(reference)]
            command += ['-lm', '-o', str(binary)]
            subprocess.run(command, cwd=project, check=True, timeout=30)
            result = subprocess.run([str(binary)], cwd=project, timeout=15,
                                    env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
                                             UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1'))
            failures += result.returncode != 0
print('RESULT scheme9 start/table/hooks: PASS=' + str(20-failures) +
      ' FAIL=' + str(failures), flush=True)
raise SystemExit(bool(failures))
PY
