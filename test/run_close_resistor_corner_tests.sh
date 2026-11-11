#!/bin/sh
# All 95 cm inputs are synthetic. No DAP trace is used as a complete R17 replay.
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
    raise SystemExit('usage: sh test/run_close_resistor_corner_tests.sh [--before]')
source = (project / 'docs/evidence/2026-11-11-upper-right-transistor/route-before.c'
          if args else project / 'src/route.c')
cases = ('controller_side', 'controller_ff', 'route_side', 'route_ff', 'table_scope',
         'ordinary_copy', 'no_corridor', 'short_time', 'short_distance',
         'interrupted', 'wide_center', 'same_graphic', 'side_change', 'sample_gap',
         'before_gate', 'count_first')
failures = []
print('close_resistor_corner route=' + str(source), flush=True)
print('Synthetic inputs only; checkpoint skips the preceding lap. No physical R17 history is claimed.', flush=True)
print('Real route_table.c, GraySensor and controller; --before substitutes only route.c.', flush=True)
with tempfile.TemporaryDirectory(prefix='close_resistor_corner_') as temp:
    temp = Path(temp)
    for scheme in (1, 4):
        for polarity in (0, 1):
            binary = temp / ('close_' + str(scheme) + '_' + str(polarity))
            command = shlex.split(os.environ.get('CC', 'cc')) + [
                '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
                '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1',
                '-DROUTE_SCHEME_SELECT=' + str(scheme),
                '-DGRAY_INVERT_ENABLED=' + str(polarity),
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                '-I' + str(project / 'include'),
            ] + [str(project / p) for p in (
                'test/test_close_resistor_corner.c', 'src/route_table.c',
                'src/gray_sensor.c', 'src/pid.c', 'src/odometry.c',
                'src/braking_planner.c', 'src/speed_control.c', 'src/line_follow.c')]
            command += [str(source), '-lm', '-o', str(binary)]
            subprocess.run(command, cwd=project, check=True, timeout=45)
            env = dict(os.environ, ASAN_OPTIONS='halt_on_error=1:detect_leaks=0',
                       UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1')
            for case in cases:
                result = subprocess.run([str(binary), case], cwd=project, env=env,
                                        timeout=15, capture_output=True, text=True)
                print(result.stdout + result.stderr, end='', flush=True)
                if result.returncode:
                    failures.append((scheme, polarity, case))
                    print('FAIL scheme=' + str(scheme) + ' polarity=' + str(polarity) +
                          ' case=' + case + ' exit=' + str(result.returncode), flush=True)
print('RESULT PASS=' + str(len(cases)*4-len(failures)) + ' FAIL=' + str(len(failures)), flush=True)
raise SystemExit(1 if failures else 0)
PY
