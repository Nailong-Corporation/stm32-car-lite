#!/bin/sh
# All 95 cm inputs are synthetic. No DAP trace is used as a complete R17 replay.
set -eu
exec python3 - "$0" "$@" <<'PY'
import os
import re
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile

project = Path(sys.argv[1]).resolve().parent.parent
args = sys.argv[2:]
if args not in ([], ['--before'], ['--before-match']):
    raise SystemExit('usage: sh test/run_close_resistor_corner_tests.sh [--before|--before-match]')
source = project / 'src/route.c'
if args == ['--before']:
    source = project / 'docs/evidence/2026-11-11-upper-right-transistor/route-before.c'
elif args == ['--before-match']:
    source = project / 'docs/evidence/2026-11-12-r17-corner-match/route-before.c'
table = (project / 'docs/evidence/2026-11-12-r17-corner-match/route-table-before.c'
         if args == ['--before-match'] else project / 'src/route_table.c')
cases = ('controller_side', 'controller_ff', 'route_side', 'route_ff', 'table_scope',
         'ordinary_copy', 'no_corridor', 'short_time', 'short_distance',
         'interrupted', 'wide_center', 'same_graphic', 'side_change', 'sample_gap',
         'before_gate', 'count_first')
failures = []
print('close_resistor_corner route=' + str(source), flush=True)
print('Synthetic inputs only; checkpoint skips the preceding lap. No physical R17 history is claimed.', flush=True)
print('Real table, GraySensor and controller; --before replaces route.c; '
      '--before-match restores both archived files.', flush=True)
with tempfile.TemporaryDirectory(prefix='close_resistor_corner_') as temp:
    temp = Path(temp)
    variants = [('current', table, [])]
    # Change only the ninth field on the R17 -> (275,0) rows. The production
    # table and its handwritten calibrations are never regenerated or edited.
    text = table.read_text()
    table_schemes = set(re.findall(
        r'^#(?:if|elif)\s*\(ROUTE_SCHEME_SELECT\s*==\s*(\d+)\)', text, re.MULTILINE))
    schemes = (1, 4, 9) if '9' in table_schemes else (1, 4)
    expected_rows = len(table_schemes.intersection({'1', '4', '5', '8', '9'}))
    pattern = (r'(^    \{[^\n]*,\s*(?:95\.0f|92\.0f),\s*0\.0f,\s*)[^}\n]+'
               r'(\}, /\* \d+: 顶边西至 \(275,0\)[^\n]*)')
    for approach in (9, 14, 19):
        modified, count = re.subn(pattern, lambda m: m[1] + str(approach) + '.0f' + m[2],
                                  text, flags=re.MULTILINE)
        if count != expected_rows:
            raise SystemExit('Expected ' + str(expected_rows) +
                             ' R17 corner rows for the table schemes, found ' + str(count))
        variant = temp / ('table_' + str(approach) + '.c')
        variant.write_text(modified)
        variants.append((str(approach), variant,
                         ['-DTEST_CLOSE_CORNER_APPROACH_CM=' + str(approach) + '.0f']))
    configurations = [(label, path, flags, scheme, polarity)
                      for label, path, flags in variants
                      for scheme in schemes for polarity in (0, 1)]
    for label, table_path, flags, scheme, polarity in configurations:
        print('CONFIG approach=' + label + ' scheme=' + str(scheme) +
              ' polarity=' + str(polarity), flush=True)
        binary = temp / ('close_' + label + '_' + str(scheme) + '_' + str(polarity))
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1',
            '-DROUTE_SCHEME_SELECT=' + str(scheme),
            '-DGRAY_INVERT_ENABLED=' + str(polarity),
            '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
            '-I' + str(project / 'include'),
        ] + flags + [str(table_path)] + [str(project / p) for p in (
            'test/test_close_resistor_corner.c',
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
                failures.append((label, scheme, polarity, case))
                print('FAIL approach=' + label + ' scheme=' + str(scheme) +
                      ' polarity=' + str(polarity) + ' case=' + case +
                      ' exit=' + str(result.returncode), flush=True)
print('RESULT PASS=' + str(len(cases)*len(configurations)-len(failures)) + ' FAIL=' + str(len(failures)), flush=True)
raise SystemExit(1 if failures else 0)
PY
