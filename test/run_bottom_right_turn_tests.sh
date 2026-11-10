#!/bin/sh
# Temporary builds only; --before changes row 7 in a temporary production table.
set -eu
exec python3 - "$0" "$@" <<'PY'
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
import tempfile

project = Path(sys.argv[1]).resolve().parent.parent
args = sys.argv[2:]
if args not in ([], ['--before']):
    raise SystemExit('usage: sh test/run_bottom_right_turn_tests.sh [--before]')
before = bool(args)
print('bottom_right_turn mode=' + ('before-275' if before else 'production-table'), flush=True)
failed = 0
with tempfile.TemporaryDirectory(prefix='car_bottom_right_') as temp:
    table = project / 'src/route_table.c'
    if before:
        text = table.read_text()
        block = re.search(r'(#elif \(ROUTE_SCHEME_SELECT == 1\)\n)(.*?)(?=\n#elif)', text, re.S)
        if block is None:
            raise SystemExit('Cannot locate scheme 1 in production table')
        rows = list(re.finditer(r'^\s*\{[^}\n]+\}', block[2], re.M))
        if len(rows) <= 7:
            raise SystemExit('Cannot locate scheme 1 index 7')
        row = rows[7]
        fields = row[0].split(',')
        if len(fields) != 9 or fields[6].strip() != '265.0f':
            raise SystemExit('--before requires production scheme 1 index 7 segment_length=265.0f')
        fields[6] = fields[6].replace('265.0f', '275.0f')
        start = block.start(2)+row.start()
        end = block.start(2)+row.end()
        modified = text[:start]+','.join(fields)+text[end:]
        assert len(modified) == len(text)
        assert modified[start:end].replace('275.0f', '265.0f', 1) == text[start:end]
        assert modified[:start] == text[:start] and modified[end:] == text[end:]
        table = Path(temp) / 'route_table_before.c'
        table.write_text(modified)
        print('Temporary table: only scheme 1 index 7 segment_length 265 -> 275', flush=True)
    for polarity in (0, 1):
        binary = Path(temp) / ('bottom_right_' + str(polarity))
        sources = ['test/test_bottom_right_turn.c', 'src/gray_sensor.c', 'src/pid.c',
                   'src/odometry.c', 'src/braking_planner.c', 'src/route.c',
                   'src/speed_control.c', 'src/line_follow.c']
        command = shlex.split(os.environ.get('CC', 'cc')) + [
            '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
            '-DPOSE_NAV_ENABLED=1', '-DMPU6050_ENABLED=1', '-DROUTE_SCHEME_SELECT=1',
            '-DGRAY_INVERT_ENABLED=' + str(polarity), '-fsanitize=address,undefined',
            '-fno-omit-frame-pointer', '-I' + str(project / 'include'),
        ] + [str(project / source) for source in sources] + [str(table), '-lm', '-o', str(binary)]
        print('BUILD/RUN polarity=' + str(polarity) + ' ASan/UBSan', flush=True)
        env = os.environ.copy()
        env['ASAN_OPTIONS'] = 'halt_on_error=1:detect_leaks=0'
        env['UBSAN_OPTIONS'] = 'halt_on_error=1:print_stacktrace=1'
        try:
            subprocess.run(command, cwd=project, check=True, timeout=45, capture_output=True, text=True)
            result = subprocess.run([str(binary)], cwd=project, env=env, timeout=10,
                                    capture_output=True, text=True)
            print(result.stdout, end='', flush=True)
            print(result.stderr, end='', flush=True)
            print('EXIT polarity=' + str(polarity) + ': ' + str(result.returncode), flush=True)
            failed += result.returncode != 0
        except subprocess.CalledProcessError as error:
            print(error.stdout or '', end='')
            print(error.stderr or '', end='')
            failed += 1
        except subprocess.TimeoutExpired:
            print('TIMEOUT', flush=True)
            failed += 1
print('RESULT: PASS=' + str(2-failed) + ' FAIL=' + str(failed), flush=True)
raise SystemExit(bool(failed))
PY
