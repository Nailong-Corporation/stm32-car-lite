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
    raise SystemExit('usage: sh test/run_q22_turn_origin_tests.sh [--before]')
evidence = project / 'docs/evidence/2026-11-12-q22-extra-junction'
table = (evidence / 'route_table-before.c') if args else project / 'src/route_table.c'
if not table.is_file() or not evidence.is_dir():
    raise SystemExit('Missing Q22 evidence directory or archived table: ' + str(table))
log_path = evidence / ('before.log' if args else 'current.log')
failures = 0
with log_path.open('w') as log, tempfile.TemporaryDirectory(prefix='q22_origin_') as folder:
    def emit(text):
        print(text, flush=True)
        log.write(text + '\n')
        log.flush()

    emit('Q22 synthetic regression; mode=' + ('before' if args else 'current'))
    emit('Table: ' + str(table.relative_to(project)))
    emit('Other dependencies: current route.c, gray_sensor.c, braking_planner.c')
    emit('Not a field replay: DAP scheme9 index6 TURN_LIMIT/recovery/EXIT_LOST lacks 245cm authorization history.')
    for scheme in (4, 8, 9):
        for polarity in (0, 1):
            binary = Path(folder) / ('q22_' + str(scheme) + '_' + str(polarity))
            command = shlex.split(os.environ.get('CC', 'cc')) + [
                '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
                '-DPOSE_NAV_ENABLED=1', '-DROUTE_SCHEME_SELECT=' + str(scheme),
                '-DGRAY_INVERT_ENABLED=' + str(polarity),
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                '-I' + str(project / 'include'),
                str(project / 'test/test_q22_turn_origin.c'), str(table),
            ] + [str(project / p) for p in (
                'src/route.c', 'src/gray_sensor.c', 'src/braking_planner.c')]
            command += ['-lm', '-o', str(binary)]
            emit('BUILD scheme=' + str(scheme) + ' polarity=' + str(polarity) + ' ASan/UBSan')
            build = subprocess.run(command, cwd=project, timeout=30,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            if build.stdout:
                emit(build.stdout.rstrip())
            if build.returncode:
                failures += 1
                emit('BUILD FAIL exit=' + str(build.returncode))
                continue
            result = subprocess.run([str(binary)], cwd=project, timeout=20,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                                    env=dict(os.environ, ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
                                             UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1'))
            emit(result.stdout.rstrip())
            emit('RUN exit=' + str(result.returncode))
            failures += result.returncode != 0
    emit('RESULT Q22 origin PASS=' + str(6 - failures) + ' FAIL=' + str(failures))
    emit('Log: ' + str(log_path.relative_to(project)))
raise SystemExit(bool(failures))
PY
