#!/bin/sh
# Q16（45 cm 三极管角点）枢轴中心回归。合成输入：只安装“已授权接近”检查点，
# 不是整圈/现场回放。--before 只删掉 Q16 那条几何规则（其余表与代码保持当前），
# 用来证明“枢轴落到角点上、出口平行偏开”可复现。
set -eu
exec python3 - "$0" "$@" <<'PY'
import os
import re
import shlex
import subprocess
import sys
import tempfile
from pathlib import Path

project = Path(sys.argv[1]).resolve().parent.parent
args = sys.argv[2:]
if args not in ([], ['--before']):
    raise SystemExit('usage: sh test/run_q16_pivot_center_tests.sh [--before]')
before = bool(args)
table = project / 'src/route_table.c'
schemes = (1, 4, 5, 8, 9)
failures = 0
with tempfile.TemporaryDirectory(prefix='q16_pivot_center_') as folder:
    folder = Path(folder)
    if before:
        text = table.read_text()
        pattern = (r'\n        /\* Q16：[\s\S]*?prev==65\.0f &&\n'
                   r'           route\[i-2\]\.segment_length_cm==45\.0f\) return true;')
        patched, count = re.subn(pattern, '', text)
        if count != 1:
            raise SystemExit('expected exactly one Q16 rule, found ' + str(count))
        table = folder / 'route_table_before_q16.c'
        table.write_text(patched)
        print('BEFORE: Q16 geometric rule removed; expect pivot at the corner '
              '(half a track late) and the contract to fail.', flush=True)
    for scheme in schemes:
        for polarity in (0, 1):
            binary = folder / ('q16_' + str(scheme) + '_' + str(polarity))
            command = shlex.split(os.environ.get('CC', 'cc')) + [
                '-std=c11', '-Wall', '-Wextra', '-Werror', '-pedantic', '-g',
                '-DPOSE_NAV_ENABLED=1', '-DROUTE_SCHEME_SELECT=' + str(scheme),
                '-DGRAY_INVERT_ENABLED=' + str(polarity),
                '-fsanitize=address,undefined', '-fno-omit-frame-pointer',
                '-I' + str(project / 'include'),
            ] + [str(project / p) for p in (
                'test/test_q16_pivot_center.c', 'src/route.c',
                'src/gray_sensor.c', 'src/braking_planner.c')] + [str(table)]
            command += ['-lm', '-o', str(binary)]
            subprocess.run(command, cwd=project, check=True, timeout=30)
            result = subprocess.run([str(binary)], cwd=project, timeout=20,
                                    stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    text=True,
                                    env=dict(os.environ,
                                             ASAN_OPTIONS='detect_leaks=0:halt_on_error=1',
                                             UBSAN_OPTIONS='halt_on_error=1:print_stacktrace=1'))
            output = (result.stdout or '').strip()
            if result.returncode == 0:
                print(output.splitlines()[-1] if output else
                      'PASS Q16 pivot centre scheme=' + str(scheme), flush=True)
            else:
                failures += 1
                print('FAIL scheme=' + str(scheme) + ' polarity=' + str(polarity) +
                      ' exit=' + str(result.returncode), flush=True)
                for line in output.splitlines()[:4]:
                    print('  ' + line, flush=True)
builds = len(schemes) * 2
if before:
    print('RESULT Q16 pivot centre before: reproduced=' + str(failures) + '/' + str(builds),
          flush=True)
    # A before-run is a successful reproduction when every build fails.
    raise SystemExit(0 if failures == builds else 1)
print('RESULT Q16 pivot centre current PASS=' + str(builds - failures) +
      ' FAIL=' + str(failures), flush=True)
raise SystemExit(bool(failures))
PY
