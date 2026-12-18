#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_finals_routes.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

common_sources="
$project_dir/src/gray_sensor.c
$project_dir/src/pid.c
$project_dir/src/steer_control.c
$project_dir/src/odometry.c
$project_dir/src/braking_planner.c
$project_dir/src/route.c
$project_dir/src/route_table.c
$project_dir/src/speed_control.c
$project_dir/src/line_follow.c
$project_dir/src/fast_math.c
"

# 1. Verify all 8 (ROUTE_TRACK_SIDE, ROUTE_GRID_MODE) combinations map cleanly & validate
for side in 0 1; do
    for grid in 138 349 248 468; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
            -DGRAY_CHANNEL_COUNT=16U -DROUTE_TRACK_SIDE="$side" -DROUTE_GRID_MODE="$grid" \
            -I"$project_dir/include" -DHOST_UNIT_TEST "$project_dir/src/esc.c" \
            "$project_dir/test/test_finals_routes.c" "$project_dir/test/test_triangle_sim.c" $common_sources \
            -lm -o "$test_binary"
        ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
        UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
            "$test_binary"
    done
done

# 2. Verify explicit ROUTE_SCHEME_SELECT=0 placeholder table compiles & validates
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
    -DGRAY_CHANNEL_COUNT=16U -DROUTE_SCHEME_SELECT=0 \
    -I"$project_dir/include" \
    "$project_dir/test/test_finals_routes.c" $common_sources \
    -lm -o "$test_binary"
ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
    "$test_binary"

# 3. 比较实际编译出的九个字段，覆盖宏展开和共享的入格前和出格后路径。
python3 - "$project_dir" "$test_binary" <<'EOF'
import os, subprocess, sys

root, exe = sys.argv[1:]
probe = """
#include "route.h"
#include <stdio.h>
int main(void) {
    for (size_t i = 0; i < route_count; ++i) {
        const RouteStep *s = &route[i];
        int action = s->action;
#if ROUTE_SCHEME_IS_B
        switch (s->action) {
        case LEFT: action = RIGHT; break;
        case RIGHT: action = LEFT; break;
        case FORK_LEFT: action = FORK_RIGHT; break;
        case FORK_RIGHT: action = FORK_LEFT; break;
        default: break;
        }
#endif
        float angle = ROUTE_SCHEME_IS_B ? -s->angle_deg : s->angle_deg;
        printf("%a %u %d %d %a %a %d %a %a\\n", s->segment_length_cm, (unsigned)s->junction_count,
               action, s->cruise_speed, s->turn_speed, angle == 0 ? 0.0f : angle,
               s->corner_arc_enabled, s->turn_approach_cm, s->arc_radius_cm);
    }
}
"""
for fan in (0, 1):
    tables = {}
    for scheme in range(1, 9):
        subprocess.run([os.getenv("CC", "cc"), "-std=c11", "-Iinclude", "-DHOST_UNIT_TEST",
                        f"-DROUTE_SCHEME_SELECT={scheme}", f"-DESC_ENABLED={fan}", "src/route_table.c",
                        "-x", "c", "-", "-o", exe], input=probe, text=True, cwd=root, check=True)
        rows = subprocess.check_output([exe], text=True).splitlines()
        assert len(rows) == 33, (scheme, len(rows))
        tables[scheme] = rows
        assert rows[:6] == tables[1][:6], (fan, scheme, "pre-grid rows differ")
        assert rows[24:] == tables[1][24:], (fan, scheme, "post-grid rows differ")
    for a, b in [(1, 4), (2, 5), (3, 6), (7, 8)]:
        for i, (x, y) in enumerate(zip(tables[a], tables[b])):
            assert x == y, (fan, a, b, i, x, y)
print("PASS finals_routes mirror check (4 A/B pairs, both fan modes, shared steps 0..5 and 24..32)")
EOF
