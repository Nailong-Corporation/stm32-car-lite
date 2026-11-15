#!/bin/sh
# 2026-11-15: INS circular-arc HEXAGON roundabout refactoring regression tests.
# Verifies constant-speed R=32.5 cm INS circular arc (CW/CCW), gray PID pause &
# full immunity (0x00/0xFF/0x66/0x99/0x01/0x80/287° false crossing), post-HEXAGON
# segment gap, IMU mid-arc fallback, preceding turn crawl origin anchoring,
# legacy !pose_mode compatibility, and real route_table.c Schemes 1, 2, 5, 6, 10.
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_ins_hexagon.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

common_srcs="
$project_dir/src/gray_sensor.c
$project_dir/src/pid.c
$project_dir/src/odometry.c
$project_dir/src/braking_planner.c
$project_dir/src/route.c
$project_dir/src/speed_control.c
$project_dir/src/line_follow.c
"

run_test() {
    src="$1"
    invert="$2"
    imu="$3"
    extra_flag="$4"
    # shellcheck disable=SC2086
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic \
        -g -DPOSE_NAV_ENABLED=1 -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" -DGRAY_INVERT_ENABLED="$invert" \
        -DMPU6050_ENABLED="$imu" $extra_flag \
        "$project_dir/test/$src" $common_srcs -lm -o "$test_binary"
    "$test_binary"
}

for invert in 0 1; do
    for imu in 0 1; do
        run_test "test_hexagon.c" "$invert" "$imu" ""
        run_test "test_hexagon.c" "$invert" "$imu" "-DODOMETRY_HEADING_SCALE=1.0f"
        run_test "test_ins_hexagon_schemes.c" "$invert" "$imu" ""
    done
done
