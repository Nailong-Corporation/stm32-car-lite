#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_fork_curve.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for invert in 0 1; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
        -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -I"$project_dir/include" \
        "$project_dir/test/test_fork_and_curve.c" \
        "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" \
        "$project_dir/src/steer_control.c" \
        "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" \
        "$project_dir/src/route.c" \
        "$project_dir/src/speed_control.c" \
        "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
    UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
        "$test_binary"
done
