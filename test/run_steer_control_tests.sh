#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_steer_control.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for mode in 1 2; do
    for invert in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" \
            -DSTEER_INNER_MODE="$mode" \
            -DGRAY_CHANNEL_COUNT=8U \
            -DGRAY_INVERT_ENABLED="$invert" \
            -DMPU6050_ENABLED=1 \
            -DPOSE_NAV_ENABLED=0 \
            -DPRESET_ROUTE_ENABLED=0 \
            "$project_dir/test/test_steer_control.c" \
            "$project_dir/src/steer_control.c" \
            "$project_dir/src/fast_math.c" \
            "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" \
            "$project_dir/src/odometry.c" \
            "$project_dir/src/braking_planner.c" \
            "$project_dir/src/route.c" \
            "$project_dir/src/speed_control.c" \
            "$project_dir/src/line_follow.c" \
            -lm -o "$test_binary"
        "$test_binary"
    done
done
