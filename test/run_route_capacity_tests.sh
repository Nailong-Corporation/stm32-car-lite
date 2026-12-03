#!/bin/sh
# 2026-11-10: a table longer than ROUTE_MAX_STEPS must fail at START instead of
# silently disabling pose navigation (rolling arc, braking envelope, ring checks).
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_route_capacity.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
for invert in 0 1; do
    for imu in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -DPOSE_NAV_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" -DMPU6050_ENABLED="$imu" \
            -I"$project_dir/include" "$project_dir/test/test_route_capacity.c" \
            "$project_dir/src/route.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/braking_planner.c" -lm -o "$test_binary"
        "$test_binary"
    done
done
