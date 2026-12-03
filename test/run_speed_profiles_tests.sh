#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_speed_profiles.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for profile in 1 2 3; do
    for esc in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" \
            -DPRESET_ROUTE_ENABLED=0 \
            -DGRAY_CHANNEL_COUNT=8U \
            -DSPEED_PROFILE="$profile" \
            -DESC_ENABLED="$esc" \
            "$project_dir/test/test_speed_profiles.c" \
            "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" \
            "$project_dir/src/steer_control.c" \
            "$project_dir/src/odometry.c" \
            "$project_dir/src/braking_planner.c" \
            "$project_dir/src/route.c" \
            "$project_dir/src/speed_control.c" \
            "$project_dir/src/line_follow.c" \
            -lm -o "$test_binary"
        "$test_binary"
    done
done
