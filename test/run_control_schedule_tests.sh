#!/bin/sh
# issue #8：固定节拍调度 + DWT 真实 dt，防止 1 ms tick 量化导致 5/6 ms 摆动。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_control_schedule.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for invert in 0 1; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/test/fakes" -I"$project_dir/include" -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DCONTROL_PERIOD_MS=5U -DCONTROL_MAX_INTERVAL_MS=15U -DSENSOR_FILTER_SAMPLES=3U \
        -DLEFT_WHEEL_DIAMETER_CM=4.8f -DRIGHT_WHEEL_DIAMETER_CM=4.8f \
        -DLEFT_COUNTS_PER_WHEEL_REV=1064.0f -DRIGHT_COUNTS_PER_WHEEL_REV=1064.0f \
        -DENCODER_CONTROL_ENABLED=1 -DMPU6050_ENABLED=0 -DPOSE_NAV_ENABLED=0 \
        "$project_dir/test/test_control_schedule.c" \
        "$project_dir/src/control_schedule.c" \
        "$project_dir/src/fast_math.c" \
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
