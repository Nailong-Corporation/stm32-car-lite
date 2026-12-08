#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_corner_arc.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for invert in 0 1; do
    for imu in 0 1; do
        for pose in 0 1; do
            "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers \
                -Werror -pedantic -g -fsanitize=address,undefined -fno-omit-frame-pointer \
                -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" -DMPU6050_ENABLED="$imu" \
                -DPOSE_NAV_ENABLED="$pose" -DODOMETRY_HEADING_SCALE=0.748f \
                -DPRESET_ROUTE_ENABLED=1 -DCONTROL_MAX_INTERVAL_MS=15U -DWHEEL_TRACK_CM=14.0f \
                -DGRAY_FORWARD_OFFSET_CM=24.0f -DCORNER_ARC_RADIUS_CM=13.0f \
                -DCORNER_ARC_SETTLE_RAD=0.45f -DCORNER_ARC_SETTLE_ACCEL_RAD_S2=16.0f \
                -DBRAKING_SAFE_DECEL_CM_S2=115.0f -DVEHICLE_MAX_SPEED_CM_S=190.0f \
                -DPOST_TURN_SLOW_ACCEL_CM_S2=50.0f -DPOST_TURN_UNALIGNED_SPEED_CM_S=55.0f \
                -DTURN_EXIT_ACCEL_CM_S2=400.0f -DLEFT_WHEEL_DIAMETER_CM=4.8f \
                -DRIGHT_WHEEL_DIAMETER_CM=4.8f -DLEFT_COUNTS_PER_WHEEL_REV=1064.0f \
                -DRIGHT_COUNTS_PER_WHEEL_REV=1064.0f -DTRACTION_REAR_LOAD_SHARE=0.0f \
                -I"$project_dir/include" \
                "$project_dir/test/test_corner_arc.c" \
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
    done
done
