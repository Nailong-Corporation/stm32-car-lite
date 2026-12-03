#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_straight_gray.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
# 2026-11-08 field regression: the pose-mode straight branch must steer with the
# grey position PID (gyro only damps yaw), and pose drift must not veto a visible
# narrow line. Host build needs a synthetic IMU heading, hence MPU6050_ENABLED=1.
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=1 \
    -DPRESET_ROUTE_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U -DCONTROL_MAX_INTERVAL_MS=15U \
    -DGRAY_FORWARD_OFFSET_CM=24.0f -DBRAKING_SAFE_DECEL_CM_S2=115.0f \
    -DLEFT_WHEEL_DIAMETER_CM=4.8f -DRIGHT_WHEEL_DIAMETER_CM=4.8f \
    -DMPU6050_ENABLED=1 -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_straight_gray_steer.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    -lm -o "$test_binary"
"$test_binary"
