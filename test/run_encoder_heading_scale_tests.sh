#!/bin/sh
# 2026-11-10 field regression: an IMU-fallback (encoder) 90 deg pivot must hand
# over at the same chassis angle as the IMU pivot.  Pins ODOMETRY_HEADING_SCALE
# against the measured slip gain (0.641 handed over ~14 deg late -> 105 deg body).
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_encoder_heading_scale.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
# MPU6050_ENABLED=1: the test feeds a synthetic IMU heading for the reference path.
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -DPOSE_NAV_ENABLED=1 -DMPU6050_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
    -DGRAY_CHANNEL_COUNT=8U \
    -DCONTROL_MAX_INTERVAL_MS=15U -DGRAY_FORWARD_OFFSET_CM=24.0f -DBRAKING_SAFE_DECEL_CM_S2=115.0f \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" "$project_dir/test/test_encoder_heading_scale.c" \
    "$project_dir/src/gray_sensor.c" "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    -lm -o "$test_binary"
"$test_binary"
