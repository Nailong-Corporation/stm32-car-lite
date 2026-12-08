#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
BIN="${TMPDIR:-/tmp}/test_pre_turn_decel_smoothness"
cc -Wall -Wextra -Werror -std=c99 -O2 -Iinclude -Itest \
    -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
    -DGRAY_CHANNEL_COUNT=8U \
    -DCONTROL_MAX_INTERVAL_MS=15U -DGRAY_FORWARD_OFFSET_CM=24.0f -DBRAKING_SAFE_DECEL_CM_S2=115.0f \
    -DVEHICLE_MAX_SPEED_CM_S=190.0f -DTARGET_RISE_CM_S2=1000.0f \
    -DLEFT_WHEEL_DIAMETER_CM=4.8f -DRIGHT_WHEEL_DIAMETER_CM=4.8f \
    -DLEFT_COUNTS_PER_WHEEL_REV=1064.0f -DRIGHT_COUNTS_PER_WHEEL_REV=1064.0f \
    -DTRACTION_REAR_LOAD_SHARE=0.0f \
    src/braking_planner.c src/fast_math.c src/gray_sensor.c src/line_follow.c \
    src/odometry.c src/pid.c src/steer_control.c src/route.c src/speed_control.c \
    test/test_pre_turn_decel_smoothness.c -lm -o "$BIN"
"$BIN"
rm -f "$BIN"
