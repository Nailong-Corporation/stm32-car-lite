#!/bin/sh
set -eu
cd "$(dirname "$0")/.."
BIN="${TMPDIR:-/tmp}/test_pre_turn_decel_smoothness"
cc -Wall -Wextra -Werror -std=c99 -O2 -Iinclude -Itest \
    -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
    src/braking_planner.c src/fast_math.c src/gray_sensor.c src/line_follow.c \
    src/odometry.c src/pid.c src/route.c src/speed_control.c \
    test/test_pre_turn_decel_smoothness.c -lm -o "$BIN"
"$BIN"
rm -f "$BIN"
