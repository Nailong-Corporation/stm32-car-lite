#!/bin/sh
set -eu

CC="${CC:-cc}"
CFLAGS="-std=c11 -Wall -Wextra -Werror -O1 -g -fsanitize=address,undefined -DHOST_UNIT_TEST -DPRESET_ROUTE_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U -Iinclude"

for invert in 0 1; do
    out="/tmp/test_lite_refactor_inv${invert}"
    "$CC" $CFLAGS -DGRAY_INVERT_ENABLED="$invert" \
        test/test_lite_refactor.c \
        src/esc.c \
        src/tilt_guard.c \
        src/fast_math.c \
        src/gray_sensor.c \
        src/odometry.c \
        src/pid.c \
        src/steer_control.c \
        src/speed_control.c \
        src/braking_planner.c \
        src/route.c \
        src/line_follow.c \
        -lm -o "$out"
    echo "=== GRAY_INVERT_ENABLED=$invert ==="
    "$out"
done
