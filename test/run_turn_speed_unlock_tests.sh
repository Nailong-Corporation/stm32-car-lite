#!/bin/sh
# Issue #20: 解锁转弯轮速上限，验证路径表 turn_speed 在入口门禁、弯前包络、
# 全排横线保持、转前直走、单轮枢轴、滚动圆弧与环岛中均直接生效。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_turn_speed.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for invert in 0 1; do
    for imu in 0 1; do
        for pose in 0 1; do
            "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers \
                -Werror -pedantic -g -fsanitize=address,undefined -fno-omit-frame-pointer \
                -DGRAY_INVERT_ENABLED="$invert" -DMPU6050_ENABLED="$imu" \
                -DPOSE_NAV_ENABLED="$pose" -DODOMETRY_HEADING_SCALE=1.0f \
                -I"$project_dir/include" \
                "$project_dir/test/test_turn_speed_unlock.c" \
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
