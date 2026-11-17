#!/bin/sh
# 2026-11-17: 转弯后灰度居中 + 实际航向对准门控加速回归（8 组配置 ASan/UBSan）。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
bin_dir=$(mktemp -d "${TMPDIR:-/tmp}/car_post_turn_align.XXXXXX")
trap 'rm -rf "$bin_dir"' EXIT HUP INT TERM

for invert in 0 1; do
    for imu in 0 1; do
        for pose in 1 0; do
            bin="$bin_dir/test_${invert}_${imu}_${pose}"
            "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
                -fsanitize=address,undefined -fno-omit-frame-pointer \
                -I"$project_dir/include" \
                -DGRAY_INVERT_ENABLED="$invert" \
                -DMPU6050_ENABLED="$imu" \
                -DPOSE_NAV_ENABLED="$pose" \
                "$project_dir/test/test_post_turn_align_accel.c" \
                "$project_dir/src/gray_sensor.c" \
                "$project_dir/src/pid.c" \
                "$project_dir/src/odometry.c" \
                "$project_dir/src/braking_planner.c" \
                "$project_dir/src/route.c" \
                "$project_dir/src/speed_control.c" \
                "$project_dir/src/line_follow.c" \
                -lm -o "$bin"
            ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
            UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
                "$bin"
        done
    done
done
