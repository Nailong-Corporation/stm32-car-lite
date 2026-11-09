#!/bin/sh
# 2026-11-09 现场：位姿交棒必须等本行表内段距（表=几何-5）后才允许执行动作；
# 提前出现的灰度节点只能按“通过型节点”计数。圆弧/90° 枢轴保留原来的前杆提前量。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_pose_turn_distance.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
for invert in 0 1; do
    for imu in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -DPOSE_NAV_ENABLED=1 -DGRAY_INVERT_ENABLED="$invert" -DMPU6050_ENABLED="$imu" \
            -I"$project_dir/include" "$project_dir/test/test_pose_turn_distance.c" \
            "$project_dir/src/route.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/braking_planner.c" -lm -o "$test_binary"
        "$test_binary"
    done
done
