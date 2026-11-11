#!/bin/sh
# 2026-11-11: 方案 8 环岛单独测试的起跑位姿锚点与 HEXAGON 入环回归。
# 方案 8 必须锚在 (345,110) 朝南，否则固定的环岛几何不可达，入环阶段
# 35 cm 后 ENTRY_SPEED；其它方案必须继续使用生产起点 P(0,110) 朝北。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_ring_start_pose.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
for scheme in 8 1; do
    for invert in 0 1; do
        for imu in 0 1; do
            "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
                -fsanitize=address,undefined -fno-omit-frame-pointer \
                -DPOSE_NAV_ENABLED=1 -DROUTE_SCHEME_SELECT="$scheme" \
                -DGRAY_INVERT_ENABLED="$invert" -DMPU6050_ENABLED="$imu" \
                -I"$project_dir/include" "$project_dir/test/test_ring_test_start_pose.c" \
                "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
                "$project_dir/src/gray_sensor.c" -lm -o "$test_binary"
            "$test_binary"
        done
    done
done
