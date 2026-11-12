#!/bin/sh
# 虚线行（x=55 的 5/5 cm 虚线）特殊处理：短划之间的空白不按丢线停车，
# 但持续空白仍要停车。合成输入、真实表与巡线/位姿逻辑。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_dashed_hold.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
for scheme in 1 4 5 8 9; do
for invert in 0 1; do
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -DPOSE_NAV_ENABLED=1 -DMPU6050_ENABLED=1 \
    -DROUTE_SCHEME_SELECT="$scheme" -DGRAY_INVERT_ENABLED="$invert" -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_dashed_hold.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "${DASHED_ROUTE_SOURCE:-$project_dir/src/route.c}" \
    "$project_dir/src/speed_control.c" "${DASHED_LINE_SOURCE:-$project_dir/src/line_follow.c}" \
    "$project_dir/src/route_table.c" \
    -lm -o "$test_binary"
"$test_binary"
done
done
