#!/bin/sh
# R25 宽线出口：宽线图形 + 航向对齐 = 出口已过（不按丢线/歧义停车）。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_r25_wide.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
"${CC:-cc}" -std=c11 -Wall -Wextra -Werror -pedantic -g -DPOSE_NAV_ENABLED=1 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_r25_wide_exit.c" "$project_dir/src/route.c" \
    "$project_dir/src/gray_sensor.c" "$project_dir/src/braking_planner.c" \
    "$project_dir/src/route_table.c" \
    -lm -o "$test_binary"
"$test_binary"
