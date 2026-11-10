#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_parallel_lines.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
for invert in 0 1; do
    for seam in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DGRAY_INVERT_ENABLED="$invert" \
            -DFLOOR_SEAM_FILTER_ENABLED="$seam" \
            "$project_dir/test/test_parallel_lines.c" \
            "$project_dir/src/gray_sensor.c" -lm -o "$test_binary"
        "$test_binary"
    done
done
