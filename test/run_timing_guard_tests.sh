#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_timing_guard.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_timing_guard.c" \
    "$project_dir/src/timing_guard.c" -o "$test_binary"
"$test_binary"
