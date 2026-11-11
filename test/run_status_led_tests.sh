#!/bin/sh
# 2026-11-11: PC13 blue LED reports the power-on gyro init result (steady on on success).
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_status_led.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
for active_low in 0 1; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -DSTATUS_LED_ACTIVE_LOW="$active_low" \
        -I"$project_dir/test/fakes" -I"$project_dir/include" \
        "$project_dir/test/test_status_led.c" "$project_dir/src/status_led.c" -o "$test_binary"
    "$test_binary"
done
