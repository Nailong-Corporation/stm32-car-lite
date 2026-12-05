#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_deepseek_issues.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

for invert in 0 1; do
    # 1. Default pure line-following build (PRESET_ROUTE_ENABLED=0, ESC_ENABLED=0 and ESC_ENABLED=1)
    for esc in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" -DPRESET_ROUTE_ENABLED=0 -DESC_ENABLED="$esc" \
            -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
            -I"$project_dir/include" \
            "$project_dir/test/test_deepseek_issues.c" \
            "$project_dir/src/gray_sensor.c" "$project_dir/src/pid.c" \
            "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
            "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
            "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
            -lm -o "$test_binary"
        ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
        UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
            "$test_binary"
    done

    # 2. Route navigation build (PRESET_ROUTE_ENABLED=1, POSE_NAV_ENABLED=1)
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" -DPRESET_ROUTE_ENABLED=1 \
        -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
        -DROUTE_START_X_CM=0.0f -DROUTE_START_Y_CM=0.0f -DROUTE_START_HEADING_RAD=0.0f \
        -I"$project_dir/include" \
        "$project_dir/test/test_deepseek_issues.c" \
        "$project_dir/src/gray_sensor.c" "$project_dir/src/pid.c" \
        "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
        "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
    UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
        "$test_binary"
done
