#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_gray16.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

echo "Running 16-ch GPIO & ADC mux driver HAL tests..."
for mode in 0 3; do
    for rev in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -DTEST_GRAY_DRIVER_ONLY -DGRAY_BUS_MODE="$mode" -DGRAY_CHANNEL_REVERSE="$rev" \
            -I"$project_dir/test/fakes" -I"$project_dir/include" \
            "$project_dir/test/test_gray_16ch.c" "$project_dir/src/gray_driver.c" \
            -o "$test_binary"
        ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
        UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
            "$test_binary"
    done
done

echo "Running 16-ch sensor, steering, and closed-loop tests..."
for invert in 0 1; do
    for seam in 0 1; do
        for route in 0 1; do
            for ignore_s9 in 0 1; do
                "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
                    -fsanitize=address,undefined -fno-omit-frame-pointer \
                    -DGRAY_BUS_MODE=0 -DGRAY_INVERT_ENABLED="$invert" \
                    -DFLOOR_SEAM_FILTER_ENABLED="$seam" -DPRESET_ROUTE_ENABLED="$route" \
                    -DGRAY_IGNORE_S9="$ignore_s9" \
                    -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
                    -I"$project_dir/include" \
                    "$project_dir/test/test_gray_16ch.c" \
                    "$project_dir/src/gray_sensor.c" "$project_dir/src/pid.c" \
                    "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
                    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
                    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
                    -lm -o "$test_binary"
                ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
                UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
                    "$test_binary"
            done
        done
    done
done
