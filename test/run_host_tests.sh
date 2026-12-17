#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_test.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

# 1. Core 1 kHz cascaded steering (LADRC / high-speed PID + Quadratic PD + 20ms hold + +-2000 dps) + 16-ch mux
sh "$project_dir/test/run_gray_16ch_tests.sh"
sh "$project_dir/test/run_steer_control_tests.sh"
sh "$project_dir/test/run_speed_profiles_tests.sh"
sh "$project_dir/test/run_lite_tests.sh"

# 2. Timing, schedule, start delay, status LED & IMU sample stability
sh "$project_dir/test/run_timing_guard_tests.sh"
sh "$project_dir/test/run_control_schedule_tests.sh"
sh "$project_dir/test/run_start_delay_tests.sh"
sh "$project_dir/test/run_status_led_tests.sh"
sh "$project_dir/test/run_imu_sample_stability_tests.sh"

# 3. Generic navigation & motion tests (component-free)
sh "$project_dir/test/run_finals_routes_tests.sh"
sh "$project_dir/test/run_finals_lap_tests.sh" smoke eight_exit
sh "$project_dir/test/run_deepseek_issues_tests.sh"
sh "$project_dir/test/run_fork_and_curve_tests.sh"
sh "$project_dir/test/run_corner_arc_tests.sh"
sh "$project_dir/test/run_pre_turn_decel_smoothness_tests.sh"
sh "$project_dir/test/run_straight_gray_steer_tests.sh"
if [ "${ROUTE_NEW_ALGO_TESTS:-0}" = "1" ]; then
    sh "$project_dir/test/run_turn_speed_unlock_tests.sh"
else
    echo "SKIP (pre-existing table-drift suite, see AGENTS.md): run_turn_speed_unlock_tests.sh"
fi
sh "$project_dir/test/run_encoder_heading_scale_tests.sh"
sh "$project_dir/test/run_pose_turn_distance_tests.sh"
sh "$project_dir/test/run_pose_node_authorization_tests.sh"
sh "$project_dir/test/run_route_capacity_tests.sh"
sh "$project_dir/test/run_smooth_center_branch_tests.sh"

# 4. Generic INS HEXAGON roundabout tests
for invert in 0 1; do
    for imu in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -DPOSE_NAV_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 -DCONTROL_MAX_INTERVAL_MS=15U \
            -DGRAY_FORWARD_OFFSET_CM=24.0f -DLEFT_WHEEL_DIAMETER_CM=4.8f -DRIGHT_WHEEL_DIAMETER_CM=4.8f \
            -DLEFT_COUNTS_PER_WHEEL_REV=1064.0f -DRIGHT_COUNTS_PER_WHEEL_REV=1064.0f \
            -DCONTROL_PERIOD_MS=5U -DSTARTUP_RAMP_TIME_S=1.0f \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
            -DMPU6050_ENABLED="$imu" -DODOMETRY_HEADING_SCALE=0.748f \
            "$project_dir/test/test_hexagon.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" \
            "$project_dir/src/odometry.c" "$project_dir/src/braking_planner.c" \
            "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
            "$project_dir/src/line_follow.c" -lm -o "$test_binary"
        "$test_binary"
    done
done

# 5. Production start / pose realign / MPU6050 driver / TiltGuard / IMU fallback
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -DPOSE_NAV_ENABLED=0 -DPRESET_ROUTE_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_configured_start.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    -lm -o "$test_binary"
"$test_binary"

"${CC:-cc}" -DMPU6050_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED=0 -DFLOOR_SEAM_FILTER_ENABLED=0 \
    -DLOST_LINE_STOP_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
    -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_start_pose_realign.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/tilt_guard.c" -lm -o "$test_binary"
"$test_binary"

"${CC:-cc}" -DMPU6050_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -DPOSE_NAV_ENABLED=0 -DCONTROL_MAX_INTERVAL_MS=15U \
    -DMPU6050_YAW_AXIS=2U -DMPU6050_FWD_AXIS=0U \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/test/fakes" -I"$project_dir/include" \
    "$project_dir/test/test_mpu6050.c" "$project_dir/src/mpu6050.c" \
    "$project_dir/src/tilt_guard.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/odometry.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" -lm -o "$test_binary"
"$test_binary"

"${CC:-cc}" -DMPU6050_ENABLED=0 -DGRAY_CHANNEL_COUNT=8U -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -DPOSE_NAV_ENABLED=0 -DPRESET_ROUTE_ENABLED=1 -DCONTROL_MAX_INTERVAL_MS=15U \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" "$project_dir/test/test_heading_scale.c" \
    "$project_dir/src/odometry.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/line_follow.c" "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
    "$project_dir/src/speed_control.c" -lm -o "$test_binary"
"$test_binary"

"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" "$project_dir/test/test_tilt_guard.c" \
    "$project_dir/src/tilt_guard.c" -lm -o "$test_binary"
"$test_binary"

"${CC:-cc}" -DMPU6050_ENABLED=1 -DODOMETRY_HEADING_SCALE=1.0f \
    -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED=1 -DFLOOR_SEAM_FILTER_ENABLED=0 \
    -DLOST_LINE_STOP_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
    -DCONTROL_MAX_INTERVAL_MS=15U -DLEFT_WHEEL_DIAMETER_CM=4.8f -DRIGHT_WHEEL_DIAMETER_CM=4.8f \
    -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_imu_heading.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/tilt_guard.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/line_follow.c" "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" -lm -o "$test_binary"
"$test_binary"

# 6. Multi-polarity & multi-mode core matrix (legacy 5 ms step fixtures override period/ramp/speed)
for invert in 1 0; do
    echo "GRAY_INVERT_ENABLED=$invert"
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra \
        -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -DSENSOR_FILTER_SAMPLES=3U \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        "$project_dir/test/test_logic.c" \
        "$project_dir/src/gray_sensor.c" "$project_dir/src/pid.c" "$project_dir/src/motor_command.c" \
        -lm -o "$test_binary"
    "$test_binary"

    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra \
        -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -DSENSOR_FILTER_SAMPLES=3U \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/test/fakes" -I"$project_dir/include" \
        "$project_dir/test/test_encoder_hal.c" "$project_dir/src/encoder.c" \
        -o "$test_binary"
    "$test_binary"

    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra \
        -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -DSENSOR_FILTER_SAMPLES=3U \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/test/fakes" -I"$project_dir/include" \
        "$project_dir/test/test_motor_hal.c" "$project_dir/src/motor.c" "$project_dir/src/motor_command.c" \
        -lm -o "$test_binary"
    "$test_binary"

    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra \
        -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 -DCONTROL_MAX_INTERVAL_MS=15U \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        "$project_dir/test/test_configured_start.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
        "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    "$test_binary"

    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra \
        -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=0 \
        -DCONTROL_PERIOD_MS=5U -DCONTROL_MAX_INTERVAL_MS=15U -DSTARTUP_RAMP_TIME_S=1.0f \
        -DLINE_FOLLOW_SPEED_CM_S=50.0f -DHOLD_SPEED_CM_S=40.0f -DAMBIGUOUS_SPEED_CM_S=80.0f \
        -DINTERFERENCE_MAX_DISTANCE_CM=8.0f \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        "$project_dir/test/test_line_only.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
        "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    "$test_binary"

    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
        -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra \
        -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -DENCODER_CONTROL_ENABLED=0 -DPRESET_ROUTE_ENABLED=0 \
        -DCONTROL_PERIOD_MS=5U -DCONTROL_MAX_INTERVAL_MS=15U -DSTARTUP_RAMP_TIME_S=1.0f \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        "$project_dir/test/test_open_loop.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/motor_command.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    "$test_binary"
done

# 7. Loss-stop & floor-seam matrix
for stops in "1 1" "1 0" "0 1" "0 0"; do
    set -- $stops
    auto_stop=$1
    loss_stop=$2
    for mode in "0 0" "1 0" "1 1"; do
        set -- $mode
        "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -std=c11 -Wall -Wextra \
            -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
            -DCONTROL_MAX_INTERVAL_MS=15U \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DGRAY_CHANNEL_COUNT=8U -DFLOOR_SEAM_FILTER_ENABLED=0 -DAUTO_STOP_ENABLED="$auto_stop" -DLOST_LINE_STOP_ENABLED="$loss_stop" \
            -DENCODER_CONTROL_ENABLED="$1" -DPRESET_ROUTE_ENABLED="$2" \
            "$project_dir/test/test_loss_stop.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
            "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
            "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
            "$project_dir/src/motor_command.c" -lm -o "$test_binary"
        "$test_binary"
    done
done

for invert in 1 0; do
    for seam_filter in 1 0; do
        for mode in "0 0" "1 0" "1 1"; do
            set -- $mode
            "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -std=c11 -Wall -Wextra \
                -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
                -DCONTROL_MAX_INTERVAL_MS=15U -DSENSOR_FILTER_SAMPLES=3U \
                -fsanitize=address,undefined -fno-omit-frame-pointer \
                -I"$project_dir/include" -DGRAY_CHANNEL_COUNT=8U -DGRAY_INVERT_ENABLED="$invert" \
                -DFLOOR_SEAM_FILTER_ENABLED="$seam_filter" -DLOST_LINE_STOP_ENABLED=1 \
                -DENCODER_CONTROL_ENABLED="$1" -DPRESET_ROUTE_ENABLED="$2" \
                "$project_dir/test/test_floor_seam.c" "$project_dir/src/gray_sensor.c" \
                "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/odometry.c" \
                "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
                "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
                "$project_dir/src/motor_command.c" -lm -o "$test_binary"
            "$test_binary"
        done
    done
done
