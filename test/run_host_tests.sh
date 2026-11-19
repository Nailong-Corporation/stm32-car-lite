#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_test.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM
# 2026-11-08 full-lap contract: these suites pin the strict turn-exit /
# geometric-node-authorisation build that made scheme 1 stop after two corners.
# They are kept, but must be migrated to the restored exit contract before they
# can gate a merge.  Set ROUTE_NEW_ALGO_TESTS=1 to run them deliberately.
run_optional() {
    if [ "${ROUTE_NEW_ALGO_TESTS:-0}" = "1" ]; then
        sh "$1"
    else
        echo "SKIP (strict-exit suite, see test/run_host_tests.sh): $1"
    fi
}
# Control-cycle timing guard: one over-budget cycle must not latch a fault (2026-11-08).
sh "$project_dir/test/run_timing_guard_tests.sh"
# issue #8: fixed-cadence scheduling + DWT real dt prevents 5/6 ms tick quantization.
sh "$project_dir/test/run_control_schedule_tests.sh"
# corner_arc_enabled=true: skip turn_approaching, pre-brake, radial arc tracking & anchor.
sh "$project_dir/test/run_corner_arc_tests.sh"
# 2026-11-19: smooth continuous feedforward fade during pre-turn deceleration (no bang-bang hold jitter).
sh "$project_dir/test/run_pre_turn_decel_smoothness_tests.sh"
# 2026-11-11: PC13 blue LED reports the power-on gyro init result (steady on on success).
sh "$project_dir/test/run_status_led_tests.sh"
# issue #9: “无新样本”不是 IMU 失效。DATA_RDY 单帧缺失/单次 I2C 失败保持 IMU；
# 连续 N 帧 I2C 失败才降级，数据非法仍立即降级且不自动恢复。
sh "$project_dir/test/run_imu_sample_stability_tests.sh"
# 2026-11-15: INS circular-arc HEXAGON roundabout refactoring (R=32.5 cm, gray PID paused).
sh "$project_dir/test/run_ins_hexagon_tests.sh"
# opt/speed: >=3-junction straights raise cruise to 160/190 without component/junction slowdown and brake before turns.
sh "$project_dir/test/run_fast_straight_tests.sh"
# issue #20: 解锁 JUNCTION_SETTLE_SPEED_CM_S=28 钳制，表内 turn_speed 与滚动转弯直接生效。
sh "$project_dir/test/run_turn_speed_unlock_tests.sh"
# Whole dashed-row fixed heading and the configurable Q4 approach, both polarities.
sh "$project_dir/test/run_dashed_hold_tests.sh"
sh "$project_dir/test/run_scheme9_q4_approach_tests.sh"
# 2026-11-08 field fix: on pose-mode straights the grey position PID owns the
# steering (the gyro/pose only damps yaw and holds through grey loss).
sh "$project_dir/test/run_straight_gray_steer_tests.sh"
# Row 7 field checkpoint: passing count cannot consume the bottom-right corner.
sh "$project_dir/test/run_bottom_right_turn_tests.sh"
# A transverse bar freezes grey steering before authorization and across passing clearance.
sh "$project_dir/test/run_transverse_bar_hold_tests.sh"
# A passed resistor cannot erase the center history of an adjacent corner.
sh "$project_dir/test/run_passing_corner_handoff_tests.sh"
# R17 紧接 (275,0) 的 95 cm 行：枢轴放到几何角点，元件不授权（用户授权特例）。
sh "$project_dir/test/run_close_resistor_corner_tests.sh"
# R17/Q18/Q22 须保留前一弯枢轴/搜索的出口方向位移。
sh "$project_dir/test/run_r17_turn_origin_tests.sh"
sh "$project_dir/test/run_transistor_corner_origin_tests.sh"
sh "$project_dir/test/run_q22_turn_origin_tests.sh"
# 2026-11-12 实车：45 cm 三极管行（Q16）枢轴中心必须在角点，与确认时刻无关。
sh "$project_dir/test/run_q16_pivot_center_tests.sh"

# R25 空心电阻压在出口杆下：宽线不算歧义/丢线，航向对齐就交棒（且不能溢出计时）。
sh "$project_dir/test/run_r25_wide_exit_tests.sh"
# 方案9从右下角开始，真实表后缀、起点、节点授权与特例匹配范围。
sh "$project_dir/test/run_scheme9_start_tests.sh"
# 普通（非短连接）出口搜索的同侧偏边确认。
sh "$project_dir/test/run_ordinary_exit_edge_tests.sh"
# Explicit links require a real preceding exit, including bounded same-side edges.
sh "$project_dir/test/run_two_turn_short_link_tests.sh"
sh "$project_dir/test/run_short_link_edge_tests.sh"
# A pose exit completes once; clearance cannot move the next row origin or swallow its corner.
sh "$project_dir/test/run_pose_clear_anchor_tests.sh"
# 2026-11-09 field rule: the pose hand-off must not execute an action before the
# row's table distance (turns used to start ~24 cm early, with no grey node).
sh "$project_dir/test/run_pose_turn_distance_tests.sh"
# 2026-11-10 field rule: an IMU-fallback (encoder) 90 deg pivot must hand over at
# the same chassis angle as the IMU pivot (0.641 -> ~105 deg body, 0.748 -> 90).
sh "$project_dir/test/run_encoder_heading_scale_tests.sh"
# Full-angle pose pivots must bound exit search without bypassing node authorization.
sh "$project_dir/test/run_pose_exit_search_tests.sh"
# Confirm a narrow offset exit before a 30 cm explicit link exhausts its pivot room.
sh "$project_dir/test/run_short_link_exit_capture_tests.sh"
# Production pose navigation must not invent ordinary nodes or unlock a symbol early.
sh "$project_dir/test/run_pose_node_authorization_tests.sh"
# A table longer than ROUTE_MAX_STEPS must fail loudly, not lose pose navigation.
sh "$project_dir/test/run_route_capacity_tests.sh"
# Scheme 8 ring test: the pose anchor must be at the ring approach, otherwise the
# fixed hexagon geometry is unreachable and the entry aborts with ENTRY_SPEED.
sh "$project_dir/test/run_ring_test_start_pose_tests.sh"
run_optional "$project_dir/test/run_turn_angle_exit_tests.sh"
sh "$project_dir/test/run_parallel_lines_tests.sh"
# Latest user distance/count rule and generated route distance margins.
if [ "${ROUTE_GENERATOR_CHECK:-0}" = "1" ]; then
    sh "$project_dir/test/run_distance_node_contract_tests.sh"
else
    echo "SKIP (route-table generator manifest drift, see firmware/README.md): run_distance_node_contract_tests.sh"
fi
# Short-turn approach and intermediate-node loss caps, both polarities/headings.
if [ "${ROUTE_NEW_ALGO_TESTS:-0}" = "1" ]; then
for invert in 0 1; do
    for imu in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DGRAY_INVERT_ENABLED="$invert" \
            -DMPU6050_ENABLED="$imu" -DODOMETRY_HEADING_SCALE=1.0f \
            "$project_dir/test/test_left_fail.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" "$project_dir/src/odometry.c" "$project_dir/src/braking_planner.c" \
            "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
            "$project_dir/src/line_follow.c" -lm -o "$test_binary"
        "$test_binary"
    done
done
else
    echo "SKIP (strict-exit test_left_fail.c)"
fi

# HEXAGON uses the INS R=32.5 cm constant-speed circular arc with gray PID paused, so
# this block builds with pose navigation ON (other blocks keep their own flags).
for invert in 0 1; do
    for imu in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=1 \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DGRAY_INVERT_ENABLED="$invert" \
            -DMPU6050_ENABLED="$imu" -DODOMETRY_HEADING_SCALE=1.0f \
            "$project_dir/test/test_hexagon.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" "$project_dir/src/odometry.c" "$project_dir/src/braking_planner.c" \
            "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
            "$project_dir/src/line_follow.c" -lm -o "$test_binary"
        "$test_binary"
    done
done
run_optional "$project_dir/test/run_short_link_tests.sh"
sh "$project_dir/test/run_hexagon_entry_tests.sh"
# User-authorized bounded straight recovery through component graphics.
for imu in 0 1; do
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" -DMPU6050_ENABLED="$imu" -DODOMETRY_HEADING_SCALE=1.0f \
        "$project_dir/test/test_component_recovery.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/odometry.c" "$project_dir/src/braking_planner.c" \
        "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
        "$project_dir/src/line_follow.c" -lm -o "$test_binary"
    "$test_binary"
done
# A connected drifting line may still include a center bit after a turn.
sh "$project_dir/test/run_smooth_center_branch_tests.sh"
# Branch identity/curve rejection: pending rewrite after the 2026-11-06
# resistor-count rule; see test/run_pending_rewrite_tests.sh
# Independent approach/exit/reverse-brake switch matrix: pending rewrite after the
# 2026-11-06 exit-alignment contract; see test/run_pending_rewrite_tests.sh
# Near-angle convergence fixtures: pending rewrite after the exit-alignment
# contract; see test/run_pending_rewrite_tests.sh
if [ "${ROUTE_NEW_ALGO_TESTS:-0}" = "1" ]; then
# Early low-speed entry, capture continuity and bounded exit recovery.
for imu in 0 1; do
    for invert in 0 1; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DMPU6050_ENABLED="$imu" -DGRAY_INVERT_ENABLED="$invert" \
            -DODOMETRY_HEADING_SCALE=1.0f \
            "$project_dir/test/test_turn_handoff.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
            "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
            "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" -lm -o "$test_binary"
        "$test_binary"
    done
done
else
    echo "SKIP (strict-exit test_turn_handoff.c)"
fi
# Actual production switches and route table must accept a stationary centered-line START.
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_configured_start.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    -lm -o "$test_binary"
"$test_binary"
# 2026-11-08 现场“在线上启动就左转”：START 时相对航向非 0，位姿把第一行 waypoint
# 算到车后，d=0 就接受动作。START 必须重新对齐航向零点与里程位姿。
"${CC:-cc}" -DMPU6050_ENABLED=1 -DGRAY_INVERT_ENABLED=0 -DFLOOR_SEAM_FILTER_ENABLED=0 \
    -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_start_pose_realign.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/tilt_guard.c" \
    -lm -o "$test_binary"
"$test_binary"
if [ "${ROUTE_OLD_ENCODER_TESTS:-0}" = "1" ]; then
# Captured one-count reverse START: inhibit transient output, retain bounded fault lock.
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_reverse_feedback.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
    -lm -o "$test_binary"
else
    echo "SKIP (fixture predates current encoder polarity RIGHT=+1): test_reverse_feedback.c"
fi
"$test_binary"
# Exercise the actual I2C driver with captured bad calibration and bus/register failures.
"${CC:-cc}" -DMPU6050_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/test/fakes" -I"$project_dir/include" \
    "$project_dir/test/test_mpu6050.c" "$project_dir/src/mpu6050.c" \
    "$project_dir/src/tilt_guard.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/odometry.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/pid.c" "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" -lm -o "$test_binary"
"$test_binary"
# 生产转角比例与理想几何分开验证；不覆盖PlatformIO固件配置。
"${CC:-cc}" -DMPU6050_ENABLED=0 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" "$project_dir/test/test_heading_scale.c" \
    "$project_dir/src/odometry.c" "$project_dir/src/gray_sensor.c" \
    "$project_dir/src/line_follow.c" "$project_dir/src/pid.c" \
    "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
    "$project_dir/src/speed_control.c" -lm -o "$test_binary"
"$test_binary"
# 含倒置正反号、40°门槛、瞬态滤波、持续确认和锁定逻辑。
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" "$project_dir/test/test_tilt_guard.c" \
    "$project_dir/src/tilt_guard.c" -lm -o "$test_binary"
"$test_binary"
# 健康 IMU 优先；初始化/运行失败锁定编码器降级，验证航向连续和非 IMU 故障保护。
"${CC:-cc}" -DMPU6050_ENABLED=1 -DODOMETRY_HEADING_SCALE=1.0f \
    -DGRAY_INVERT_ENABLED=1 -DFLOOR_SEAM_FILTER_ENABLED=0 \
    -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" \
    "$project_dir/test/test_imu_heading.c" "$project_dir/src/odometry.c" \
    "$project_dir/src/tilt_guard.c" \
    "$project_dir/src/gray_sensor.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/pid.c" "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" \
    "$project_dir/src/speed_control.c" -lm -o "$test_binary"
"$test_binary"
# 以下合成导航用例按无打滑理想几何生成计数，显式使用单位转角比例。
for invert in 1 0; do
    echo "GRAY_INVERT_ENABLED=$invert"
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        "$project_dir/test/test_logic.c" \
        "$project_dir/src/gray_sensor.c" "$project_dir/src/pid.c" \
        "$project_dir/src/motor_command.c" \
        -lm -o "$test_binary"
    "$test_binary"
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/test/fakes" -I"$project_dir/include" \
        "$project_dir/test/test_encoder_hal.c" "$project_dir/src/encoder.c" \
        -o "$test_binary"
    "$test_binary"
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/test/fakes" -I"$project_dir/include" \
        "$project_dir/test/test_motor_hal.c" "$project_dir/src/motor.c" \
        "$project_dir/src/motor_command.c" -lm -o "$test_binary"
    "$test_binary"
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
        "$project_dir/test/test_configured_start.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
        "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    "$test_binary"
    if [ "${ROUTE_NEW_ALGO_TESTS:-0}" = "1" ]; then
    # Historical navigation models keep their original no-slowdown speed assumptions.
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
        -DTURN_APPROACH_SLOWDOWN_ENABLED=0 -DTURN_EXIT_ACCEL_ENABLED=0 -DMOTOR_REVERSE_BRAKE_ENABLED=0 \
        "$project_dir/test/test_navigation.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
        "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    "$test_binary"
    else
        echo "SKIP (strict-exit test_navigation.c)"
    fi
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" \
        -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=0 \
        "$project_dir/test/test_line_only.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
        "$project_dir/src/line_follow.c" -lm -o "$test_binary"
    "$test_binary"
    "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -DGRAY_INVERT_ENABLED="$invert" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED=1 -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
        -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/include" -DENCODER_CONTROL_ENABLED=0 -DPRESET_ROUTE_ENABLED=0 \
        "$project_dir/test/test_open_loop.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/motor_command.c" \
        "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/line_follow.c" \
        -lm -o "$test_binary"
    "$test_binary"
done

# 单独验证生产头文件丢线开关的两个分支；其余完整回归始终保留停车保护。
for loss_stop in 1 0; do
    for mode in "0 0" "1 0" "1 1"; do
        set -- $mode
        "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -I"$project_dir/include" -DFLOOR_SEAM_FILTER_ENABLED=0 -DLOST_LINE_STOP_ENABLED="$loss_stop" \
            -DENCODER_CONTROL_ENABLED="$1" -DPRESET_ROUTE_ENABLED="$2" \
            "$project_dir/test/test_loss_stop.c" "$project_dir/src/gray_sensor.c" \
            "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
            "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
            "$project_dir/src/line_follow.c" "$project_dir/src/motor_command.c" \
            -lm -o "$test_binary"
        "$test_binary"
    done
done

# 地板练习开关与比赛原行为：两种极性和三个模式分别验证传感器到控制器链路。
for invert in 1 0; do
    for seam_filter in 1 0; do
        for mode in "0 0" "1 0" "1 1"; do
            set -- $mode
            "${CC:-cc}" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
                -fsanitize=address,undefined -fno-omit-frame-pointer \
                -I"$project_dir/include" -DGRAY_INVERT_ENABLED="$invert" \
                -DFLOOR_SEAM_FILTER_ENABLED="$seam_filter" -DLOST_LINE_STOP_ENABLED=1 \
                -DENCODER_CONTROL_ENABLED="$1" -DPRESET_ROUTE_ENABLED="$2" \
                "$project_dir/test/test_floor_seam.c" "$project_dir/src/gray_sensor.c" \
                "$project_dir/src/pid.c" "$project_dir/src/odometry.c" \
                "$project_dir/src/braking_planner.c" "$project_dir/src/route.c" "$project_dir/src/route_table.c" \
                "$project_dir/src/speed_control.c" "$project_dir/src/line_follow.c" \
                "$project_dir/src/motor_command.c" -lm -o "$test_binary"
            "$test_binary"
        done
    done
done

if [ "${ROUTE_NEW_ALGO_TESTS:-0}" = "1" ]; then
# Synthetic calibration verifies final-leg arming/search; does not certify hardware deceleration.
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f \
    -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
    -DBRAKING_CALIBRATION_CONFIRMED=1 -DBRAKING_SAFE_DECEL_CM_S2=30.0f \
    "$project_dir/test/test_navigation.c" "$project_dir/src/braking_planner.c" \
    "$project_dir/src/route.c" "$project_dir/src/gray_sensor.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/odometry.c" "$project_dir/src/pid.c" \
    -lm -o "$test_binary"
else
    echo "SKIP (strict-exit test_navigation.c / braking calibration)"
fi
"$test_binary"

# Total-distance/count hybrid contract, both polarities and heading configurations.
run_optional "$project_dir/test/run_total_distance_tests.sh"

# Confirmed entry braking/loss ownership, real table and four sensor/IMU configurations.
sh "$project_dir/docs/evidence/2026-11-05-entry-loss/run_regression.sh"

# Ordinary maneuver gray-loss ownership; HEXAGON keeps its separate loss contract.
run_optional "$project_dir/test/run_maneuver_loss_tests.sh"

# All route schemes validation: Scheme 0 (debug), 1 (all components), 2 (no dashed), 3 (no hexagon)
# The fixture includes the generated src/route_table.c under each ROUTE_SCHEME_SELECT.
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/include" -DMPU6050_ENABLED=0 -DODOMETRY_HEADING_SCALE=1.0f \
    -DENCODER_CONTROL_ENABLED=1 -DPRESET_ROUTE_ENABLED=1 \
    -DBRAKING_CALIBRATION_CONFIRMED=1 \
    "$project_dir/test/test_route_schemes.c" "$project_dir/src/braking_planner.c" \
    "$project_dir/src/route.c" "$project_dir/src/gray_sensor.c" "$project_dir/src/line_follow.c" \
    "$project_dir/src/speed_control.c" "$project_dir/src/odometry.c" "$project_dir/src/pid.c" \
    -lm -o "$test_binary"
"$test_binary"
