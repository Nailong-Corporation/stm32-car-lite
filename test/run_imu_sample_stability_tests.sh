#!/bin/sh
# issue #9：IMU 运行期采样稳定性。
# 「本轮没有新样本」不得当成 IMU 失效；单次 I2C 失败有界重试；
# 连续 N 帧 I2C 失败才降级编码器；数据非法仍立即降级且不自动恢复。
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_stm32_imu_sample.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

run_case() {
    pitch="$1"
    "${CC:-cc}" -DMPU6050_ENABLED=1 -DGRAY_CHANNEL_COUNT=8U -DMPU6050_PITCH_STOP_ENABLED="$pitch" \
        -DMPU6050_YAW_AXIS=2U -DMPU6050_FWD_AXIS=0U -DCONTROL_MAX_INTERVAL_MS=15U \
        -DLEFT_WHEEL_DIAMETER_CM=4.8f -DRIGHT_WHEEL_DIAMETER_CM=4.8f \
        -DLEFT_COUNTS_PER_WHEEL_REV=1064.0f -DRIGHT_COUNTS_PER_WHEEL_REV=1064.0f \
        -DPOSE_NAV_ENABLED=0 -std=c11 -Wall -Wextra -Wno-missing-field-initializers \
        -Werror -pedantic -g -fsanitize=address,undefined -fno-omit-frame-pointer \
        -I"$project_dir/test/fakes" -I"$project_dir/include" \
        "$project_dir/test/test_imu_sample_stability.c" "$project_dir/src/mpu6050.c" \
        "$project_dir/src/fast_math.c" \
        "$project_dir/src/tilt_guard.c" "$project_dir/src/line_follow.c" \
        "$project_dir/src/odometry.c" "$project_dir/src/gray_sensor.c" \
        "$project_dir/src/pid.c" "$project_dir/src/steer_control.c" "$project_dir/src/braking_planner.c" \
        "$project_dir/src/route.c" "$project_dir/src/speed_control.c" \
        -lm -o "$test_binary"
    "$test_binary"
}

run_case 1
run_case 0
