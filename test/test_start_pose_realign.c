#include "gray_sensor.h"
#include "line_follow.h"
#include "route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/* 发车时将 IMU 相对航向归零，待机转动车体不应触发转弯。 */

static const RouteStep table[] = {
    { 100.0f, 1, CUSTOM_TURN, 50, 50.0f, -90.0f, false, 0.0f }, /* 与生产第 0 行同形 */
    { 50.0f, 1, STOP, 50, 50.0f, 0.0f, false, 0.0f },
};
static const size_t table_count = sizeof(table) / sizeof(table[0]);

/* 零段长只按节点计数，禁止位姿触发。 */
static const RouteStep zero_len_table[] = {
    { 0.0f, 1, CUSTOM_TURN, 50, 50.0f, -90.0f, false, 0.0f },
    { 50.0f, 1, STOP, 50, 50.0f, 0.0f, false, 0.0f },
};

/* 模拟待机期间转动车体。 */
static const float boot_yaws[] = { 0.0f, 3.0f, (float)M_PI, -2.0f };

static GrayObservation center_line(void)
{
    return gray_classify(0x18, true, 0);
}

static void run_case(float boot_yaw)
{
    OdometryCalibration calibration = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
    };
    LineFollow f;
    line_follow_init(&f, calibration, table, table_count, NULL, NULL);
    assert(f.route.valid && f.route.failure == ROUTE_FAILURE_NONE);

    /* 静止在线，IMU 一直报同一个非零相对航向；第 10 周期请求 START。 */
    for (unsigned i = 1; i <= 10; ++i) {
        line_follow_update_heading(&f, center_line(), (EncoderCounts){0},
                                   i * CONTROL_PERIOD_MS, .005f, i == 10,
                                   true, boot_yaw);
    }
    assert(f.start_result == LINE_START_ACCEPTED);
    assert(f.state == LINE_TRACKING);
    /* START 已把航向零点对齐到当前 IMU 读数，位姿从 0 开始。 */
    assert(fabsf(f.odometry.heading_rad) < 1e-3f);
    assert(fabsf(f.odometry.x_cm) < 1e-3f && fabsf(f.odometry.y_cm) < 1e-3f);
    assert(f.route.state == ROUTE_FOLLOW); /* 发车后保持直行。 */

    /* 起步后前进约 5 cm：waypoint 必须仍在前方，不能被当成“已过”。 */
    const float per_count = 3.14159265359f * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;
    const int counts_per_cycle = (int)lroundf(0.25f / per_count);
    int32_t left_raw = 0, right_raw = 0;
    for (unsigned i = 11; i <= 31; ++i) {
        left_raw += ENCODER_LEFT_SIGN * counts_per_cycle;
        right_raw += ENCODER_RIGHT_SIGN * counts_per_cycle;
        line_follow_update_heading(&f, center_line(),
                                   (EncoderCounts){(uint16_t)left_raw, (uint16_t)right_raw},
                                   i * CONTROL_PERIOD_MS, .005f, false,
                                   true, boot_yaw);
        assert(f.state == LINE_TRACKING);
        assert(f.route.state == ROUTE_FOLLOW);
        assert(f.odometry.distance_cm - f.route.origin_cm < table[0].segment_length_cm - 20.0f);
    }
    /* 该段应一直直行：左右目标接近，没有枢轴差速。 */
    assert(fabsf(f.left_target_cm_s - f.right_target_cm_s) < 5.0f);
    printf("PASS: boot_yaw=%+.2f rad -> START realigned, %.1f cm straight\n",
           boot_yaw, f.odometry.distance_cm - f.route.origin_cm);
}

/* 段长 0 的行：启动后不得由位姿交棒，必须等灰度节点。 */
static void run_zero_length_case(void)
{
    OdometryCalibration calibration = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
    };
    LineFollow f;
    line_follow_init(&f, calibration, zero_len_table, 2, NULL, NULL);
    assert(f.route.valid);
    for (unsigned i = 1; i <= 10; ++i)
        line_follow_update_heading(&f, center_line(), (EncoderCounts){0},
                                   i * CONTROL_PERIOD_MS, .005f, i == 10, true, 0.0f);
    assert(f.start_result == LINE_START_ACCEPTED && f.state == LINE_TRACKING);
    assert(f.route.state == ROUTE_FOLLOW); /* 起点不得触发转弯。 */
    const float per_count = 3.14159265359f * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;
    const int counts_per_cycle = (int)lroundf(0.25f / per_count);
    int32_t left_raw = 0, right_raw = 0;
    for (unsigned i = 11; i <= 31; ++i) {
        left_raw += ENCODER_LEFT_SIGN * counts_per_cycle;
        right_raw += ENCODER_RIGHT_SIGN * counts_per_cycle;
        line_follow_update_heading(&f, center_line(),
                                   (EncoderCounts){(uint16_t)left_raw, (uint16_t)right_raw},
                                   i * CONTROL_PERIOD_MS, .005f, false, true, 0.0f);
        assert(f.state == LINE_TRACKING && f.route.state == ROUTE_FOLLOW);
    }
    printf("PASS: 段长 0 的行启动后仍直行 5.4 cm（等灰度节点，d=%.2f cm）\n",
           f.odometry.distance_cm);
}

int main(void)
{
    for (unsigned i = 0; i < sizeof(boot_yaws) / sizeof(boot_yaws[0]); ++i)
        run_case(boot_yaws[i]);
    run_zero_length_case();
    printf("PASS: START 立即左转回归（%u 组上电航向 + 0 段长行）\n",
           (unsigned)(sizeof(boot_yaws) / sizeof(boot_yaws[0])));
    return 0;
}
