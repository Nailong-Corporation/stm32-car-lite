#include "gray_test_input.h"
#include "line_follow.h"
#include <assert.h>
#include <stdio.h>

/* 使用实际生产几何、路径表与颜色转换，验证静止在线时 START 可接受。 */
static void request_start(LineFollow *f, uint8_t line_mask)
{
    GraySensor sensor;
    gray_sensor_init(&sensor);
    for (unsigned i = 1; i <= 10; ++i) {
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(line_mask), false, 0);
        line_follow_update_heading(f, obs, (EncoderCounts){0}, i * CONTROL_PERIOD_MS,
                                   .005f, i == 10, true, 0.0f);
    }
}

int main(void)
{
    OdometryCalibration calibration = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, ODOMETRY_CALIBRATION_CONFIRMED
    };
    LineFollow f;
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    assert(f.route.valid && f.route.failure == ROUTE_FAILURE_NONE);
    request_start(&f, 0x18);
    assert(f.start_result == LINE_START_ACCEPTED);
    assert(f.state == LINE_TRACKING && f.command.enabled);
    /* 生产符号决定“前进=正轮速”：按 ENCODER_LEFT_SIGN/ENCODER_RIGHT_SIGN 喂前进计数，
     * 断言轮速与命令均为正，反向保护保持开启（错误方向必须仍被拦下）。 */
    line_follow_update_heading(&f, gray_classify(0x10, true, 0),
                               (EncoderCounts){(uint16_t)ENCODER_LEFT_SIGN, 0}, 11 * CONTROL_PERIOD_MS,
                               .005f, false, true, 0.0f);
    assert(f.odometry.left_speed_cm_s > 0.0f);
    assert(f.state == LINE_TRACKING && f.command.enabled);
    line_follow_update_heading(&f, gray_classify(0x10, true, 0),
                               (EncoderCounts){(uint16_t)ENCODER_LEFT_SIGN, (uint16_t)(16 * ENCODER_RIGHT_SIGN)},
                               12 * CONTROL_PERIOD_MS, .005f, false, true, 0.0f);
    assert(f.odometry.left_speed_cm_s > 0.0f);
    assert(f.odometry.right_speed_cm_s > 0.0f);
    assert(f.speed.fault == SPEED_FAULT_NONE);
    assert(f.state == LINE_TRACKING && f.command.enabled);
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    request_start(&f, 0);
    assert(f.start_result == LINE_START_REJECTED_LINE && !f.command.enabled);
    /* 2026-10-30 按住START现场：请求帧0x23为S0/S1与S5两个区域，
     * 后来0x01稳定也不能消费旧请求；须明确新请求，不放宽歧义门禁。 */
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    request_start(&f, 0x23);
    assert(f.observation.region_count == 2);
    /* 2026-11-08 full-lap contract: the restored legacy line follower counts
     * only a single narrow line in valid_count as well, so a 0x23 parallel pair
     * leaves both counters at zero.  START is still rejected (REJECTED_LINE),
     * which is the field-visible requirement. */
    assert(f.valid_count == 0);
    assert(f.single_line_count == 0);
    assert(f.start_result == LINE_START_REJECTED_LINE);
    assert(f.state == LINE_IDLE && !f.command.enabled && !f.stop_snapshot.valid);
    GraySensor recovery;
    gray_sensor_init(&recovery);
    for (unsigned i = 11; i <= 20; ++i) {
        GrayObservation obs = gray_sensor_update(&recovery, raw_for_line(0x01), false, 0);
        line_follow_update_heading(&f, obs, (EncoderCounts){0}, i * CONTROL_PERIOD_MS,
                                   .005f, false, false, 0);
        assert(f.state == LINE_IDLE && !f.command.enabled);
        assert(f.start_result == LINE_START_REJECTED_LINE);
    }
    assert(f.valid_count == LINE_CONFIRM_SAMPLES && f.observation.position == -7);
    /* 先对准中心线，稳定后另一次明确请求才接受；整段不使用真实硬件。 */
    for (unsigned i = 21; i <= 30; ++i) {
        GrayObservation obs = gray_sensor_update(&recovery, raw_for_line(0x18), false, 0);
        line_follow_update_heading(&f, obs, (EncoderCounts){0}, i * CONTROL_PERIOD_MS,
                                   .005f, i == 30, false, 0);
        if (i < 30) assert(f.state == LINE_IDLE && !f.command.enabled);
    }
    assert(f.start_result == LINE_START_ACCEPTED && f.state == LINE_TRACKING);
    assert(f.command.enabled && f.route.index == 0 && f.route.junctions_seen == 0);
#if MPU6050_ENABLED
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    for (unsigned i = 1; i <= LINE_CONFIRM_SAMPLES; ++i)
        line_follow_update_heading(&f, gray_classify(0x18, true, 0), (EncoderCounts){0},
                                   i * CONTROL_PERIOD_MS, .005f,
                                   i == LINE_CONFIRM_SAMPLES, false, 0.0f);
    assert(f.start_result == LINE_START_ACCEPTED && f.command.enabled);
    assert(f.heading_source == HEADING_ENCODER && f.heading_fallback_reason == HEADING_FALLBACK_STARTUP);
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    for (unsigned i = 1; i <= LINE_CONFIRM_SAMPLES; ++i)
        line_follow_update_heading(&f, gray_classify(0, true, 0), (EncoderCounts){0},
                                   i * CONTROL_PERIOD_MS, .005f,
                                   i == LINE_CONFIRM_SAMPLES, false, 0.0f);
    assert(f.start_result == LINE_START_REJECTED_LINE && !f.command.enabled);
#endif
    RouteStep invalid[] = {{ 0.0f, 1, STOP, (int)WHEEL_TARGET_MAX_CM_S + 1, 6.0f, 0.0f, true, 0.0f }};
    line_follow_init(&f, calibration, invalid, 1, NULL, NULL);
    assert(!f.route.valid && f.route.failure == ROUTE_FAILURE_INVALID);
    request_start(&f, 0x18);
    assert(f.start_result == LINE_START_REJECTED_ROUTE);
    assert(f.state == LINE_STOPPED && !f.command.enabled);
    puts("PASS: production START / IMU fallback; ambiguous 0x23 rejection, no queued start, explicit centered retry; no-line/route gates");
    return 0;
}
