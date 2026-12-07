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
    /* 方框内发车（无线 0x00）：立即接受 START，进入直行捕线模式，保持姿态直行且不累计里程。 */
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    request_start(&f, 0);
    assert(f.start_result == LINE_START_ACCEPTED && f.command.enabled);
    assert(f.start_line_seeking && f.state == LINE_GAP_HOLD);
    assert(f.odometry.distance_cm == 0.0f && f.route.origin_cm == 0.0f);
    /* 经过方框边缘全白（0xFF）不作为歧义处理，不触发 bar_hold/路口计数，也不累计距离；
     * 机身右偏时保持姿态直行纠偏（左轮目标小于右轮目标）。 */
    EncoderCounts c = {0};
    GraySensor box_sensor;
    gray_sensor_init(&box_sensor);
    for (unsigned i = 11; i <= 30; ++i) {
        /* 左右轮轻微不对称计数 + IMU 右偏 0.05 rad，确保 IMU/编码器双模式均能测到右偏并纠偏。 */
        c.left = (uint16_t)(c.left + 10 * ENCODER_LEFT_SIGN);
        c.right = (uint16_t)(c.right + 6 * ENCODER_RIGHT_SIGN);
        GrayObservation obs = gray_sensor_update(&box_sensor, raw_for_line(0xFF), false, 0);
        line_follow_update_heading(&f, obs, c, i * CONTROL_PERIOD_MS, .005f, false, true, 0.05f);
        assert(f.start_line_seeking && f.state == LINE_GAP_HOLD && f.command.enabled);
        assert(f.odometry.distance_cm == 0.0f && f.route.junctions_seen == 0);
        assert(f.route.bar_hold_state == ROUTE_BAR_HOLD_NONE);
        assert(f.left_target_cm_s < f.right_target_cm_s);
    }
    assert(f.start_seek_distance_cm > 0.0f);
    /* 离开方框边缘捕到连续窄线（0x18）后，退出直行捕线、进入 LINE_TRACKING 并从此开始计距。 */
    for (unsigned i = 31; i <= 36; ++i) {
        c.left = (uint16_t)(c.left + 8 * ENCODER_LEFT_SIGN);
        c.right = (uint16_t)(c.right + 8 * ENCODER_RIGHT_SIGN);
        GrayObservation obs = gray_sensor_update(&box_sensor, raw_for_line(0x18), false, 0);
        line_follow_update_heading(&f, obs, c, i * CONTROL_PERIOD_MS, .005f, false, true, 0.0f);
    }
    assert(!f.start_line_seeking && f.state == LINE_TRACKING && f.command.enabled);
    assert(f.odometry.distance_cm > 0.0f && f.route.origin_cm == 0.0f);
    assert(f.route.index == 0 && f.route.junctions_seen == 0);
    /* 方框内发车时多区域/全白观测（0x23）同样接受并直行捕线，不拒绝发车。 */
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    request_start(&f, 0x23);
    assert(f.observation.region_count == 2);
    assert(f.valid_count == 0 && f.single_line_count == 0);
    assert(f.start_result == LINE_START_ACCEPTED && f.start_line_seeking);
    assert(f.state == LINE_GAP_HOLD && f.command.enabled && !f.stop_snapshot.valid);
    /* 灰度总线故障时仍禁止发车（LINE_START_REJECTED_LINE），且不排队。 */
    line_follow_init(&f, calibration, route, route_count, NULL, NULL);
    line_follow_set_gray_health(&f, false);
    request_start(&f, 0x18);
    assert(f.start_result == LINE_START_REJECTED_LINE && f.state == LINE_IDLE && !f.command.enabled);
    line_follow_set_gray_health(&f, true);
    GraySensor recovery;
    gray_sensor_init(&recovery);
    for (unsigned i = 11; i <= 20; ++i) {
        GrayObservation obs = gray_sensor_update(&recovery, raw_for_line(0x18), false, 0);
        line_follow_update_heading(&f, obs, (EncoderCounts){0}, i * CONTROL_PERIOD_MS,
                                   .005f, false, false, 0);
        assert(f.state == LINE_IDLE && !f.command.enabled);
        assert(f.start_result == LINE_START_REJECTED_LINE);
    }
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
    assert(f.start_result == LINE_START_ACCEPTED && f.start_line_seeking && f.command.enabled);
    assert(f.odometry.distance_cm == 0.0f);
#endif
    RouteStep invalid[] = {{ 0.0f, 1, STOP, (int)WHEEL_TARGET_MAX_CM_S + 1, 6.0f, 0.0f, true, 0.0f }};
    line_follow_init(&f, calibration, invalid, 1, NULL, NULL);
    assert(!f.route.valid && f.route.failure == ROUTE_FAILURE_INVALID);
    request_start(&f, 0x18);
    assert(f.start_result == LINE_START_REJECTED_ROUTE);
    assert(f.state == LINE_STOPPED && !f.command.enabled);
    puts("PASS: production START / box-launch straight hold / full-white border ignore / capture-origin distance / bus-fault & route gates");
    return 0;
}
