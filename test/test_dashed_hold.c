/* 虚线行特殊处理（用户 2026-11-12 实车）：
 * 转弯进入 x=55 的 5/5 cm 虚线后，24 cm 前伸杆常正好落在两段短划之间的空白，
 * 旧实现按“2000 ms / 30 cm 有界丢线”停车（现场 route_index=14、progress≈30 cm、
 * LINE_STOP_LOST、pose_cross≈-5 cm）。现在虚线行（以及进入它的那一行）放宽到
 * 整行有界航向保持：短划、空白和横偏都不改变出口轴，末端横杠仍须多帧授权。
 *
 * 本测试是合成输入：真实表 + 真实巡线/位姿/丢线逻辑，按 5 cm 短划 / 5 cm 空白
 * 交替喂观测；不声称复现现场车体姿态。
 */
#include "line_follow.h"
#include "gray_test_input.h"
#include "motion_config.h"
#include <assert.h>
#include <string.h>
#include <math.h>
#include <stdio.h>

#if !MPU6050_ENABLED
#error "This regression feeds a synthetic IMU heading; build with -DMPU6050_ENABLED=1"
#endif

static unsigned checks;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s:%d: %s\n",__func__,__LINE__,#x); return 1; } } while(0)

static OdometryCalibration calibration(void)
{
    return (OdometryCalibration){LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
                                 1560, 1560, WHEEL_TRACK_CM, -1, 1, true};
}

static LineFollow follow;
static uint32_t now_ms;
static EncoderCounts counts;
static float imu_heading;

static void feed(GrayObservation obs, bool start, float left_delta_cm, float right_delta_cm)
{
    float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM / 1560.0f * ODOMETRY_DISTANCE_SCALE;
    int left = (int)(left_delta_cm / cm_per_count);
    int right = (int)(right_delta_cm / cm_per_count);
    counts.left = (uint16_t)(counts.left - left);
    counts.right = (uint16_t)(counts.right + right);
    now_ms += 5;
    line_follow_update_heading(&follow, obs, counts, now_ms, 0.005f, start, true, imu_heading);
}

static size_t dashed_row(void)
{
    size_t row = route_count;
    for (size_t i = 0; i < route_count; ++i)
        if (route_scenario_dashed_row(&route[i])) {
            CHECK(row == route_count); /* exactly one dashed row */
            row = i;
        }
    CHECK(row < route_count);
    return row;
}

static void start_at_dashes(size_t row, bool clearing)
{
    line_follow_init(&follow, calibration(), route, route_count, NULL, NULL);
    follow.route.repeat_count = 1;
    counts = (EncoderCounts){30000, 30000};
    imu_heading = 0;
    now_ms = 0;
    GrayObservation center = gray_classify(0x18, true, 0);
    for (unsigned i = 0; i < 3; ++i) feed(center, i == 2, 0, 0);
    float axis = 0;
    for (size_t i = 0; i < row; ++i) axis += route[i].angle_deg * (float)M_PI / 180;
    imu_heading = axis;
    follow.odometry.heading_rad = axis;
    follow.route.index = clearing ? row - 1 : row;
    follow.route.state = clearing ? ROUTE_CLEARING : ROUTE_FOLLOW;
    follow.route.origin_cm = follow.route.final_segment_origin_cm = follow.odometry.distance_cm;
    follow.route.clear_cm = follow.odometry.distance_cm;
    follow.route.phase_ms = follow.route.capture_line_ms = now_ms;
    follow.route.capture_line_cm = follow.odometry.distance_cm;
    follow.route.entry_heading = axis - (clearing ? route[row-1].angle_deg * (float)M_PI / 180 : 0);
    follow.route.line_exit_confirmed = clearing;
    follow.route.line_exit_heading_rad = axis;
    follow.route.junctions_seen = 0;
    /* Force a real lateral pose error; heading hold must not pursue it. */
    follow.odometry.x_cm = 12;
    follow.odometry.y_cm = 7;
}

static int fixed_axis_steering(size_t row)
{
    const uint8_t masks[] = {0, 0x18, 0x01, 0x80, 0x2a, 0x0f, 0xf0};
    for (unsigned clearing = 0; clearing < 2; ++clearing) {
        float reference_left[12], reference_right[12];
        for (size_t m = 0; m < sizeof(masks); ++m) {
            start_at_dashes(row, clearing != 0);
            GrayObservation o = gray_classify(masks[m], true, 0);
            for (unsigned n = 0; n < 12; ++n) {
                feed(o, false, .1f, .1f);
                CHECK(follow.state == LINE_GAP_HOLD);
                CHECK(follow.route.index == (clearing ? row - 1 : row));
                CHECK(follow.route.state == (clearing ? ROUTE_CLEARING : ROUTE_FOLLOW));
                CHECK(fabsf(follow.route.pose_cross_cm) > 1);
                if (m == 0) {
                    reference_left[n] = follow.left_target_cm_s;
                    reference_right[n] = follow.right_target_cm_s;
                } else {
                    CHECK(fabsf(follow.left_target_cm_s-reference_left[n]) < .001f);
                    CHECK(fabsf(follow.right_target_cm_s-reference_right[n]) < .001f);
                }
            }
            /* Once the heading-rate transient settles, equal measured wheels
             * on the requested axis must yield straight wheel targets. */
            CHECK(fabsf(follow.left_target_cm_s-follow.right_target_cm_s) < .01f);
        }
    }
    /* A real yaw error must still receive correcting differential feedback. */
    start_at_dashes(row, false);
    for (unsigned n = 0; n < 60; ++n)
        feed(gray_classify(0, true, 0), false, .1f, .1f);
    imu_heading += .1f;
    for (unsigned n = 0; n < 20; ++n)
        feed(gray_classify(0x80, true, 0), false, .1f, .1f);
    CHECK(follow.left_target_cm_s < follow.right_target_cm_s);
    return 0;
}

static int end_bar_after_blank(size_t row)
{
    const uint8_t bars[] = {0xff, 0xfc, 0x3f};
    for (size_t b = 0; b < sizeof(bars); ++b) {
        start_at_dashes(row, false);
        /* An isolated wide sample must neither count nor authorize a turn. */
        feed(gray_classify(bars[b], true, 0), false, .1f, .1f);
        feed(gray_classify(0, true, 0), false, .1f, .1f);
        CHECK(follow.route.state == ROUTE_FOLLOW && follow.route.junctions_seen == 0);
        for (unsigned n = 0; n < 750; ++n) {
            feed(gray_classify(0, true, 0), false, .1f, .1f);
            CHECK(follow.state != LINE_STOPPED);
            CHECK(follow.route.state == ROUTE_FOLLOW && follow.route.junctions_seen == 0);
        }
        CHECK(!follow.route.have_approach_center);
        CHECK(route_target_ready(&follow.route, follow.odometry.distance_cm, false));
        feed(gray_classify(bars[b], true, 0), false, .1f, .1f);
        CHECK(follow.route.state == ROUTE_CANDIDATE);
        CHECK(follow.route.junctions_seen == 0);
        CHECK(follow.state == LINE_GAP_HOLD);
        for (unsigned n = 0; n < 5 && follow.route.state == ROUTE_CANDIDATE; ++n)
            feed(gray_classify(bars[b], true, 0), false, .1f, .1f);
        CHECK(follow.route.state == ROUTE_EXECUTING || follow.route.state == ROUTE_BRAKING);
        CHECK(follow.route.junctions_seen == 1 && !follow.route.passing_junction);
        unsigned n = 0;
        while (follow.route.turn_approaching && n++ < 200)
            feed(gray_classify(0, true, 0), false, .1f, .1f);
        CHECK(n < 200 && follow.route.state == ROUTE_EXECUTING);
        CHECK(follow.left_target_cm_s > follow.right_target_cm_s + 5);
    }
    /* A confirmed early bar only counts as passage; it cannot skip the gate. */
    start_at_dashes(row, false);
    for (unsigned n = 0; n < 6; ++n)
        feed(gray_classify(0xfc, true, 0), false, .1f, .1f);
    CHECK(follow.route.state == ROUTE_CLEARING && follow.route.passing_junction);
    CHECK(follow.route.junctions_seen == 1);
    CHECK(follow.state == LINE_GAP_HOLD);
    CHECK(fabsf(follow.left_target_cm_s-follow.right_target_cm_s) < .01f);
    return 0;
}

static int ins_entry_turn_accuracy(size_t row)
{
    /* Turning into the dashed row must use the planned IMU axis, ignore dashes
     * and XY drift (gap > 14 cm), and must not exit 0.12 rad (~6.9 deg) early. */
    line_follow_init(&follow, calibration(), route, route_count, NULL, NULL);
    follow.route.repeat_count = 1;
    counts = (EncoderCounts){30000, 30000};
    imu_heading = 0.0f;
    now_ms = 0;
    GrayObservation center = gray_classify(0x18, true, 0);
    for (unsigned i = 0; i < 3; ++i) feed(center, i == 2, 0.0f, 0.0f);

    float prev_axis = 0.0f;
    for (size_t i = 0; i < row - 1; ++i)
        prev_axis += route[i].angle_deg * (float)M_PI / 180.0f;
    float dashed_axis = prev_axis + route[row - 1].angle_deg * (float)M_PI / 180.0f;
    float entry_err = 0.087f; /* +5 deg yaw error carried from Q4 */

    follow.route.index = row - 1;
    follow.route.state = ROUTE_EXECUTING;
    follow.route.turn_approaching = false;
    follow.route.passing_junction = false;
    follow.route.entry_heading = prev_axis + entry_err;
    follow.route.action_start_heading = follow.route.entry_heading;
    follow.route.origin_cm = follow.route.final_segment_origin_cm = follow.odometry.distance_cm;
    follow.route.entry_cm = follow.odometry.distance_cm;
    follow.route.phase_ms = now_ms;
    /* Simulate > 20 cm cumulative XY drift so gap > ROUTE_WAYPOINT_EXIT_CM. */
    follow.odometry.x_cm = 500.0f;
    follow.odometry.y_cm = 500.0f;
    follow.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    imu_heading = follow.route.entry_heading;
    follow.odometry.heading_rad = imu_heading;

    CHECK(route_entering_dashed_row(&follow.route));
    float target_h = route_turn_exit_heading_rad(&follow.route);
    float diff_to_planned = atan2f(sinf(target_h - dashed_axis), cosf(target_h - dashed_axis));
    CHECK(fabsf(diff_to_planned) < 0.005f);

    /* Sweep left turn toward dashed_axis while feeding a centered gray dash
     * (0x18) to verify neither dashes nor 0.12 rad tolerance end the turn early. */
    bool exited = false;
    for (unsigned step = 0; step < 120; ++step) {
        imu_heading -= 0.015f; /* ~0.86 deg per 5 ms step */
        feed(center, false, 0.0f, 0.15f);
        CHECK(!follow.route.turn_exit_search);
        CHECK(follow.state != LINE_STOPPED);
        float rem = atan2f(sinf(imu_heading - dashed_axis), cosf(imu_heading - dashed_axis));
        if (follow.route.state == ROUTE_CLEARING) {
            CHECK(fabsf(rem) <= DASHED_ENTRY_EXIT_ANGLE_RAD + 0.02f);
            exited = true;
            break;
        }
        /* Must still be turning when > 0.04 rad from true dashed axis. */
        if (rem > 0.04f) CHECK(follow.route.state == ROUTE_EXECUTING);
    }
    CHECK(exited);
    CHECK(follow.route.line_exit_confirmed);

    /* Entry clearing into dashed row must hold turn_speed (not 20 cm/s) and
     * steer on the exact planned IMU axis. */
    imu_heading = dashed_axis;
    for (unsigned i = 0; i < 15; ++i) {
        feed(gray_classify(0x00, true, 0), false, 0.1f, 0.1f);
        CHECK(follow.state == LINE_GAP_HOLD);
    }
    float expected_clear = fminf(route[row - 1].turn_speed, WHEEL_TARGET_MAX_CM_S);
    if (expected_clear > JUNCTION_EXIT_SPEED_CM_S + 5.0f)
        CHECK(follow.base > JUNCTION_EXIT_SPEED_CM_S + 2.0f);
    return 0;
}

static int dashed_fast_cruise(size_t row)
{
    start_at_dashes(row, false);
    follow.startup_elapsed_s = STARTUP_RAMP_TIME_S;
    follow.braking_active = false;
    float entry_v = fminf(route[row].turn_speed, WHEEL_TARGET_MAX_CM_S);
    follow.base = follow.left_target_cm_s = follow.right_target_cm_s = entry_v;
    CHECK(fabsf(route_cruise_speed(&follow.route) - (float)route[row].cruise_speed) < 0.01f);
    float peak_base = 0.0f;
    for (unsigned i = 0; i < 80; ++i) {
        /* Alternate dashes and blanks; also inject an early R26 bar mid-way. */
        uint8_t mask = (i >= 30 && i < 36) ? 0xfcU : ((i / 10) % 2 == 0 ? 0x18U : 0x00U);
        feed(gray_classify(mask, true, 0), false, 0.35f, 0.35f);
        CHECK(follow.state == LINE_GAP_HOLD);
        if (follow.base > peak_base) peak_base = follow.base;
    }
    /* Dashed row must accelerate above the old 60 cm/s short-segment cap. */
    CHECK(peak_base > ROUTE_SHORT_SPEED_CM_S + 5.0f);
    return 0;
}

int main(void)
{
    size_t row = dashed_row();
    CHECK(fixed_axis_steering(row) == 0);
    CHECK(end_bar_after_blank(row) == 0);
    CHECK(ins_entry_turn_accuracy(row) == 0);
    CHECK(dashed_fast_cruise(row) == 0);

    /* 表契约：虚线行 + 进入它的那一行都要开虚线保持，普通行不开。 */
    RoutePlanner planner;
    route_init(&planner, route, route_count, NULL, NULL);
    planner.index = row;
    CHECK(route_dashed_hold(&planner));
    planner.index = row - 1;
    CHECK(route_dashed_hold(&planner));
    planner.index = row >= 2 ? row - 2 : 0;
    CHECK(!route_dashed_hold(&planner));

    /* 巡线层：真实表、真实位姿/丢线逻辑，切到虚线行起点。 */
    line_follow_init(&follow, calibration(), route, route_count, NULL, NULL);
    follow.route.repeat_count = 1;
    counts = (EncoderCounts){30000, 30000};
    imu_heading = 0.0f;
    now_ms = 0;
    GrayObservation center = gray_classify(0x18, true, 0);
    for (unsigned i = 0; i < 3; ++i) feed(center, i == 2, 0.0f, 0.0f);
    CHECK(follow.state == LINE_TRACKING);

    follow.route.index = row;
    follow.route.state = ROUTE_FOLLOW;
    follow.route.origin_cm = follow.route.final_segment_origin_cm = follow.odometry.distance_cm;
    follow.route.junctions_seen = 0;

    /* 5 cm 短划 / 5 cm 空白交替，共 50 cm：迟不停车；虚线行保持位姿直行
     * （不再由短划驱动位置 PID），所以状态应是 LINE_GAP_HOLD。 */
    bool saw_gap_hold = false;
    for (unsigned dash = 0; dash < 10; ++dash) {
        GrayObservation o = gray_classify(dash % 2 == 0 ? 0x18 : 0x00, true, 0);
        for (unsigned i = 0; i < 25; ++i) {           /* 25 x 0.2 cm = 5 cm */
            feed(o, false, 0.1f, 0.1f);
            CHECK(follow.state != LINE_STOPPED);
            if (follow.state == LINE_GAP_HOLD) saw_gap_hold = true;
        }
    }
    CHECK(saw_gap_hold);

    /* 路口判据：虚线的短划不计数；末端整排实线（>= DASHED_NODE_MIN_WHITE 路，
     * 允许车身有夹角时漏检几路）才计数。 */
    {
        RoutePlanner p; memset(&p, 0, sizeof(p));
        route_init(&p, route, route_count, NULL, NULL);
        route_start(&p, 0, 0);
        route_set_speed(&p, 16, 16);
        p.index = row;
        p.state = ROUTE_FOLLOW;
        p.origin_cm = p.final_segment_origin_cm = 0;
        p.junctions_seen = 0;
        float d = 50.0f;
        GraySensor g; gray_sensor_init(&g);
        for (unsigned i = 0; i < 8; ++i) {    /* 短划（细线）不计数 */
            d += 0.1f;
            GrayObservation o = gray_sensor_update(&g, raw_for_line(0x18), true, 0);
            route_update_pose(&p, o, d, 0, 1000 + i * 5, 10000, 10000);
        }
        CHECK(p.junctions_seen == 0 && p.state == ROUTE_FOLLOW);
        for (unsigned i = 0; i < 8; ++i) {    /* 6 路实线横杠：计数一次 */
            d += 0.1f;
            GrayObservation o = gray_sensor_update(&g, raw_for_line(0xfc), true, 0);
            route_update_pose(&p, o, d, 0, 1050 + i * 5, 10000, 10000);
            CHECK(p.failure == ROUTE_FAILURE_NONE);
        }
        CHECK(p.junctions_seen >= 1);
    }

    /* 用户要求：进入虚线后“整行”按位姿直行——行内连续 30 cm 空白也不停车。 */
    GrayObservation blank = gray_classify(0x00, true, 0);
    for (unsigned i = 0; i < 150; ++i) {           /* 150 x 0.2 cm = 30 cm */
        feed(blank, false, 0.1f, 0.1f);
        CHECK(follow.state != LINE_STOPPED);
    }

    /* 现场复现：整行 75 cm 大部分是空白，行中电阻处是 4 区宽图形（0x2A/0xD5），
     * 旧 3200 ms 时间上限会在本行末端前几 cm 到期 → 一直直行不转弯。现在按
     * “整行长度 + 余量”的距离/时间上限兜底，必须走到行末。 */
    {
        line_follow_init(&follow, calibration(), route, route_count, NULL, NULL);
        follow.route.repeat_count = 1;
        counts = (EncoderCounts){30000, 30000};
        imu_heading = 0.0f;
        now_ms = 0;
        GrayObservation center = gray_classify(0x18, true, 0);
        for (unsigned i = 0; i < 3; ++i) feed(center, i == 2, 0.0f, 0.0f);
        follow.route.index = row;
        follow.route.state = ROUTE_FOLLOW;
        follow.route.origin_cm = follow.route.final_segment_origin_cm = follow.odometry.distance_cm;
        follow.route.junctions_seen = 0;
        float start_cm = follow.odometry.distance_cm;
        unsigned stopped = 0;
        for (unsigned i = 0; i < 760; ++i) {       /* 760 x 0.1 cm = 76 cm */
            GrayObservation o = gray_classify(0x2a, true, 0);   /* 4 区宽图形 */
            if (i < 240 || i > 320) o = gray_classify(0x00, true, 0); /* 其余空白 */
            feed(o, false, 0.1f, 0.1f);
            if (follow.state == LINE_STOPPED) { ++stopped; break; }
        }
        CHECK(stopped == 0);
        printf("row advance=%.2f cm state=%d\n",
               (double)(follow.odometry.distance_cm - start_cm), follow.state);
        CHECK(follow.odometry.distance_cm - start_cm > 70.0f);
    }

    /* 超过“整行长度 + 余量”的持续空白仍然要停车（特殊处理不是取消丢线保护）。 */
    unsigned n = 0;
    while (follow.state != LINE_STOPPED && n++ < 4000) feed(blank, false, 0.1f, 0.1f);
    CHECK(follow.state == LINE_STOPPED);
    CHECK(follow.stop_reason == LINE_STOP_LOST);

    printf("PASS dashed hold row=%zu checks=%u (gaps bridged, bounded stop kept)\n",
           row, checks);
    return 0;
}
