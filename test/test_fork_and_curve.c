#include "gray_sensor.h"
#include "line_follow.h"
#include "motion_config.h"
#include "route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(cond) do { ++checks; if (!(cond)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond); \
    return 1; } } while (0)
#define NEAR(a, b, tol) CHECK(fabsf((a) - (b)) <= (tol))

static OdometryCalibration make_cal(void)
{
    return (OdometryCalibration){
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
}

static float cm_per_count(void)
{
    return (float)M_PI * LEFT_WHEEL_DIAMETER_CM / LEFT_COUNTS_PER_WHEEL_REV *
           ODOMETRY_DISTANCE_SCALE;
}

static int test_gray_fork_selection(void)
{
    float pos = 0.0f;
    /* Symmetric Y-fork 0x66 (bits 1,2 and 5,6): left=-4.0, right=+4.0 */
    CHECK(gray_select_fork_position(0x66U, -1, &pos));
    NEAR(pos, -4.0f, 1e-4f);
    CHECK(gray_select_fork_position(0x66U, 1, &pos));
    NEAR(pos, 4.0f, 1e-4f);

    /* Asymmetric 2-region fork 0xD8 (bits 3,4 and 6,7): left=0.0, right=+6.0 */
    CHECK(gray_select_fork_position(0xD8U, -1, &pos));
    NEAR(pos, 0.0f, 1e-4f);
    CHECK(gray_select_fork_position(0xD8U, 1, &pos));
    NEAR(pos, 6.0f, 1e-4f);

    /* Widened merge apex 0x3C (bits 2,3,4,5): left=-2.0, right=+2.0 */
    CHECK(gray_select_fork_position(0x3CU, -1, &pos));
    NEAR(pos, -2.0f, 1e-4f);
    CHECK(gray_select_fork_position(0x3CU, 1, &pos));
    NEAR(pos, 2.0f, 1e-4f);

    /* Full bar 0xFF: left=-6.0, right=+6.0 */
    CHECK(gray_select_fork_position(0xFFU, -1, &pos));
    NEAR(pos, -6.0f, 1e-4f);
    CHECK(gray_select_fork_position(0xFFU, 1, &pos));
    NEAR(pos, 6.0f, 1e-4f);

    /* Normal narrow line 0x18: centroid 0.0 */
    CHECK(gray_select_fork_position(0x18U, -1, &pos));
    NEAR(pos, 0.0f, 1e-4f);
    CHECK(gray_select_fork_position(0x18U, 1, &pos));
    NEAR(pos, 0.0f, 1e-4f);

    /* Blank / invalid side */
    CHECK(!gray_select_fork_position(0x00U, -1, &pos));
    CHECK(!gray_select_fork_position(0x18U, 0, &pos));
    return 0;
}

static int test_route_validation(void)
{
    RoutePlanner p;
    /* FORK with corner_arc_enabled=true must be rejected */
    RouteStep bad_fork[] = {
        { 60.0f, 0U, FORK_LEFT, 120, 80.0f, 0.0f, true, 0.0f },
        ROUTE_STOP(40.0f, 100, 50.0f),
    };
    route_init(&p, bad_fork, 2U, NULL, NULL);
    CHECK(!p.valid && p.failure == ROUTE_FAILURE_INVALID);

    /* Valid mixed table: curve-inclusive FORK_LEFT -> FORK_RIGHT -> ARC_LEFT -> STOP */
    RouteStep good[] = {
        ROUTE_FORK_LEFT(60.0f, 120, 90.0f),
        ROUTE_FORK_RIGHT(60.0f, 120, 90.0f),
        ROUTE_ARC_LEFT(80.0f, 120, 60.0f),
        ROUTE_STOP(40.0f, 100, 50.0f),
    };
    route_init(&p, good, 4U, NULL, NULL);
    CHECK(p.valid && p.failure == ROUTE_FAILURE_NONE);
    return 0;
}

static int test_fork_left_and_right_fast_pass(void)
{
    const RouteStep steps[] = {
        ROUTE_FORK_LEFT(40.0f, 120, 90.0f),
        ROUTE_FORK_RIGHT(40.0f, 120, 90.0f),
        ROUTE_STOP(30.0f, 100, 50.0f),
    };
    LineFollow f;
    line_follow_init(&f, make_cal(), steps, 3U, NULL, NULL);
    CHECK(f.route.valid);
    f.route.repeat_count = 1U;

    const float dt = 0.002f;
    const float cpc = cm_per_count();
    uint32_t now = 0U;
    float left_cm = 0.0f, right_cm = 0.0f, heading = 0.0f;
    EncoderCounts counts = {30000U, 30000U};

    /* Start on centered narrow line */
    for (unsigned i = 0; i < 4U; ++i) {
        now += 2U;
        line_follow_update_heading(&f, gray_classify(0x18U, true, 0.0f), counts, now, dt,
                                   i == 3U, true, heading);
    }
    CHECK(f.start_result == LINE_START_ACCEPTED);
    CHECK(f.route.state == ROUTE_FOLLOW);

    /* Helper to advance wheels at v cm/s */
    #define STEP_FORK(mask, v_cm_s, dh_rad) do { \
        left_cm += (v_cm_s) * dt; \
        right_cm += (v_cm_s) * dt; \
        heading += (dh_rad); \
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int32_t)lroundf(left_cm / cpc)); \
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int32_t)lroundf(right_cm / cpc)); \
        now += 2U; \
        line_follow_update_heading(&f, gray_classify((mask), true, 0.0f), counts, now, dt, \
                                   false, true, heading); \
        CHECK(f.state != LINE_STOPPED); \
        CHECK(f.route.state != ROUTE_BRAKING); \
    } while (0)

    /* Segment 0: cruise past distance gate (40 - 16.35 = 23.65 cm), including gentle +20 deg bend */
    for (unsigned i = 0; i < 160U; ++i) {
        STEP_FORK(0x18U, 80.0f, 0.002f); /* +0.32 rad curve during segment */
    }
    CHECK(f.route.index == 0U);
    CHECK(route_fork_bias_dir(&f.route, f.odometry.distance_cm) == -1);

    /* Approach Y-fork apex (0x3C) then separated symmetric Y-fork (0x66): must steer LEFT */
    for (unsigned i = 0; i < 6U; ++i) {
        STEP_FORK(0x3CU, 95.0f, -0.0002f); /* slightly above turn_speed=90 -> must NOT ROUTE_BRAKING */
        CHECK(f.state == LINE_TRACKING);
        CHECK(f.left_target_cm_s < f.right_target_cm_s);
    }
    CHECK(f.route.state == ROUTE_EXECUTING);
    for (unsigned i = 0; i < 15U; ++i) {
        STEP_FORK(0x66U, 85.0f, -0.001f); /* diagonal turn on left branch */
        CHECK(f.state == LINE_TRACKING);
        CHECK(f.left_target_cm_s < f.right_target_cm_s);
    }
    /* Clear onto single narrow line after FORK_PASS_MIN_CM */
    for (unsigned i = 0; i < 60U && f.route.index == 0U; ++i) {
        STEP_FORK(0x18U, 85.0f, 0.0f);
    }
    CHECK(f.route.index == 1U);
    CHECK(f.route.state == ROUTE_FOLLOW);
    CHECK(!f.post_turn_aligning);

    /* Segment 1: FORK_RIGHT -> cruise past gate, hit symmetric Y-fork 0x66, steer RIGHT */
    for (unsigned i = 0; i < 160U; ++i) {
        STEP_FORK(0x18U, 80.0f, 0.0f);
    }
    CHECK(route_fork_bias_dir(&f.route, f.odometry.distance_cm) == 1);
    for (unsigned i = 0; i < 10U; ++i) {
        STEP_FORK(0x66U, 85.0f, 0.001f);
        CHECK(f.state == LINE_TRACKING);
        CHECK(f.left_target_cm_s > f.right_target_cm_s);
    }
    CHECK(f.route.state == ROUTE_EXECUTING);
    for (unsigned i = 0; i < 80U && f.route.index == 1U; ++i) {
        STEP_FORK(0x18U, 85.0f, 0.0f);
    }
    CHECK(f.route.index == 2U);
    CHECK(f.route.state == ROUTE_FOLLOW);

    #undef STEP_FORK
    return 0;
}

static int test_diagonal_curve_then_90_arc_and_zebra_reject(void)
{
    const RouteStep steps[] = {
        ROUTE_ARC_LEFT(80.0f, 120, 60.0f),
        ROUTE_STOP(40.0f, 100, 50.0f),
    };
    LineFollow f;
    line_follow_init(&f, make_cal(), steps, 2U, NULL, NULL);
    CHECK(f.route.valid);
    f.route.repeat_count = 1U;

    const float dt = 0.002f;
    const float cpc = cm_per_count();
    uint32_t now = 0U;
    float left_cm = 0.0f, right_cm = 0.0f, heading = 0.0f;
    EncoderCounts counts = {30000U, 30000U};

    for (unsigned i = 0; i < 4U; ++i) {
        now += 2U;
        line_follow_update_heading(&f, gray_classify(0x18U, true, 0.0f), counts, now, dt,
                                   i == 3U, true, heading);
    }
    CHECK(f.start_result == LINE_START_ACCEPTED);

    /* Drive 40 cm curving +35 deg (0.61 rad): must stay LINE_TRACKING, never yanked back to 0 */
    for (unsigned i = 0; i < 250U; ++i) {
        left_cm += 80.0f * dt;
        right_cm += 80.0f * dt;
        if (i < 150U) heading += 0.61f / 150.0f;
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int32_t)lroundf(left_cm / cpc));
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int32_t)lroundf(right_cm / cpc));
        now += 2U;
        uint8_t m = (i >= 180U && i < 185U) ? 0x66U : 0x18U; /* brief zebra 0x66 on non-fork row */
        line_follow_update_heading(&f, gray_classify(m, true, 0.0f), counts, now, dt,
                                   false, true, heading);
        CHECK(f.state != LINE_STOPPED);
        if (m == 0x18U && i > 190U) CHECK(f.state == LINE_TRACKING);
    }
    /* Non-fork row must NOT count symmetric zebra 0x66 as a junction */
    CHECK(f.route.junctions_seen == 0U);
    /* Car moved diagonally (>15 cm off initial x-axis) and stayed tracking */
    CHECK(fabsf(f.odometry.y_cm) > 12.0f);

    /* Finish approaching 80 cm gate, then trigger 90 deg LEFT rolling corner arc */
    for (unsigned i = 0; i < 250U && !route_target_ready(&f.route, f.odometry.distance_cm, true); ++i) {
        left_cm += 55.0f * dt;
        right_cm += 55.0f * dt;
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int32_t)lroundf(left_cm / cpc));
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int32_t)lroundf(right_cm / cpc));
        now += 2U;
        line_follow_update_heading(&f, gray_classify(0x18U, true, 0.0f), counts, now, dt,
                                   false, true, heading);
    }
    CHECK(route_target_ready(&f.route, f.odometry.distance_cm, true));
    float arrival_heading = heading;
    for (unsigned i = 0; i < 8U && f.route.state != ROUTE_EXECUTING; ++i) {
        left_cm += 55.0f * dt;
        right_cm += 55.0f * dt;
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * (int32_t)lroundf(left_cm / cpc));
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * (int32_t)lroundf(right_cm / cpc));
        now += 2U;
        line_follow_update_heading(&f, gray_classify(0x1FU, true, 0.0f), counts, now, dt,
                                   false, true, heading);
    }
    CHECK(f.route.state == ROUTE_EXECUTING);
    /* Local INS arc must anchor from diagonal arrival heading (+0.61 rad), not 0! */
    NEAR(f.route.arc_base_heading_rad, arrival_heading, 0.02f);
    return 0;
}

int main(void)
{
    if (test_gray_fork_selection() != 0) return 1;
    if (test_route_validation() != 0) return 1;
    if (test_fork_left_and_right_fast_pass() != 0) return 1;
    if (test_diagonal_curve_then_90_arc_and_zebra_reject() != 0) return 1;
    printf("PASS fork_and_curve (checks=%u invert=%d)\n", checks, GRAY_INVERT_ENABLED);
    return 0;
}
