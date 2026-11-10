/* Authorized pivot checkpoints only; no earlier lap or exact field replay. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !POSE_NAV_ENABLED || !MPU6050_ENABLED
#error "Requires pose navigation and synthetic valid IMU heading"
#endif

static unsigned checks;
static const char *stage = "setup";
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL stage=%s %s:%d: %s\n", stage, __func__, __LINE__, #x); \
    exit(1); } } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b)) < (t))
static const float pi = 3.14159265359f;

static GrayObservation center(void)
{
    GraySensor s;
    gray_sensor_init(&s);
    GrayObservation o = {0};
    for (unsigned i=0; i<SENSOR_FILTER_SAMPLES; ++i)
        o = gray_sensor_update(&s, raw_for_line(0x18), true, 0);
    CHECK(o.line_mask == 0x18 && route_is_narrow_line(o));
    return o;
}

typedef struct {
    RoutePlanner p;
    RouteStep rows[3];
    GrayObservation o;
    float d, h;
    uint32_t now;
} Fixture;

static void route_tick(Fixture *f, float ds, float gap)
{
    f->d += ds;
    f->now += 5;
    route_update_pose(&f->p, f->o, f->d, f->h, f->now,
        f->p.waypoint_x_cm[0]+gap, f->p.waypoint_y_cm[0]);
}

static void exit_checkpoint(Fixture *f, float angle)
{
    memset(f, 0, sizeof(*f));
    f->rows[0] = (RouteStep){1,28,CUSTOM_TURN,80,angle,false,100,0,9};
    f->rows[1] = (RouteStep){2,28,CUSTOM_TURN,80,-90,false,130,0,9};
    f->rows[2] = (RouteStep){1,28,STOP,80,0,false,100,0,0};
    route_init(&f->p, f->rows, 3, NULL, NULL);
    route_start(&f->p, 0, 53000);
    route_set_speed(&f->p, 16, 16);
    CHECK(f->p.valid);
    f->o = center();
    f->d = 507;
    f->h = angle*pi/180;
    f->now = 54000;
    /* Authorized EXECUTING checkpoint, immediately before its first exit API.
     * No CLEARING fields or next-segment anchor are assigned by the fixture. */
    f->p.state = ROUTE_EXECUTING;
    f->p.entry_cm = 496;
    f->p.entry_heading = f->p.action_start_heading = 0;
    f->p.phase_ms = 53500;
    f->p.junctions_seen = 1;
    CHECK(!f->p.next_segment_origin_valid);
    route_tick(f, 0, 1);
    CHECK(f->p.state == ROUTE_CLEARING && f->p.index == 0);
    CHECK(f->p.next_segment_origin_valid && f->p.line_exit_confirmed);
    NEAR(f->p.clear_cm, 507, .001f);
    NEAR(f->p.next_segment_origin_cm, 507, .001f);
    CHECK(f->p.next_segment_ms == f->now && f->p.phase_ms == f->now);
}

static void locked(const Fixture *f, uint32_t first_ms)
{
    CHECK(f->p.state == ROUTE_CLEARING && f->p.index == 0);
    CHECK(f->p.phase_ms == first_ms && f->p.next_segment_ms == first_ms);
    NEAR(f->p.clear_cm, 507, .001f);
    NEAR(f->p.next_segment_origin_cm, 507, .001f);
    CHECK(f->p.next_segment_origin_valid);
}

static void test_lock(float angle)
{
    Fixture f;
    exit_checkpoint(&f, angle);
    const uint32_t first_ms = f.now;
    /* Remain inside the exit window with the exit angle still satisfied. */
    for (unsigned i=0; i<7; ++i) {
        route_tick(&f, .25f, 1);
        locked(&f, first_ms);
    }
    route_tick(&f, .25f, 1);
    CHECK(f.p.state == ROUTE_FOLLOW && f.p.index == 1);
    NEAR(f.d-f.p.origin_cm, ROUTE_CLEAR_POSE_CM, .001f);
    NEAR(f.p.origin_cm, 507, .001f);
    NEAR(f.p.final_segment_origin_cm, 507, .001f);
    CHECK(f.p.segment_ms == first_ms && f.p.junctions_seen == 0);
    CHECK(f.p.navigation_recoveries == 0);
    printf("PASS lock angle=%g: first anchor=507 ms=%u, row1 progress=%.3f\n",
        (double)angle, first_ms, (double)(f.d-f.p.origin_cm));
}

static void test_timeout(void)
{
    Fixture f;
    exit_checkpoint(&f, 90);
    const uint32_t first_ms = f.now;
    /* Route-level static pose avoids the controller's separate stall guard.
     * Do not assert phase early: reach the actual deadline in the old code too. */
    while (f.now-first_ms+5 < JUNCTION_CLEAR_TIMEOUT_MS) {
        route_tick(&f, 0, 1);
        CHECK(f.p.state == ROUTE_CLEARING && f.p.index == 0);
    }
    route_tick(&f, 0, 1);
    CHECK(f.now-first_ms == JUNCTION_CLEAR_TIMEOUT_MS);
    CHECK(f.p.state == ROUTE_FAILED && f.p.failure == ROUTE_FAILURE_ACTION_TIMEOUT);
    CHECK(f.p.index == 0 && f.p.phase_ms == first_ms);
    NEAR(f.p.next_segment_origin_cm, 507, .001f);
    CHECK(f.p.next_segment_ms == first_ms);
    puts("PASS static CLEARING expires at its original deadline");
}

static void test_reentry(void)
{
    Fixture f;
    exit_checkpoint(&f, -62);
    const uint32_t first_ms = f.now;
    route_tick(&f, .25f, ROUTE_WAYPOINT_EXIT_CM+1);
    locked(&f, first_ms);
    route_tick(&f, .25f, ROUTE_WAYPOINT_EXIT_CM-1);
    locked(&f, first_ms);
    for (unsigned i=0; i<6; ++i) route_tick(&f, .25f, 1);
    CHECK(f.p.index == 1 && f.p.state == ROUTE_FOLLOW);
    NEAR(f.p.origin_cm, 507, .001f);
    CHECK(f.p.segment_ms == first_ms);
    puts("PASS leaving/reentering the 14 cm pose window preserves the first anchor");
}

static LineFollow car;
static GraySensor sensor;
static EncoderCounts counts;
static uint32_t now;
static float left_cm, right_cm, heading;
static const float checkpoint_cm = 506.92f;

static void controller_tick(uint8_t mask, float dl, float dr, bool start)
{
    left_cm += dl;
    right_cm += dr;
    counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN *
        (int)lroundf(left_cm/car.odometry.left_cm_per_count));
    counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN *
        (int)lroundf(right_cm/car.odometry.right_cm_per_count));
    heading += (dl-dr)/WHEEL_TRACK_CM*ODOMETRY_HEADING_SCALE;
    now += 5;
    GrayObservation o = gray_sensor_update(&sensor, raw_for_line(mask),
        line_follow_have_recent_position(&car, now), car.reliable_position);
    line_follow_update_heading(&car, o, counts, now, .005f, start, true, heading);
}

static void alive(void)
{
    if (car.state == LINE_STOPPED || car.route.state == ROUTE_FAILED)
        fprintf(stderr, "controller d=%.3f index=%zu state=%d stop=%d failure=%d speed=%d\n",
            (double)car.odometry.distance_cm, car.route.index, car.route.state,
            car.stop_reason, car.route.failure, car.speed.fault);
    CHECK(car.state != LINE_IDLE && car.state != LINE_STOPPED);
    CHECK(car.route.failure == ROUTE_FAILURE_NONE && car.speed.fault == SPEED_FAULT_NONE);
    CHECK(car.heading_source == HEADING_IMU && car.route.navigation_recoveries == 0);
}

static void travel(float target)
{
    unsigned frames = 0;
    while (checkpoint_cm+left_cm < target-.0001f && frames++ < 2000) {
        float ds = fminf(.08f, target-checkpoint_cm-left_cm);
        controller_tick(0x18, ds, ds, false);
        alive();
        CHECK(car.route.index == 5 && car.route.state != ROUTE_EXECUTING);
        CHECK(!car.route.turn_approaching);
    }
    CHECK(frames < 2000);
    NEAR(car.odometry.distance_cm, target, .03f);
}

static void node_at(float target)
{
    travel(target-.32f);
    uint16_t previous = car.route.junctions_seen;
    controller_tick(0x1f, .08f, .08f, false);
    alive();
    CHECK(car.route.junctions_seen == previous);
    CHECK(car.route.state != ROUTE_EXECUTING);
    for (unsigned i=0; i<3; ++i) {
        controller_tick(0x1f, .08f, .08f, false);
        alive();
    }
    CHECK(car.observation.line_mask == 0x1f);
    CHECK(car.observation.raw_mask == raw_for_line(0x1f));
    CHECK(car.route.junctions_seen == previous+1);
    NEAR(car.odometry.distance_cm, target, .03f);
}

static void test_controller(void)
{
    CHECK(route_count > 5);
    CHECK(route[4].action == CUSTOM_TURN && route[4].angle_deg == 90);
    CHECK(route[4].short_link_cm == 30 && !route[4].corner_arc_enabled);
    CHECK(route[5].action == CUSTOM_TURN && route[5].angle_deg == -90);
    CHECK(route[5].segment_length_cm == 130 && route[5].turn_approach_cm == 9);
    CHECK(route[5].short_link_cm == 0 && !route[5].corner_arc_enabled);
    CHECK(route[5].junction_count == 2 && route[5].turn_speed == 28);
    OdometryCalibration c = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true};
    line_follow_init(&car, c, route, route_count, NULL, NULL);
    gray_sensor_init(&sensor);
    counts = (EncoderCounts){30000,30000};
    for (unsigned i=0; i<6; ++i) controller_tick(0x18, 0, 0, i==5);
    CHECK(car.start_result == LINE_START_ACCEPTED && car.route.pose_mode);

    /* Only the already-authorized row4 exit is installed. The short-link
     * approach/pivot and rows0..3 are outside this regression. Row4's pivot
     * has no outgoing short-link tracker because row5.short_link_cm is zero.
     * Normalize its outgoing west heading to -pi/2 and translate odometry
     * once onto the real waypoint4. All subsequent motion is encoder/IMU API. */
    now = 54248;
    car.route.index = 4;
    car.route.state = ROUTE_EXECUTING;
    car.route.entry_heading = car.route.action_start_heading = -pi;
    car.route.entry_cm = 496;
    car.route.phase_ms = 53748;
    car.route.junctions_seen = 1;
    car.route.repeat_count = 1;
    heading = car.odometry.heading_rad = -pi/2;
    car.odometry.distance_cm = checkpoint_cm;
    car.odometry.left_distance_cm = car.odometry.right_distance_cm = checkpoint_cm;
    const float wx = car.route.waypoint_x_cm[4]+1-car.route.start_x_cm;
    const float wy = car.route.waypoint_y_cm[4]-car.route.start_y_cm;
    const float cs = cosf(car.route.start_heading_rad);
    const float sn = sinf(car.route.start_heading_rad);
    car.odometry.x_cm = wx*cs+wy*sn;
    car.odometry.y_cm = -wx*sn+wy*cs;
    CHECK(!car.route.next_segment_origin_valid);

    stage = "controller-first-exit";
    controller_tick(0x18, .08f, .08f, false);
    alive();
    CHECK(car.route.index == 4 && car.route.state == ROUTE_CLEARING);
    CHECK(car.route.next_segment_origin_valid);
    float anchor = car.route.next_segment_origin_cm;
    uint32_t anchor_ms = car.route.next_segment_ms;
    NEAR(anchor, 507, .03f);
    CHECK(anchor_ms == now && car.route.phase_ms == now);
    NEAR(car.route.clear_cm, anchor, .001f);

    stage = "controller-clear-within-window";
    unsigned frames = 0;
    while (car.route.index == 4 && frames++ < 40) {
        controller_tick(0x18, .08f, .08f, false);
        alive();
        CHECK(hypotf(car.route.pose_axle_x_cm-car.route.waypoint_x_cm[4],
            car.route.pose_axle_y_cm-car.route.waypoint_y_cm[4]) < ROUTE_WAYPOINT_EXIT_CM);
        CHECK(car.observation.line_mask == 0x18);
        if (car.route.index == 4) {
            CHECK(car.route.state == ROUTE_CLEARING);
            CHECK(car.route.phase_ms == anchor_ms && car.route.next_segment_ms == anchor_ms);
            NEAR(car.route.clear_cm, anchor, .001f);
            NEAR(car.route.next_segment_origin_cm, anchor, .001f);
            CHECK(car.odometry.distance_cm-anchor < ROUTE_CLEAR_POSE_CM);
        }
    }
    CHECK(frames < 40 && car.route.index == 5 && car.route.state == ROUTE_FOLLOW);
    CHECK(car.odometry.distance_cm-anchor >= ROUTE_CLEAR_POSE_CM);
    CHECK(car.odometry.distance_cm-anchor < ROUTE_CLEAR_POSE_CM+.1f);
    NEAR(car.route.origin_cm, anchor, .001f);
    NEAR(car.route.final_segment_origin_cm, anchor, .001f);
    CHECK(car.route.segment_ms == anchor_ms);
    printf("PASS controller row4 -> row5: anchor=%.6f ms=%u clear_progress=%.3f\n",
        (double)anchor, anchor_ms, (double)(car.odometry.distance_cm-anchor));

    stage = "controller-row5-previous-node";
    node_at(566.454468f);
    CHECK(car.route.state == ROUTE_CLEARING && car.route.passing_junction);
    CHECK(car.route.index == 5 && car.route.junctions_seen == 1);
    CHECK(!car.route.turn_approaching && !route_target_ready(&car.route, car.odometry.distance_cm, false));
    NEAR(car.route.origin_cm, anchor, .001f);
    CHECK(car.route.segment_ms == anchor_ms);
    printf("PASS row5 previous node=%.3f: counted without turn\n", (double)car.odometry.distance_cm);

    stage = "controller-row5-corner";
    node_at(623.514465f);
    CHECK(car.route.state == ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(!car.route.passing_junction && car.route.index == 5 && car.route.junctions_seen == 2);
    CHECK(route_target_ready(&car.route, car.odometry.distance_cm, false));
    NEAR(car.route.origin_cm, anchor, .001f);
    CHECK(car.route.segment_ms == anchor_ms);
    CHECK(route[5].segment_length_cm == 130 && car.route.turn_approach_cm == 9);
    printf("PASS row5 corner=%.3f: EXECUTING approach, gate margin=%.3f cm\n",
        (double)car.odometry.distance_cm,
        (double)(car.odometry.distance_cm+ROUTE_GATE_LOOKAHEAD_CM-anchor-130));

    stage = "controller-row5-nine-cm";
    const float approach = car.route.turn_approach_origin_cm;
    NEAR(approach, car.odometry.distance_cm, .001f);
    frames = 0;
    while (car.route.turn_approaching && frames++ < 150) {
        CHECK(car.odometry.distance_cm-approach < 9);
        NEAR(car.left_target_cm_s, car.right_target_cm_s, .1f);
        controller_tick(0x18, .08f, .08f, false);
        alive();
        CHECK(car.route.state == ROUTE_EXECUTING && car.route.index == 5);
        if (car.odometry.distance_cm-approach < 9) CHECK(car.route.turn_approaching);
    }
    CHECK(frames > 100 && frames < 150 && !car.route.turn_approaching);
    CHECK(car.odometry.distance_cm-approach >= 9 && car.odometry.distance_cm-approach < 9.1f);
    CHECK(car.left_target_cm_s >= 0 && car.left_target_cm_s < car.right_target_cm_s);
    for (unsigned i=0; i<5; ++i) {
        controller_tick(0, .005f*car.left_target_cm_s, .005f*car.right_target_cm_s, false);
        alive();
        CHECK(car.route.index == 5 && car.route.state == ROUTE_EXECUTING);
        CHECK(car.left_target_cm_s < car.right_target_cm_s);
    }
    CHECK(car.odometry.heading_rad < car.route.action_start_heading);
    printf("PASS row5 left pivot after >=9 cm: targets=%.3f/%.3f\n",
        (double)car.left_target_cm_s, (double)car.right_target_cm_s);
}


/* These are desired line patterns encoded as GPIO input, not recorded raw GPIO
 * samples. Distance breakpoints follow the row6 trace; timing, motion and pose
 * are synthetic. In particular, the first row5 exit anchor is NOT field truth. */
static uint8_t row6_pattern(float d)
{
    if (d < 686.989868f) return 0x18;
    if (d <= 688.435f) return 0xff;
    if (d < 689.193298f) return 0xfd;
    if (d < 689.6f) return 0xd0;
    return 0;
}

static void test_controller_row6(void)
{
    const float pivot_cm = 652.349243f;
    const float approach_cm = 643.271545f;
    const float entry_heading = 4.721662f-2*pi;
    CHECK(route_count > 6);
    CHECK(route[5].action == CUSTOM_TURN && route[5].angle_deg == -90);
    CHECK(route[5].segment_length_cm == 130 && route[5].turn_approach_cm == 9);
    CHECK(route[6].action == CUSTOM_TURN && route[6].angle_deg == -90);
    CHECK(route[6].segment_length_cm == 45 && route[6].turn_approach_cm == 9);
    CHECK(route[6].junction_count == 1 && route[6].turn_speed == 28);
    CHECK(route[6].cruise_speed == 80 && !route[6].corner_arc_enabled);
    CHECK(route[5].short_link_cm == 0 && route[6].short_link_cm == 0);
    NEAR(ODOMETRY_HEADING_SCALE, .748f, .00001f);
    OdometryCalibration c = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true};
    line_follow_init(&car, c, route, route_count, NULL, NULL);
    gray_sensor_init(&sensor);
    counts = (EncoderCounts){30000,30000};
    for (unsigned i=0; i<6; ++i) controller_tick(0x18, 0, 0, i==5);
    CHECK(car.start_result == LINE_START_ACCEPTED && car.route.pose_mode);

    /* Install only the already-authorized row5 pivot START. Its completed
     * approach belongs to the checkpoint, but its angle and exit must now be
     * earned by the real controller. No row6 origin/CLEARING state is assigned.
     * One fixed translation keeps the modeled pivot close to waypoint5. */
    now = 20000;
    car.route.index = 5;
    car.route.state = ROUTE_EXECUTING;
    car.route.entry_cm = pivot_cm;
    car.route.entry_heading = car.route.action_start_heading = entry_heading;
    car.route.turn_approach_origin_cm = approach_cm;
    car.route.turn_approach_cm = route[5].turn_approach_cm;
    car.route.turn_approaching = false;
    car.route.phase_ms = car.route.last_sample_ms = now;
    car.route.junctions_seen = 2;
    car.route.repeat_count = 1;
    heading = car.odometry.heading_rad = entry_heading;
    car.odometry.distance_cm = pivot_cm;
    car.odometry.left_distance_cm = car.odometry.right_distance_cm = pivot_cm;
    const float wx = car.route.waypoint_x_cm[5]+5-car.route.start_x_cm;
    const float wy = car.route.waypoint_y_cm[5]-5-car.route.start_y_cm;
    const float cs = cosf(car.route.start_heading_rad);
    const float sn = sinf(car.route.start_heading_rad);
    car.odometry.x_cm = wx*cs+wy*sn;
    car.odometry.y_cm = -wx*sn+wy*cs;
    CHECK(!car.route.next_segment_origin_valid && !car.route.line_exit_confirmed);
    CHECK(pivot_cm-approach_cm >= 9);

    stage = "row6-row5-real-pivot";
    controller_tick(0, 0, 0, false);
    alive();
    unsigned frames = 0;
    while (car.route.state == ROUTE_EXECUTING && frames++ < 600) {
        CHECK(car.route.index == 5 && !car.route.next_segment_origin_valid);
        CHECK(car.left_target_cm_s >= 0 && car.left_target_cm_s < car.right_target_cm_s);
        /* Perfect target following is an explicit synthetic plant assumption.
         * controller_tick quantizes wheel travel and integrates IMU yaw using
         * the same 0.748 calibrated slip gain; angle is never directly set again. */
        controller_tick(0, .005f*car.left_target_cm_s, .005f*car.right_target_cm_s, false);
        alive();
    }
    CHECK(frames > 50 && frames < 600);
    CHECK(car.route.index == 5 && car.route.state == ROUTE_CLEARING);
    CHECK(car.route.next_segment_origin_valid && car.route.line_exit_confirmed);
    CHECK(!car.route.turn_exit_search && car.observation.line_mask == 0);
    float turn = entry_heading-car.odometry.heading_rad;
    CHECK(turn >= JUNCTION_TURN_TARGET_RAD-ROUTE_WAYPOINT_EXIT_ANGLE_RAD);
    CHECK(turn < JUNCTION_TURN_TARGET_RAD);
    NEAR(heading-entry_heading, (left_cm-right_cm)/WHEEL_TRACK_CM*.748f, .0001f);
    NEAR(car.odometry.distance_cm, pivot_cm+.5f*(left_cm+right_cm), .03f);
    const float anchor = car.route.next_segment_origin_cm;
    const uint32_t anchor_ms = car.route.next_segment_ms;
    NEAR(anchor, car.odometry.distance_cm, .001f);
    CHECK(anchor_ms == now && car.route.phase_ms == now);
    printf("PASS synthetic row5 pose exit: first anchor=%.6f turn=%.4f rad; not a measured field anchor\n",
        (double)anchor, (double)turn);

    stage = "row6-row5-clear-completes";
    frames = 0;
    while (car.route.index == 5 && frames++ < 40) {
        controller_tick(0x18, .08f, .08f, false);
        alive();
        CHECK(hypotf(car.route.pose_axle_x_cm-car.route.waypoint_x_cm[5],
            car.route.pose_axle_y_cm-car.route.waypoint_y_cm[5]) < ROUTE_WAYPOINT_EXIT_CM);
        if (car.route.index == 5) {
            CHECK(car.route.state == ROUTE_CLEARING);
            CHECK(car.route.phase_ms == anchor_ms && car.route.next_segment_ms == anchor_ms);
            NEAR(car.route.clear_cm, anchor, .001f);
            NEAR(car.route.next_segment_origin_cm, anchor, .001f);
            CHECK(car.odometry.distance_cm-anchor < ROUTE_CLEAR_POSE_CM);
        }
    }
    CHECK(frames < 40 && car.route.index == 6 && car.route.state == ROUTE_FOLLOW);
    CHECK(car.observation.line_mask == 0x18 && car.route.junctions_seen == 0);
    CHECK(car.odometry.distance_cm-anchor >= ROUTE_CLEAR_POSE_CM);
    CHECK(car.odometry.distance_cm-anchor < ROUTE_CLEAR_POSE_CM+.1f);
    NEAR(car.route.origin_cm, anchor, .001f);
    NEAR(car.route.final_segment_origin_cm, anchor, .001f);
    CHECK(car.route.segment_ms == anchor_ms);
    printf("PASS row5 -> row6 after %.3f cm, original anchor retained\n",
        (double)(car.odometry.distance_cm-anchor));

    stage = "row6-next-corner-pattern";
    frames = 0;
    float first_bar = 0;
    uint32_t first_bar_ms = 0;
    unsigned patterns = 0;
    while (car.odometry.distance_cm < 690 && frames++ < 400) {
        float d = car.odometry.distance_cm;
        float ds = fminf(.08f, 690-d);
        /* End the narrow run exactly at the trace's first wide-pattern distance. */
        if (d < 686.989868f) ds = fminf(ds, 686.989868f-d);
        uint8_t mask = row6_pattern(d+ds);
        if (mask == 0xff) patterns |= 1;
        else if (mask == 0xfd) patterns |= 2;
        else if (mask == 0xd0) patterns |= 4;
        else if (mask == 0) patterns |= 8;
        controller_tick(mask, ds, ds, false);
        alive();
        CHECK(car.route.index == 6);
        NEAR(car.route.origin_cm, anchor, .001f);
        CHECK(car.route.segment_ms == anchor_ms);
        if (car.observation.line_mask == 0xff && first_bar_ms == 0) {
            first_bar = car.odometry.distance_cm;
            first_bar_ms = now;
            CHECK(route_target_ready(&car.route, first_bar, false));
        }
        if (car.route.junctions_seen == 0) {
            CHECK(car.route.state != ROUTE_EXECUTING);
        } else {
            CHECK(car.route.junctions_seen == 1 && car.route.state == ROUTE_EXECUTING);
            CHECK(car.route.turn_approaching && !car.route.passing_junction);
        }
    }
    CHECK(frames < 400 && patterns == 15 && first_bar_ms != 0);
    CHECK(car.route.index == 6 && car.route.junctions_seen == 1);
    CHECK(car.route.state == ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(car.observation.line_mask == 0 && car.route.bar_hold_ms == first_bar_ms);
    NEAR(car.route.turn_approach_origin_cm, first_bar, .001f);
    NEAR(car.route.turn_approach_cm, 9, .001f);
    printf("PASS row6 ff/fd/d0/none: count=1 EXECUTING approach, first filtered bar=%.3f gate margin=%.3f\n",
        (double)first_bar, (double)(first_bar+ROUTE_GATE_LOOKAHEAD_CM-anchor-45));

    stage = "row6-nine-cm-left-pivot";
    frames = 0;
    while (car.route.turn_approaching && frames++ < 150) {
        CHECK(car.odometry.distance_cm-first_bar < 9);
        NEAR(car.left_target_cm_s, car.right_target_cm_s, .1f);
        controller_tick(0, .08f, .08f, false);
        alive();
        CHECK(car.route.index == 6 && car.route.state == ROUTE_EXECUTING);
        if (car.odometry.distance_cm-first_bar < 9) CHECK(car.route.turn_approaching);
    }
    CHECK(frames < 150 && !car.route.turn_approaching);
    CHECK(car.odometry.distance_cm-first_bar >= 9 && car.odometry.distance_cm-first_bar < 9.1f);
    CHECK(car.left_target_cm_s >= 0 && car.left_target_cm_s < car.right_target_cm_s);
    const float pivot_progress = car.odometry.distance_cm-first_bar;
    for (unsigned i=0; i<5; ++i) {
        controller_tick(0, .005f*car.left_target_cm_s, .005f*car.right_target_cm_s, false);
        alive();
        CHECK(car.route.index == 6 && car.route.state == ROUTE_EXECUTING);
        CHECK(car.left_target_cm_s < car.right_target_cm_s);
    }
    CHECK(car.odometry.heading_rad < car.route.action_start_heading);
    CHECK(route[5].segment_length_cm == 130 && route[6].segment_length_cm == 45);
    printf("PASS row6 left pivot after %.3f cm: targets=%.3f/%.3f; table lengths=130/45\n",
        (double)pivot_progress, (double)car.left_target_cm_s, (double)car.right_target_cm_s);
}

int main(int argc, char **argv)
{
    CHECK(argc == 2);
    stage = argv[1];
    if (!strcmp(stage, "right90")) test_lock(90);
    else if (!strcmp(stage, "left90")) test_lock(-90);
    else if (!strcmp(stage, "right62")) test_lock(62);
    else if (!strcmp(stage, "left62")) test_lock(-62);
    else if (!strcmp(stage, "timeout")) test_timeout();
    else if (!strcmp(stage, "reentry")) test_reentry();
    else if (!strcmp(stage, "controller")) test_controller();
    else if (!strcmp(stage, "controller_row6")) test_controller_row6();
    else CHECK(false);
    printf("PASS %s: %u checks\n", argv[1], checks);
    return 0;
}
