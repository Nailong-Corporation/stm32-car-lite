/* Row 7 checkpoint replay; wheel travel and GPIO filtering use production code. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

#if !POSE_NAV_ENABLED || !MPU6050_ENABLED
#error "Requires pose navigation and synthetic valid IMU heading"
#endif

static LineFollow car;
static GraySensor sensor;
static EncoderCounts counts;
static uint32_t now;
static unsigned checks;
static float left_cm, right_cm, heading;
static const float checkpoint_cm = 200.0f;
static const char *stage = "setup";
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL stage=%s assertion=%s d=%.3f segment=%.1f state=%d " \
        "index=%zu count=%u mask=0x%02x approaching=%d targets=%.3f/%.3f " \
        "stop=%d failure=%d\n", stage, #x, (double)car.odometry.distance_cm, \
        (double)route[7].segment_length_cm, car.route.state, car.route.index, \
        car.route.junctions_seen, car.observation.line_mask, car.route.turn_approaching, \
        (double)car.left_target_cm_s, (double)car.right_target_cm_s, \
        car.stop_reason, car.route.failure); exit(1); } } while (0)

static void tick(uint8_t mask, float dl, float dr, bool start)
{
    left_cm += dl; right_cm += dr;
    counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN *
        (int)lroundf(left_cm / car.odometry.left_cm_per_count));
    counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN *
        (int)lroundf(right_cm / car.odometry.right_cm_per_count));
    heading += (dl-dr) / WHEEL_TRACK_CM * ODOMETRY_HEADING_SCALE;
    now += 5;
    GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(mask),
        line_follow_have_recent_position(&car, now), car.reliable_position);
    line_follow_update_heading(&car, obs, counts, now, .005f, start, true, heading);
}

static void alive(void)
{
    CHECK(car.state != LINE_STOPPED && car.state != LINE_IDLE);
    CHECK(car.route.index == 7 && car.route.failure == ROUTE_FAILURE_NONE);
    CHECK(car.speed.fault == SPEED_FAULT_NONE && car.heading_source == HEADING_IMU);
}

static void travel(float target)
{
    unsigned frames = 0;
    while (left_cm < target-checkpoint_cm && frames++ < 600) {
        float ds = fminf(.08f, target-checkpoint_cm-left_cm);
        tick(0x18, ds, ds, false);
        alive();
        CHECK(car.route.state != ROUTE_EXECUTING && !car.route.turn_approaching);
    }
    CHECK(frames < 600);
    CHECK(fabsf(car.odometry.distance_cm-target) < .03f);
}

static void node_at(float target)
{
    /* Majority-of-three takes two samples; the strong node takes three more
     * including that first filtered sample. Four raw samples confirm at target. */
    travel(target-.32f);
    uint16_t previous = car.route.junctions_seen;
    tick(0x1f, .08f, .08f, false);
    alive();
    CHECK(car.route.junctions_seen == previous);
    CHECK(car.route.state != ROUTE_EXECUTING);
    for (unsigned i=0; i<3; ++i) {
        tick(0x1f, .08f, .08f, false);
        alive();
    }
    CHECK(car.observation.line_mask == 0x1f);
    CHECK(car.route.junctions_seen == previous+1);
    CHECK(fabsf(car.odometry.distance_cm-target) < .03f);
}

int main(void)
{
    CHECK(route_count > 8);
    CHECK(route[7].junction_count == 5 && route[7].action == CUSTOM_TURN);
    CHECK(route[7].angle_deg == -90 && route[7].turn_speed == 28);
    CHECK(route[7].cruise_speed == 80 && !route[7].corner_arc_enabled);
    CHECK(route[7].short_link_cm == 0 && route[7].turn_approach_cm == 9);
    /* Allow both tables to reach the behavioral assertion in --before mode. */
    CHECK(route[7].segment_length_cm == 265 || route[7].segment_length_cm == 275);
    OdometryCalibration c = {LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV, WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true};
    line_follow_init(&car, c, route, route_count, NULL, NULL);
    gray_sensor_init(&sensor);
    counts = (EncoderCounts){30000,30000};
    for (unsigned i=0; i<6; ++i) tick(0x18, 0, 0, i==5);
    CHECK(car.start_result == LINE_START_ACCEPTED && car.route.pose_mode);
    /* Skip the preceding actions, preserving the real table and its waypoints.
     * Local IMU zero is the incoming heading; no prior turn is simulated. */
    car.route.index = 7;
    car.route.origin_cm = car.route.final_segment_origin_cm = 0;
    car.route.junctions_seen = 4;
    car.route.repeat_count = 1;
    /* Skip the uneventful first 200 cm; encoder deltas begin at this checkpoint. */
    car.odometry.distance_cm = checkpoint_cm;
    car.odometry.left_distance_cm = car.odometry.right_distance_cm = checkpoint_cm;
    car.odometry.x_cm = car.odometry.sensor_distance_cm = checkpoint_cm;
    car.odometry.sensor_x_cm = checkpoint_cm + GRAY_FORWARD_OFFSET_CM;

    stage = "previous-node";
    node_at(205.56f);
    CHECK(car.route.junctions_seen == 5);
    CHECK(car.route.passing_junction && car.route.state == ROUTE_CLEARING);
    CHECK(!car.route.turn_approaching);
    printf("PASS previous-node d=%.3f count=%u: counted without EXECUTING\n",
        (double)car.odometry.distance_cm, car.route.junctions_seen);

    stage = "corner-authorization";
    /* Actual final confirmation: d=970.293 minus segment origin=730.679. */
    node_at(970.293f-730.679f);
    CHECK(car.route.state == ROUTE_EXECUTING);
    CHECK(car.route.turn_approaching && !car.route.passing_junction);
    CHECK(car.route.junctions_seen == 6);
    CHECK(car.route.turn_approach_cm == 9);
    CHECK(fabsf(car.route.turn_approach_origin_cm-car.odometry.distance_cm) < .03f);
    printf("PASS corner-authorization d=%.3f count=%u: EXECUTING turn_approaching\n",
        (double)car.odometry.distance_cm, car.route.junctions_seen);

    stage = "nine-cm-approach";
    const float origin = car.route.turn_approach_origin_cm;
    unsigned approach_frames = 0;
    while (car.route.turn_approaching && approach_frames++ < 150) {
        CHECK(car.odometry.distance_cm-origin < 9);
        CHECK(fabsf(car.left_target_cm_s-car.right_target_cm_s) < .1f);
        tick(0x18, .08f, .08f, false);
        alive();
        CHECK(car.route.state == ROUTE_EXECUTING);
        if (car.odometry.distance_cm-origin < 9)
            CHECK(car.route.turn_approaching);
    }
    CHECK(approach_frames > 100 && approach_frames < 150);
    CHECK(!car.route.turn_approaching);
    CHECK(car.odometry.distance_cm-origin >= 9);
    CHECK(car.odometry.distance_cm-origin < 9.1f);
    printf("PASS approach: pivot begins after %.3f cm\n",
        (double)(car.odometry.distance_cm-origin));

    stage = "left-pivot-sign";
    CHECK(car.left_target_cm_s < car.right_target_cm_s);
    for (unsigned i=0; i<5; ++i) {
        tick(0, .005f*car.left_target_cm_s, .005f*car.right_target_cm_s, false);
        alive();
        CHECK(car.route.state == ROUTE_EXECUTING && !car.route.turn_approaching);
        CHECK(car.left_target_cm_s >= 0 && car.left_target_cm_s < car.right_target_cm_s);
    }
    CHECK(car.odometry.heading_rad < car.route.action_start_heading);
    printf("PASS left-pivot-sign: targets=%.3f/%.3f heading_delta=%.4f; %u checks\n",
        (double)car.left_target_cm_s, (double)car.right_target_cm_s,
        (double)(car.odometry.heading_rad-car.route.action_start_heading), checks);
    return 0;
}
