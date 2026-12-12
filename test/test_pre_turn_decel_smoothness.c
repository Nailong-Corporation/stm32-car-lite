/* Regression test for pre-turn deceleration smoothness (fixing bang-bang
 * limit-cycle jitter when holding reduced turn_speed before a junction).
 *
 * Verifies:
 * 1. speed_control_update_decel() is continuous across overspeed in [-5, +5]
 *    with zero cliff at -3 cm/s and exact match to normal mode at overspeed <= 0.
 * 2. Positive integral is preserved under small noise around target (no 0-crossing
 *    wipe) while still cleared on genuine overspeed.
 * 3. Closed-loop deceleration from 160/190 cm/s down to 50/28 cm/s followed by
 *    extended pre-junction hold (search_pending / late junction) stays smooth
 *    without speed ripple or PWM slamming, and still meets entry speed gates. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #x); \
    exit(1); \
} } while (0)

static void test_decel_feedforward_continuity(void)
{
    const float targets_arr[][2] = {
        {50.0f, 50.0f},
        {54.0f, 46.0f},
        {28.0f, 28.0f},
        {100.0f, 95.0f},
    };
    for (size_t ti = 0; ti < sizeof(targets_arr) / sizeof(targets_arr[0]); ++ti) {
        float lt = targets_arr[ti][0];
        float rt = targets_arr[ti][1];
        float prev_l = -1.0f, prev_r = -1.0f;
        /* Sweep overspeed from -5.0 to +6.0 in 0.1 cm/s increments. */
        for (int k = -50; k <= 60; ++k) {
            float ov = 0.1f * (float)k;
            SpeedControl sc;
            speed_control_init(&sc);
            MotorCommand cmd;
            CHECK(speed_control_update_decel(&sc, lt, rt, lt + ov, rt + ov, 0.005f,
                                             false, true, &cmd));
            if (prev_l >= 0.0f) {
                /* Must have no step discontinuity (old cliff was >50 PWM in 0.02 cm/s). */
                CHECK(fabsf(cmd.left - prev_l) < 4.5f);
                CHECK(fabsf(cmd.right - prev_r) < 4.5f);
            }
            if (ov <= 0.0f) {
                SpeedControl sc_norm;
                speed_control_init(&sc_norm);
                MotorCommand cmd_norm;
                CHECK(speed_control_update_decel(&sc_norm, lt, rt, lt + ov, rt + ov, 0.005f,
                                                 false, false, &cmd_norm));
                CHECK(fabsf(cmd.left - cmd_norm.left) < 1e-4f);
                CHECK(fabsf(cmd.right - cmd_norm.right) < 1e-4f);
            }
            prev_l = cmd.left;
            prev_r = cmd.right;
        }
        /* At large symmetric overspeed (+10 cm/s), common_ff is 0 so symmetric wheels cut to 0 PWM. */
        if (fabsf(lt - rt) < 1e-3f) {
            SpeedControl sc;
            speed_control_init(&sc);
            MotorCommand cmd;
            CHECK(speed_control_update_decel(&sc, lt, rt, lt + 10.0f, rt + 10.0f, 0.005f,
                                             false, true, &cmd));
            CHECK(cmd.left == 0.0f && cmd.right == 0.0f);
        }
    }
}

static void test_decel_integral_deadband(void)
{
    SpeedControl sc;
    speed_control_init(&sc);
    sc.left.integral = 2.0f;
    sc.right.integral = 2.0f;
    MotorCommand cmd;
    /* Small +0.3 cm/s noise above target must NOT wipe positive integral. */
    CHECK(speed_control_update_decel(&sc, 50.0f, 50.0f, 50.3f, 50.3f, 0.005f,
                                     false, true, &cmd));
    CHECK(sc.left.integral > 1.5f);
    CHECK(sc.right.integral > 1.5f);
    /* Genuine overspeed above BRAKING_DECEL_INTEGRAL_CLEAR_CM_S clears positive integral. */
    CHECK(speed_control_update_decel(&sc, 50.0f, 50.0f, 54.0f, 54.0f, 0.005f,
                                     false, true, &cmd));
    CHECK(sc.left.integral == 0.0f);
    CHECK(sc.right.integral == 0.0f);
}

static float coast_decel_cm_s2(float v)
{
    return 130.0f + 0.25f * fmaxf(0.0f, v);
}

static uint8_t mask_for_lateral_offset(float y_sensor_cm)
{
    float line_in_sensor = -y_sensor_cm;
    int pair = (int)lroundf(line_in_sensor / GRAY_SENSOR_PITCH_CM + 3.0f);
    if (pair < 0) pair = 0;
    if (pair > 6) pair = 6;
    return (uint8_t)(3U << (unsigned)pair);
}

static void verify_closed_loop_pre_junction_hold(int cruise_speed, float turn_speed,
                                                 bool corner_arc, float init_y_cm)
{
    RouteStep steps[2] = {
        { 175.0f, 3U, CUSTOM_TURN, cruise_speed, turn_speed, 90.0f, corner_arc, 9.0f, 0.0f },
        { 105.0f, 1U, STOP, 80, turn_speed, 0.0f, false, 0.0f, 0.0f },
    };
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow car;
    GraySensor sensor;
    line_follow_init(&car, cal, steps, 2U, NULL, NULL);
    CHECK(car.route.valid);
    gray_sensor_init(&sensor);
    EncoderCounts counts = {30000U, 30000U};
    uint32_t now_ms = 0;
    for (unsigned i = 0; i < 6; ++i) {
        now_ms += 5U;
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(0x18U),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, 0.005f, i == 5U, true, 0.0f);
    }
    CHECK(car.start_result == LINE_START_ACCEPTED);

    const float dt = 0.005f;
    const float cm_per_count = (float)M_PI * LEFT_WHEEL_DIAMETER_CM /
        LEFT_COUNTS_PER_WHEEL_REV * ODOMETRY_DISTANCE_SCALE;
    float accum_l = 0.0f, accum_r = 0.0f;
    float vl = 0.0f, vr = 0.0f;
    float y_cm = init_y_cm, heading = 0.0f;

    /* Place junction 22 cm AFTER the gate so the car decelerates to turn_speed
     * and holds reduced speed before the junction (exact scenario that jittered). */
    float gate_d = 175.0f - ROUTE_GATE_LOOKAHEAD_CM;
    float corner_d = gate_d + 22.0f;

    bool in_hold_zone = false;
    unsigned hold_frames = 0;
    unsigned steady_hold_frames = 0;
    float hold_min_v = 999.0f, hold_max_v = 0.0f;
    float max_pwm_step = 0.0f;
    float prev_pwml = -1.0f, prev_pwmr = -1.0f;
    bool prev_steady = false;
    float brake_start_d = -1.0f;
    bool reached_executing = false;

    for (unsigned step = 0; step < 4000U; ++step) {
        float pwml = car.command.enabled ? car.command.left : 0.0f;
        float pwmr = car.command.enabled ? car.command.right : 0.0f;
        for (int w = 0; w < 2; ++w) {
            float v = w == 0 ? vl : vr;
            float pwm = w == 0 ? pwml : pwmr;
            float other_pwm = w == 0 ? pwmr : pwml;
            float ac = coast_decel_cm_s2(v);
            float dv;
            if (pwm <= 0.0f && other_pwm <= 0.0f) {
                dv = -ac;
            } else if (pwm <= 0.0f && other_pwm > 0.0f) {
                dv = -1.35f * ac;
            } else {
                float v_ref = fmaxf(20.0f, v);
                float tau = fmaxf(0.12f, v_ref / coast_decel_cm_s2(v_ref));
                float v_ss = pwm / SPEED_FEEDFORWARD;
                dv = (v_ss - v) / tau;
                float drive_cap = 320.0f * fmaxf(0.0f, 1.0f - v / VEHICLE_MAX_SPEED_CM_S);
                if (dv > drive_cap) dv = drive_cap;
            }
            v = fmaxf(0.0f, v + dv * dt);
            if (w == 0) vl = v;
            else vr = v;
        }

        accum_l += vl * dt;
        accum_r += vr * dt;
        int cl = (int)lroundf(accum_l / cm_per_count);
        int cr = (int)lroundf(accum_r / cm_per_count);
        counts.left = (uint16_t)(30000 + ENCODER_LEFT_SIGN * cl);
        counts.right = (uint16_t)(30000 + ENCODER_RIGHT_SIGN * cr);

        float v_avg = 0.5f * (vl + vr);
        heading += ((vl - vr) / WHEEL_TRACK_CM) * dt;
        y_cm += v_avg * sinf(heading) * dt;
        float y_sensor = y_cm + GRAY_FORWARD_OFFSET_CM * sinf(heading);
        float d = car.odometry.distance_cm;
        uint8_t mask = d >= corner_d ? 0x1fU : mask_for_lateral_offset(y_sensor);

        now_ms += 5U;
        GrayObservation obs = gray_sensor_update(&sensor, raw_for_line(mask),
            line_follow_have_recent_position(&car, now_ms), car.reliable_position);
        line_follow_update_heading(&car, obs, counts, now_ms, dt, false, true, heading);
        CHECK(car.state != LINE_STOPPED);
        CHECK(car.route.failure == ROUTE_FAILURE_NONE);

        d = car.odometry.distance_cm;
        /* Once settled in the pre-junction hold zone (5 cm past gate until corner),
         * check that speed stays tight around turn_speed with no PWM slamming. */
        if (d >= gate_d + 5.0f && d < corner_d - 0.5f &&
            car.route.state == ROUTE_FOLLOW) {
            in_hold_zone = true;
            ++hold_frames;
            float meas_outer = fmaxf(car.odometry.left_speed_cm_s, car.odometry.right_speed_cm_s);
            if (meas_outer < hold_min_v) hold_min_v = meas_outer;
            if (meas_outer > hold_max_v) hold_max_v = meas_outer;
            /* Measure longitudinal hold PWM smoothness on straight centered frames;
             * exclude discrete 8-ch sensor channel-step steering transients (e.g. 0x18->0x30). */
            bool steady = (mask == 0x18U) &&
                          fabsf(car.left_target_cm_s - car.right_target_cm_s) < 0.5f;
            if (steady) ++steady_hold_frames;
            if (prev_pwml >= 0.0f && steady && prev_steady) {
                float dl_pwm = fabsf(car.command.left - prev_pwml);
                float dr_pwm = fabsf(car.command.right - prev_pwmr);
                if (dl_pwm > max_pwm_step) max_pwm_step = dl_pwm;
                if (dr_pwm > max_pwm_step) max_pwm_step = dr_pwm;
            }
            prev_pwml = car.command.left;
            prev_pwmr = car.command.right;
            prev_steady = steady;
        }

        if (car.route.state == ROUTE_BRAKING && brake_start_d < 0.0f) brake_start_d = d;
        if (car.route.state == ROUTE_EXECUTING) {
            reached_executing = true;
            float meas_fast = fmaxf(car.odometry.left_speed_cm_s, car.odometry.right_speed_cm_s);
            CHECK(meas_fast <= turn_speed + 0.5f);
            if (brake_start_d >= 0.0f) CHECK(d - brake_start_d < 2.5f);
            break;
        }
    }
    printf("  hold cruise=%d turn=%.0f arc=%d y0=%.1f -> v=[%.2f, %.2f] max_dPWM=%.2f\n",
           cruise_speed, turn_speed, corner_arc ? 1 : 0, init_y_cm,
           hold_min_v, hold_max_v, max_pwm_step);
    CHECK(in_hold_zone && hold_frames >= 30U && steady_hold_frames >= 25U);
    CHECK(reached_executing);
    /* Old buggy code dipped ~6-7 cm/s below turn_speed and slammed PWM by >50/frame. */
    CHECK(hold_max_v - hold_min_v < 4.0f);
    CHECK(hold_min_v >= turn_speed - 3.5f);
    CHECK(hold_max_v <= turn_speed + 1.5f);
    CHECK(max_pwm_step < 12.0f);
}

int main(void)
{
    test_decel_feedforward_continuity();
    test_decel_integral_deadband();
    verify_closed_loop_pre_junction_hold(160, 50.0f, true,  0.0f);
    verify_closed_loop_pre_junction_hold(190, 50.0f, true, -0.8f);
    verify_closed_loop_pre_junction_hold(160, 28.0f, false, 0.0f);
    verify_closed_loop_pre_junction_hold(190, 28.0f, false, 0.6f);
    printf("PASS pre_turn_decel_smoothness checks=%u\n", checks);
    return 0;
}
