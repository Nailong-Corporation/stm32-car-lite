/* Host unit tests for friction-aware cornering helpers, rising-only traction slew,
 * and compile-time SPEED_PROFILE (1=STABLE, 2=FAST, 3=EXTREME) x ESC_ENABLED (0/1). */
#include "gray_sensor.h"
#include "line_follow.h"
#include "motion_config.h"
#include "speed_control.h"
#include "steer_control.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

static unsigned checks;

#define CHECK(c) do { ++checks; if (!(c)) { \
    fprintf(stderr, "FAIL %s:%d (profile=%d esc=%d): %s\n", \
            __func__, __LINE__, SPEED_PROFILE, ESC_ENABLED, #c); \
    exit(1); \
} } while (0)

static bool nearf(float a, float b, float tol)
{
    return fabsf(a - b) <= tol;
}

static void test_friction_helpers(void)
{
    /* Preview curvature: symmetric, zero at center, NaN-safe */
    CHECK(steer_line_preview_curvature(0.0f) == 0.0f);
    CHECK(steer_line_preview_curvature(NAN) == 0.0f);
    float k2 = steer_line_preview_curvature(2.0f);
    float k2n = steer_line_preview_curvature(-2.0f);
    float k6 = steer_line_preview_curvature(6.0f);
    CHECK(nearf(k2, k2n, 1.0e-6f));
    float y2 = (2.0f / 7.0f) * GRAY_SENSOR_HALF_SPAN_CM;
    float expected_k2 = (2.0f * y2) / (GRAY_FORWARD_OFFSET_CM * GRAY_FORWARD_OFFSET_CM + y2 * y2);
    CHECK(nearf(k2, expected_k2, 1.0e-5f) && k2 > 0.0f && k6 > k2);

    /* Curve speed limit: obeys v <= sqrt(a_lat / kappa), never raises base_speed */
    float base = 180.0f;
    float a_lat = 600.0f;
    CHECK(steer_curve_speed_limit(0.0f, 0.0f, 100.0f, a_lat, base) == base);
    float cap_preview = steer_curve_speed_limit(7.0f, 0.0f, 100.0f, a_lat, base);
    CHECK(cap_preview < base && cap_preview >= CURVE_GOVERNOR_MIN_SPEED_CM_S);
    float cap_meas = steer_curve_speed_limit(0.0f, 8.0f, 80.0f, a_lat, base);
    CHECK(nearf(cap_meas, sqrtf(a_lat / (8.0f / 80.0f)), 1.0f));
    CHECK(steer_curve_speed_limit(0.0f, 0.0f, 100.0f, -1.0f, base) == base);
    CHECK(steer_curve_speed_limit(NAN, NAN, NAN, a_lat, base) == base);

    /* Corner search radius tightening: R0 -> pivot radius */
    CHECK(nearf(steer_corner_search_radius(0.0f), PURE_CORNER_SEARCH_RADIUS_CM, 1.0e-5f));
    CHECK(nearf(steer_corner_search_radius(PURE_CORNER_TIGHTEN_START_RAD),
                PURE_CORNER_SEARCH_RADIUS_CM, 1.0e-5f));
    CHECK(nearf(steer_corner_search_radius(PURE_CORNER_TIGHTEN_END_RAD),
                PURE_CORNER_PIVOT_RADIUS_CM, 1.0e-5f));
    CHECK(nearf(steer_corner_search_radius(-2.5f), PURE_CORNER_PIVOT_RADIUS_CM, 1.0e-5f));
    float r_mid = steer_corner_search_radius(
        0.5f * (PURE_CORNER_TIGHTEN_START_RAD + PURE_CORNER_TIGHTEN_END_RAD));
    CHECK(nearf(r_mid, 0.5f * (PURE_CORNER_SEARCH_RADIUS_CM + PURE_CORNER_PIVOT_RADIUS_CM), 1.0e-4f));

    /* Friction circle speed & outer wheel cap */
    CHECK(steer_friction_circle_speed(0.0f, a_lat) == 0.0f);
    CHECK(steer_friction_circle_speed(10.0f, -5.0f) == 0.0f);
    CHECK(nearf(steer_friction_circle_speed(10.0f, 1000.0f), 100.0f, 1.0e-3f));
    CHECK(steer_friction_outer_wheel_cap(0.0f, a_lat) == WHEEL_TARGET_MAX_CM_S);
    float ocap = steer_friction_outer_wheel_cap(5.0f, 1000.0f);
    CHECK(nearf(ocap, 1000.0f / 5.0f + 0.5f * WHEEL_TRACK_CM * 5.0f, 1.0e-3f));
    CHECK(steer_friction_outer_wheel_cap(5.0f, 0.0f) == 0.0f);

    /* Sharp-corner cue direction */
    CHECK(steer_corner_cue_direction(0x18U, 2U) == 0);   /* centered 2-bit */
    CHECK(steer_corner_cue_direction(0xFFU, 8U) == 0);   /* symmetric full bar */
    CHECK(steer_corner_cue_direction(0xF8U, 5U) == 1);   /* right branch */
    CHECK(steer_corner_cue_direction(0x1FU, 5U) == -1);  /* left branch */
    CHECK(steer_corner_cue_direction(0xE0U, 3U) == 0);   /* no center pair */
}

static void test_traction_slew(void)
{
    SpeedControl sc;
    speed_control_init(&sc);
    sc.traction_accel_cm_s2 = 500.0f; /* 1.0 cm/s per 2 ms step */
    MotorCommand cmd;

    /* Rising target is slewed from initial measured speed */
    CHECK(speed_control_update_decel(&sc, 100.0f, 100.0f, 20.0f, 20.0f, 0.002f, false, false, &cmd));
    CHECK(cmd.enabled);
    CHECK(nearf(sc.left_ref_cm_s, 21.0f, 1.0e-4f));
    CHECK(nearf(sc.right_ref_cm_s, 21.0f, 1.0e-4f));

    /* Falling targets pass through immediately (braking is not slewed) */
    CHECK(speed_control_update_decel(&sc, 5.0f, 0.0f, 20.0f, 18.0f, 0.002f, false, false, &cmd));
    CHECK(nearf(sc.left_ref_cm_s, 5.0f, 1.0e-4f));
    CHECK(nearf(sc.right_ref_cm_s, 0.0f, 1.0e-4f));

    /* Overshooting measured speed never pulls the slew reference upward */
    CHECK(speed_control_update_decel(&sc, 100.0f, 100.0f, 35.0f, 35.0f, 0.002f, false, false, &cmd));
    CHECK(nearf(sc.left_ref_cm_s, 6.0f, 1.0e-4f));
    CHECK(nearf(sc.right_ref_cm_s, 1.0f, 1.0e-4f));

    /* Zero/negative traction_accel disables slew */
    speed_control_reset(&sc);
    sc.traction_accel_cm_s2 = 0.0f;
    CHECK(speed_control_update_decel(&sc, 100.0f, 100.0f, 20.0f, 20.0f, 0.002f, false, false, &cmd));
    CHECK(!sc.ref_primed);
}

static void test_profile_constants_and_pure_behavior(void)
{
    /* Verify profile-specific compile-time configuration */
    CHECK(PROFILE_LAT_ACCEL_CM_S2 > 300.0f);
    CHECK(PROFILE_TRACTION_ACCEL_CM_S2 > 300.0f);
#if SPEED_PROFILE == SPEED_PROFILE_STABLE
    CHECK(nearf(LINE_FOLLOW_SPEED_CM_S, ESC_ENABLED ? 120.0f : 100.0f, 1.0e-3f));
    CHECK(nearf(PROFILE_ESC_CRUISE_THROTTLE, 0.60f, 1.0e-3f));
#elif SPEED_PROFILE == SPEED_PROFILE_FAST
    CHECK(nearf(LINE_FOLLOW_SPEED_CM_S, ESC_ENABLED ? 150.0f : 125.0f, 1.0e-3f));
    CHECK(nearf(PROFILE_ESC_CRUISE_THROTTLE, 0.70f, 1.0e-3f));
#else
    CHECK(nearf(LINE_FOLLOW_SPEED_CM_S, ESC_ENABLED ? 165.0f : 145.0f, 1.0e-3f));
    CHECK(nearf(PROFILE_ESC_CRUISE_THROTTLE, 0.80f, 1.0e-3f));
#endif

    CHECK(PROFILE_ESC_CRUISE_THROTTLE <= ESC_MAX_THROTTLE + 1.0e-6f);
    CHECK(ESC_CORNER_THROTTLE <= ESC_MAX_THROTTLE + 1.0e-6f);
    CHECK(ESC_BRAKE_THROTTLE <= ESC_MAX_THROTTLE + 1.0e-6f);

    /* Verify pure-mode ESC throttle & differential-drive yaw preservation */
    OdometryCalibration cal = {
        LEFT_WHEEL_DIAMETER_CM, RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV, RIGHT_COUNTS_PER_WHEEL_REV,
        WHEEL_TRACK_CM, ENCODER_LEFT_SIGN, ENCODER_RIGHT_SIGN, true
    };
    LineFollow f;
    line_follow_init(&f, cal, NULL, 0, NULL, NULL);
    GrayObservation centered = gray_classify(0x18U, false, 0.0f);
    EncoderCounts c = {0, 0};
    uint32_t ms = 0;
    for (int i = 0; i < 4; ++i) {
        line_follow_update_heading(&f, centered, c, ms, 0.002f, i == 3, true, 0.0f);
        ms += 2U;
    }
    CHECK(f.state == LINE_TRACKING);
    CHECK(nearf(line_follow_recommended_esc_throttle(&f), PROFILE_ESC_CRUISE_THROTTLE, 1e-4f));
    CHECK(line_follow_recommended_esc_throttle(&f) <= ESC_MAX_THROTTLE + 1.0e-6f);
    f.yaw_rate_rad_s = 12.0f;
    CHECK(nearf(line_follow_recommended_esc_throttle(&f),
                fmaxf(ESC_CORNER_THROTTLE, PROFILE_ESC_CRUISE_THROTTLE), 1e-4f));
    CHECK(line_follow_recommended_esc_throttle(&f) <= ESC_MAX_THROTTLE + 1.0e-6f);
    f.yaw_rate_rad_s = 0.0f;
    CHECK(nearf(f.speed.traction_accel_cm_s2, PROFILE_TRACTION_ACCEL_CM_S2, 1.0e-3f));

    /* Feed a sharp right curve cue (0xF8) then loss (0x00) -> enters pure_corner_searching */
    GrayObservation right_cue = gray_classify(0xF8U, true, 0.0f);
    line_follow_update_heading(&f, right_cue, c, ms, 0.002f, false, true, 0.0f);
    ms += 2U;
    CHECK(f.pure_corner_dir == 1);

    GrayObservation lost = gray_classify(0x00U, true, right_cue.position);
    line_follow_update_heading(&f, lost, c, ms, 0.002f, false, true, 0.0f);
    CHECK(f.state == LINE_GAP_HOLD);
    CHECK(f.pure_corner_searching);
    CHECK(f.outer_omega_ref_rad_s > 0.0f);

    /* Opposite-side far-edge interference tick (0x01, pos=-7) must NOT flip pure_corner_dir */
    ms += 2U;
    GrayObservation opp_tick = gray_classify(0x01U, true, 0.0f);
    for (int i = 0; i < 4; ++i) {
        line_follow_update_heading(&f, opp_tick, c, ms, 0.002f, false, true, 0.0f);
        ms += 2U;
    }
    CHECK(f.state == LINE_GAP_HOLD);
    CHECK(f.pure_corner_searching);
    CHECK(f.pure_corner_dir == 1);
    CHECK(f.outer_omega_ref_rad_s > 0.0f);
}

int main(void)
{
    test_friction_helpers();
    test_traction_slew();
    test_profile_constants_and_pure_behavior();
    printf("PASS speed_profiles (profile=%d esc=%d line=%.0f a_lat=%.0f a_trac=%.0f checks=%u)\n",
           SPEED_PROFILE, ESC_ENABLED, LINE_FOLLOW_SPEED_CM_S,
           PROFILE_LAT_ACCEL_CM_S2, PROFILE_TRACTION_ACCEL_CM_S2, checks);
    return 0;
}
