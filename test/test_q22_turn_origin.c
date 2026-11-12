/* Synthetic Q16 approach/pivot/search/clear -> Q22, with the real route table.
 * Not a DAP replay: scheme 9 was read at index 6 (35/40 cm short link), after
 * TURN_LIMIT recovery then EXIT_LOST; no pre-245-cm authorization history exists.
 * Only the preceding, already-authorized approach checkpoint is installed.
 */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if ROUTE_SCHEME_SELECT == 4 || ROUTE_SCHEME_SELECT == 8
#define Q22_ROW 17U
#elif ROUTE_SCHEME_SELECT == 9
#define Q22_ROW 5U
#else
#error "Use scheme 4, 8 or 9"
#endif

static const float pi = 3.14159265359f;
enum { PIVOT_SAMPLES = 240, PHYSICAL_EXIT = 256 };
static unsigned checks, cases, failures, case_errors, first_hits, next_hits;
static unsigned physical_exits, short_handoffs, blind_exit_checks;
static const char *first_error;
static float min_pivot = 10000, max_pivot, max_anchor_error;

#define REQUIRE(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL fixture scheme=%d polarity=%d %s:%d: %s\n", \
            ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, __func__, __LINE__, #x); \
    exit(2); } } while (0)
#define EXPECT(x) do { ++checks; if (!(x)) { \
    if (!case_errors) first_error = #x; ++case_errors; } } while (0)
#define NEAR(a,b,t) EXPECT(fabs((double)(a)-(double)(b)) < (t))

typedef struct {
    RoutePlanner p;
    GraySensor gray;
    /* Accumulate ground-truth path in double: repeatedly adding 0.1f to a
     * float around 1000 cm otherwise creates ~0.06 cm of fictitious drift. */
    double d;
    float h, west;
    uint32_t ms;
    bool tracked_preceding_pivot, near_waypoint;
    uint8_t last_physical_mask;
    GrayObservation observation;
} Fixture;

/* Independent 8-channel geometry: the outgoing line is west=250 cm, width
 * 1.3 cm. At h=-pi/2 the axle runs west; after Q22's left pivot h=-pi.
 * The straight exit isolates parallel displacement, rather than injecting a
 * centered mask at the desired angle. S0..S7 have the actual front24/pitch1.1.
 */
static uint8_t exit_mask(const Fixture *f)
{
    uint8_t mask = 0;
    for (unsigned i = 0; i < 8; ++i) {
        float right = ((float)i - 3.5f) * GRAY_SENSOR_PITCH_CM;
        float west = f->west - GRAY_FORWARD_OFFSET_CM * sinf(f->h) - right * cosf(f->h);
        if (fabsf(west - 250.0f) <= .65f) mask |= (uint8_t)(1U << i);
    }
    return mask;
}

static void sample(Fixture *f, unsigned mask, float ds, float h)
{
    float half = .5f * (h - f->h);
    float chord = fabsf(half) < .00001f ? 1.0f : sinf(half) / half;
    f->west -= ds * chord * sinf(.5f * (h + f->h));
    f->d += ds;
    f->h = h;
    f->ms += 5;
    if (mask == PHYSICAL_EXIT) {
        mask = exit_mask(f);
        f->last_physical_mask = (uint8_t)mask;
    }
    f->observation = gray_sensor_update(&f->gray, raw_for_line((uint8_t)mask), true, 0);
    /* Keep pose far from any exit waypoint during the positive trajectories.
     * The negative test deliberately places it at Q22 to test pose-only exit.
     */
    float x = f->near_waypoint ? f->p.waypoint_x_cm[Q22_ROW] : 10000;
    float y = f->near_waypoint ? f->p.waypoint_y_cm[Q22_ROW] : 10000;
    route_update_pose(&f->p, f->observation, f->d, h, f->ms, x, y);
    REQUIRE(f->p.failure == ROUTE_FAILURE_NONE);
}

static void straight(Fixture *f, uint8_t mask)
{
    sample(f, mask, .1f, -pi * .5f);
}

static void to_west(Fixture *f, float end)
{
    unsigned n = 0;
    while (f->west + .1f < end && n++ < 3000) straight(f, 0x18);
    REQUIRE(n < 3000 && fabsf(end - f->west) < .101f);
}

static void preceding_exit(Fixture *f, float search)
{
    memset(f, 0, sizeof(*f));
    route_init(&f->p, route, route_count, NULL, NULL);
    route_start(&f->p, 0, 0);
    REQUIRE(f->p.valid && Q22_ROW + 1 < route_count);
    REQUIRE(route[Q22_ROW].action == CUSTOM_TURN && route[Q22_ROW].angle_deg == -90);
    REQUIRE(route[Q22_ROW].segment_length_cm == 245 && !route[Q22_ROW].corner_arc_enabled);
        REQUIRE(route[Q22_ROW].short_link_cm == 0);
        REQUIRE(GRAY_FORWARD_OFFSET_CM == 24 && GRAY_SENSOR_PITCH_CM == 1.1f && WHEEL_TRACK_CM == 14);
    REQUIRE(route[Q22_ROW].cruise_speed == 160 && route[Q22_ROW].turn_approach_cm == 14);
    REQUIRE(route[Q22_ROW - 1].segment_length_cm == 45);
    REQUIRE(route[Q22_ROW - 1].action == CUSTOM_TURN && route[Q22_ROW - 1].angle_deg == -90);
    REQUIRE(route[Q22_ROW - 1].turn_approach_cm == 14);
    REQUIRE(route[Q22_ROW - 2].segment_length_cm == 65);
#if ROUTE_SCHEME_SELECT == 8
    /* Current scheme 8 skips the inner four-step detour: preserve its real
     * count=9 and ordinary 95 cm successor, rather than editing a test table. */
    REQUIRE(route[Q22_ROW].junction_count == 9);
    REQUIRE(route[Q22_ROW + 1].segment_length_cm == 95);
    REQUIRE(route[Q22_ROW + 1].short_link_cm == 0);
#else
    REQUIRE(route[Q22_ROW].junction_count == 6);
    REQUIRE(route[Q22_ROW + 1].segment_length_cm == 35);
    REQUIRE(route[Q22_ROW + 1].short_link_cm == 40);
#endif
    gray_sensor_init(&f->gray);
    route_set_speed(&f->p, 16, 16);
    f->d = 1000;
    f->ms = 1000;
    f->p.index = Q22_ROW - 1;
    f->p.state = ROUTE_EXECUTING;
    f->p.turn_approaching = true;
    f->p.turn_approach_origin_cm = f->d;
    f->p.turn_approach_cm = route[Q22_ROW - 1].turn_approach_cm;
    f->p.entry_cm = f->d;
    f->p.phase_ms = f->ms;
    f->p.entry_heading = f->p.action_start_heading = 0;
    float approach_start = f->d;
    unsigned n = 0;
    while (f->p.turn_approaching && n++ < 200) sample(f, 0x18, .1f, 0);
    REQUIRE(n < 200 && f->p.pose_mode);
    NEAR(f->d - approach_start, 14, .11f);
    NEAR(f->west, 0, .001f); /* Incoming 14 cm must never become outgoing credit. */
    f->tracked_preceding_pivot = f->p.close_corner_tracking;
    /* Do not assert the hook here: --before must reach the actual missed node. */
    for (unsigned i = 1; i <= PIVOT_SAMPLES; ++i)
        sample(f, 0, 7 * pi * .5f / PIVOT_SAMPLES, -pi * .5f * (float)i / PIVOT_SAMPLES);
    REQUIRE(f->p.index == Q22_ROW - 1 && f->p.turn_exit_search);
    NEAR(f->west, 7, .002f);
    for (unsigned i = 0; i < (unsigned)(search * 10); ++i) straight(f, 0);
    for (unsigned i = 0; i < 6 && f->p.state == ROUTE_EXECUTING; ++i) straight(f, 0x18);
    REQUIRE(f->p.state == ROUTE_CLEARING && f->p.line_exit_confirmed);
    REQUIRE(f->p.next_segment_origin_valid);
    float origin = f->p.next_segment_origin_cm;
    for (unsigned i = 0; i < 30 && f->p.index == Q22_ROW - 1; ++i) straight(f, 0x18);
    REQUIRE(f->p.index == Q22_ROW && f->p.state == ROUTE_FOLLOW);
    REQUIRE(f->p.junctions_seen == 0);
    NEAR(f->p.origin_cm, origin, .001f);
}

static bool node(Fixture *f, uint8_t mask)
{
    for (unsigned i = 0; i < 5; ++i) straight(f, mask);
    return f->p.state == ROUTE_EXECUTING && f->p.turn_approaching && !f->p.passing_junction;
}

static bool authorize(Fixture *f, float search, float corner, uint8_t mask)
{
    preceding_exit(f, search);
    float origin = f->p.origin_cm;
    float anchor_error = f->d - origin - f->west;
    max_anchor_error = fmaxf(max_anchor_error, fabsf(anchor_error));
    to_west(f, 200);
    EXPECT(!route_target_ready(&f->p, f->d, false));
    /* A satisfied count must not override the positive-distance gate. */
    RoutePlanner counted = f->p;
    counted.junctions_seen = route[Q22_ROW].junction_count;
    EXPECT(!route_target_ready(&counted, f->d, false));
    EXPECT(!node(f, mask));
    REQUIRE(f->p.state == ROUTE_CLEARING && f->p.passing_junction);
    EXPECT(f->p.index == Q22_ROW && f->p.junctions_seen == 1);
    /* 门禁位置随“上一行枢轴提前量”的记账平移，按实际门禁驱动而不是写死里程。 */
    to_west(f, corner);
    unsigned gate_guard = 0;
    while (!route_target_ready(&f->p, f->d, false) && gate_guard++ < 400) straight(f, 0x18);
    REQUIRE(f->p.state == ROUTE_FOLLOW);
    bool ready = route_target_ready(&f->p, f->d, false);
    REQUIRE(ready);
    bool first = node(f, mask);
    if (first) ++first_hits;
    printf("NODE scheme=%d polarity=%d row=%u search=%.1f corner=%.1f mask=%02x "
           "anchor_error=%.3f first_gate=%d first_execute=%d first_state=%d first_count=%u",
           ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, Q22_ROW, (double)search,
           (double)corner, mask, (double)anchor_error, ready, first, f->p.state, f->p.junctions_seen);
    if (!first) {
        REQUIRE(f->p.state == ROUTE_CLEARING && f->p.passing_junction);
        to_west(f, 255);
        REQUIRE(f->p.state == ROUTE_FOLLOW);
        bool next = node(f, mask);
        if (next) ++next_hits;
        printf(" next_node=255 next_execute=%d next_state=%d next_count=%u\n",
               next, f->p.state, f->p.junctions_seen);
        EXPECT(first); /* Baseline fails only after printing both node outcomes. */
        return false;
    }
    puts(" next_node=not_needed");
    EXPECT(ready && f->tracked_preceding_pivot);
    /* 上一行（Q16，45 cm）用了三极管提前量，原点已加回，故锚点差 = -lead。 */
    NEAR(anchor_error, -TRANSISTOR_PIVOT_LEAD_CM, .04f);
    NEAR(f->p.origin_cm, origin, .001f);
    EXPECT(f->p.index == Q22_ROW && f->p.junctions_seen == 2);
    EXPECT(route_current_action(&f->p) == LEFT);
    /* Gate and pivot share the same projection-based origin, independent of
     * node mask or when the preceding turn finally found its exit. */
    /* 三极管角点提前 TRANSISTOR_PIVOT_LEAD_CM 起转；本夹具的上一行枢轴是手工
     * 安装的检查点、没有随提前量移动，所以 anchor 加回的提前量与它相抵，
     * 枢轴落点仍是“表内角点 − 半个轮距”。 */
    float pivot_target = f->west + f->p.turn_approach_cm -
        (f->d - f->p.turn_approach_origin_cm);
    EXPECT(pivot_target <= 250 - WHEEL_TRACK_CM * .5f + .05f);
    EXPECT(pivot_target >= 250 - WHEEL_TRACK_CM * .5f - TRANSISTOR_NODE_APPROACH_MAX_CM);
    unsigned n = 0;
    while (f->p.turn_approaching && n++ < 300) straight(f, 0x18);
    REQUIRE(n < 300 && f->p.index == Q22_ROW);
    min_pivot = fminf(min_pivot, f->west);
    max_pivot = fmaxf(max_pivot, f->west);
    EXPECT(f->west <= 250 - WHEEL_TRACK_CM * .5f + .2f);
    NEAR(f->p.entry_cm, f->d, .001f);
    EXPECT(f->p.short_link_tracking == (route[Q22_ROW + 1].short_link_cm > 0));
    EXPECT(!f->p.short_link_active); /* Q22 itself is not the following link. */
    return true;
}

static void physical_exit(Fixture *f)
{
    bool link = route[Q22_ROW + 1].short_link_cm > 0;
    float pivot = f->west;
    unsigned i;
    for (i = 1; i <= PIVOT_SAMPLES; ++i) {
        sample(f, PHYSICAL_EXIT, 7 * pi * .5f / PIVOT_SAMPLES,
               -pi * .5f - pi * .5f * (float)i / PIVOT_SAMPLES);
        if (f->p.index != Q22_ROW) break;
    }
    /* A short-link handoff can occur a few samples before full angle; retain
     * the actual measured handoff pose instead of commanding the next pivot. */
    for (unsigned n = 0; n < 30 && f->p.index == Q22_ROW && f->p.state == ROUTE_EXECUTING; ++n)
        sample(f, PHYSICAL_EXIT, .1f, -pi);
    EXPECT(f->last_physical_mask != 0 && route_is_narrow_line(f->observation));
    EXPECT(fabsf(f->observation.position) <= JUNCTION_SHORT_LINK_EXIT_POSITION_LIMIT);
    EXPECT(f->west >= 240.0f);
    if (link) {
        EXPECT(f->p.index == Q22_ROW + 1 && f->p.state == ROUTE_EXECUTING);
        EXPECT(f->p.short_link_active && f->p.short_link_tracking && f->p.turn_approaching);
        EXPECT(f->p.junctions_seen == 0);
        EXPECT(fabsf(f->h + pi) < .30f); /* Production short-link heading bound. */
        float remaining = f->p.turn_approach_cm - (f->d - f->p.turn_approach_origin_cm);
        EXPECT(remaining >= 1 && remaining < 40 - 7);
        NEAR(f->p.short_link_pivot_lead_cm, 7, .15f);
        if (f->p.index == Q22_ROW + 1 && f->p.short_link_active) ++short_handoffs;
    } else {
        EXPECT(f->p.index == Q22_ROW && f->p.state == ROUTE_CLEARING);
        EXPECT(f->p.line_exit_confirmed && !f->p.turn_exit_search);
    }
    if (f->last_physical_mask && route_is_narrow_line(f->observation) &&
            fabsf(f->west - 250) < .2f &&
            ((link && f->p.index == Q22_ROW + 1 && f->p.short_link_active) ||
             (!link && f->p.index == Q22_ROW && f->p.state == ROUTE_CLEARING))) ++physical_exits;
    printf("EXIT scheme=%d polarity=%d pivot=%.3f west=%.3f mask=%02x "
           "filtered=%02x index=%zu state=%d short_active=%d approaching=%d\n",
           ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, (double)pivot, (double)f->west,
           f->last_physical_mask, f->observation.line_mask, f->p.index, f->p.state,
           f->p.short_link_active, f->p.turn_approaching);
}

static void no_blind_short_handoff(const Fixture *pivot)
{
    if (route[Q22_ROW + 1].short_link_cm == 0) return;
    for (unsigned pose = 0; pose < 2; ++pose) {
        Fixture f = *pivot;
        f.near_waypoint = pose != 0;
        for (unsigned i = 1; i <= PIVOT_SAMPLES; ++i)
            sample(&f, 0, 7 * pi * .5f / PIVOT_SAMPLES,
                   -pi * .5f - pi * .5f * (float)i / PIVOT_SAMPLES);
        for (unsigned i = 0; i < 5; ++i) sample(&f, 0, .1f, -pi);
        EXPECT(f.p.index == Q22_ROW && f.p.state == ROUTE_EXECUTING);
        EXPECT(f.p.turn_exit_search && f.p.short_link_tracking && !f.p.short_link_active);
        EXPECT(!f.p.line_exit_confirmed && f.p.exit_count == 0);
        ++blind_exit_checks;
    }
}

int main(void)
{
    static const float searches[] = {0, 3, 6, 10};
    puts("SYNTHETIC: preceding authorized 14cm approach, radius7 left pivot/search/clear; not DAP replay");
    for (unsigned s = 0; s < 4; ++s)
        for (unsigned late = 0; late < 2; ++late)
            for (unsigned full = 0; full < 2; ++full) {
                Fixture f;
                ++cases;
                case_errors = 0;
                first_error = NULL;
                if (authorize(&f, searches[s], late ? 226 : 222.4f, full ? 0xff : 0x1f)) {
                    no_blind_short_handoff(&f);
                    physical_exit(&f);
                }
                if (case_errors) {
                    ++failures;
                    printf("FAIL case search=%.1f corner=%.1f mask=%02x errors=%u [%s]\n",
                           (double)searches[s], (double)(late ? 226 : 222.4f),
                           full ? 0xff : 0x1f, case_errors, first_error);
                }
            }
    printf("%s Q22 scheme=%d polarity=%d cases=%u/%u checks=%u first_execute=%u "
           "next255_execute=%u physical_exits=%u short_handoffs=%u blind_exit_checks=%u "
           "pivot=[%.3f,%.3f] max_anchor_error=%.3f cm\n",
           failures ? "FAIL" : "PASS", ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED,
           cases - failures, cases, checks, first_hits, next_hits, physical_exits,
           short_handoffs, blind_exit_checks, (double)min_pivot, (double)max_pivot,
           (double)max_anchor_error);
    return failures ? 1 : 0;
}
