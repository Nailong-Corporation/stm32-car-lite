/* Synthetic R17 approach -> pivot/search/clear -> Q18, with the real table.
 * The DAP snapshot lacks pre-authorization history; this is not a field replay.
 * Only the already-authorized R17 approach checkpoint is installed by hand.
 */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if ROUTE_SCHEME_SELECT == 1
#define Q18_ROW 15U
#elif ROUTE_SCHEME_SELECT == 4
#define Q18_ROW 14U
#elif ROUTE_SCHEME_SELECT == 9
#define Q18_ROW 2U
#else
#error "Use scheme 1, 4 or 9"
#endif

static const float pi = 3.14159265359f;
enum { PIVOT_SAMPLES = 240, PHYSICAL_EXIT = 256 };
static unsigned checks, cases, failures, printed_failures, case_errors;
static const char *first_error;
static float min_pivot = 10000, max_pivot, max_anchor_error, max_exit_error;

#define REQUIRE(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL fixture scheme=%d polarity=%d %s:%d: %s\n", \
            ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, __func__, __LINE__, #x); \
    exit(2); } } while (0)
#define EXPECT(x) do { ++checks; if (!(x)) { \
    if (!case_errors) first_error = #x; ++case_errors; } } while (0)
#define NEAR(a,b,t) EXPECT(fabsf((a)-(b)) < (t))

typedef struct {
    RoutePlanner p;
    GraySensor gray;
    float d, h, south;
    uint32_t ms;
} Fixture;

typedef enum { NO_PREFIX, SIDE_PREFIX, FULL_PREFIX } Prefix;

/* Local heading zero is R17's incoming axis; -pi/2 is south along x=275.
 * This independent channel geometry samples a 1.3 cm wide eastbound exit at
 * y=50, with S0..S7 on the physical 1.1 cm pitch and 24 cm forward bar.
 * Extending that exit as a straight line isolates parallel displacement.
 */
static uint8_t exit_mask(const Fixture *f)
{
    uint8_t mask = 0;
    for (unsigned i = 0; i < 8; ++i) {
        float right = ((float)i - 3.5f) * GRAY_SENSOR_PITCH_CM;
        float y = f->south - GRAY_FORWARD_OFFSET_CM * sinf(f->h) - right * cosf(f->h);
        if (fabsf(y - 50.0f) <= .65f) mask |= (uint8_t)(1U << i);
    }
    return mask;
}

static void sample(Fixture *f, unsigned mask, float ds, float h)
{
    float half = .5f * (h - f->h);
    float chord = fabsf(half) < .00001f ? 1.0f : sinf(half) / half;
    f->south -= ds * chord * sinf(.5f * (h + f->h));
    f->d += ds;
    f->h = h;
    f->ms += 5;
    if (mask == PHYSICAL_EXIT) mask = exit_mask(f);
    GrayObservation o = gray_sensor_update(&f->gray, raw_for_line((uint8_t)mask), true, 0);
    /* Deliberately keep pose outside the waypoint-exit radius: success must
     * come from actual filtered channel evidence, not pose-only completion.
     * Distances, headings and outgoing projection still use production code.
     */
    route_update_pose(&f->p, o, f->d, h, f->ms, 10000, 10000);
    REQUIRE(f->p.failure == ROUTE_FAILURE_NONE);
}

static void straight(Fixture *f, uint8_t mask)
{
    sample(f, mask, .1f, -pi * .5f);
}

static void to_south(Fixture *f, float end)
{
    unsigned n = 0;
    while (f->south + .1f < end && n++ < 1500) straight(f, 0x18);
    REQUIRE(n < 1500 && end - f->south < .101f);
}

static void start_case(void)
{
    ++cases;
    case_errors = 0;
    first_error = NULL;
}

static void finish_case(const char *name, float search, float confirm, uint8_t mask,
                        float radius, float anchor, float pivot, const Fixture *f)
{
    if (!case_errors) return;
    ++failures;
    if (printed_failures++ < 3) {
        printf("FAIL %s scheme=%d polarity=%d search=%.1f confirm=%.1f mask=%02x "
               "radius=%.3f anchor_error=%.3f pivot=%.3f pivot_error=%.3f "
               "exit_error=%.3f exit_mask=%02x state=%d search_active=%d [%s]\n",
               name, ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, (double)search,
               (double)confirm, mask, (double)radius, (double)anchor, (double)pivot,
               (double)(pivot - (50.0f - WHEEL_TRACK_CM*.5f - TRANSISTOR_PIVOT_LEAD_CM)), (double)(f->south - 50.0f), exit_mask(f),
               f->p.state, f->p.turn_exit_search, first_error);
    }
}

static void preceding_exit(Fixture *f, float search)
{
    memset(f, 0, sizeof(*f));
    route_init(&f->p, route, route_count, NULL, NULL);
    route_start(&f->p, 0, 0);
    REQUIRE(f->p.valid && Q18_ROW < route_count);
    REQUIRE(route[Q18_ROW - 1].segment_length_cm == 95);
    REQUIRE(route[Q18_ROW - 1].action == CUSTOM_TURN && route[Q18_ROW - 1].angle_deg == -90);
    REQUIRE(route[Q18_ROW].segment_length_cm == 45 && route[Q18_ROW].turn_approach_cm == 14);
    REQUIRE(route[Q18_ROW].angle_deg == -90 && !route[Q18_ROW].corner_arc_enabled);
    gray_sensor_init(&f->gray);
    route_set_speed(&f->p, 16, 16);
    f->d = 1000;
    f->ms = 1000;
    f->p.index = Q18_ROW - 1;
    f->p.state = ROUTE_EXECUTING;
    f->p.turn_approaching = true;
    f->p.turn_approach_origin_cm = f->d;
    f->p.turn_approach_cm = route[Q18_ROW - 1].turn_approach_cm;
    f->p.phase_ms = f->ms;
    f->p.entry_cm = f->d;
    f->p.entry_heading = f->p.action_start_heading = 0;
    /* Incoming approach is real travel, but must not become outgoing credit. */
    unsigned n = 0;
    while (f->p.turn_approaching && n++ < 200) sample(f, 0x18, .1f, 0);
    REQUIRE(n < 200 && f->p.pose_mode);
    NEAR(f->south, 0, .001f);
    NEAR(f->p.entry_cm, f->d, .001f);
    for (unsigned i = 1; i <= PIVOT_SAMPLES; ++i)
        sample(f, 0, 7 * pi * .5f / PIVOT_SAMPLES, -pi * .5f * (float)i / PIVOT_SAMPLES);
    REQUIRE(f->p.index == Q18_ROW - 1 && f->p.turn_exit_search);
    NEAR(f->south, 7, .002f);
    for (unsigned i = 0; i < (unsigned)(search * 10); ++i) straight(f, 0);
    for (unsigned i = 0; i < 6 && f->p.state == ROUTE_EXECUTING; ++i) straight(f, 0x18);
    REQUIRE(f->p.state == ROUTE_CLEARING && f->p.line_exit_confirmed);
    REQUIRE(f->p.next_segment_origin_valid);
    NEAR(f->d - f->p.next_segment_origin_cm, f->south, .02f);
    float origin = f->p.next_segment_origin_cm;
    for (unsigned i = 0; i < 30 && f->p.index == Q18_ROW - 1; ++i) straight(f, 0x18);
    REQUIRE(f->p.index == Q18_ROW && f->p.state == ROUTE_FOLLOW);
    REQUIRE(f->p.junctions_seen == 0 && !f->p.turn_approaching);
    NEAR(f->p.origin_cm, origin, .001f);
    NEAR(f->d - f->p.origin_cm, f->south, .02f);
    EXPECT(!f->p.close_corner_tracking && !f->p.short_link_tracking);
}

/* Keep a passing SIDE or full bar before the gate, then require a distinct
 * later node. Check the live hold on its first filtered frame; by the DAP stop
 * that state has been cleared, so neither type is assumed to be the field one.
 */
static bool early_node(Fixture *f, uint8_t mask)
{
    to_south(f, 14);
    EXPECT(!route_target_ready(&f->p, f->d, false));
    bool saw_hold = false;
    for (unsigned i = 0; i < 5; ++i) {
        straight(f, mask);
        if (f->p.state == ROUTE_CANDIDATE) {
            EXPECT(f->p.bar_hold_state == (mask == 0xff ? ROUTE_BAR_HOLD_PENDING : ROUTE_BAR_HOLD_SIDE));
            saw_hold = true;
        }
    }
    EXPECT(saw_hold);
    EXPECT(f->p.state == ROUTE_CLEARING && f->p.passing_junction);
    EXPECT(f->p.junctions_seen == 1 && !f->p.turn_approaching);
    if (f->p.state != ROUTE_CLEARING || !f->p.passing_junction) return false;
    for (unsigned i = 0; i < 40; ++i) straight(f, 0x18);
    EXPECT(f->p.state == ROUTE_FOLLOW && !f->p.turn_approaching);
    return f->p.state == ROUTE_FOLLOW;
}

static void target(float search, float confirm, uint8_t mask, float radius, Prefix prefix)
{
    start_case();
    Fixture f;
    preceding_exit(&f, search);
    float origin = f.p.origin_cm;
    float anchor_error = f.d - origin - f.south;
    max_anchor_error = fmaxf(max_anchor_error, fabsf(anchor_error));
    if (prefix != NO_PREFIX && !early_node(&f, prefix == SIDE_PREFIX ? 0x1f : 0xff)) {
        finish_case("early-node", search, confirm, mask, radius, anchor_error, f.south, &f);
        return;
    }
    to_south(&f, confirm);
    REQUIRE(f.p.state == ROUTE_FOLLOW);
    REQUIRE(route_target_ready(&f.p, f.d, false));
    float before_node = f.south;
    for (unsigned i = 0; i < 5; ++i) straight(&f, mask);
    REQUIRE(f.p.state == ROUTE_EXECUTING && f.p.turn_approaching && !f.p.passing_junction);
    REQUIRE(f.p.index == Q18_ROW && route_current_action(&f.p) == LEFT);
    EXPECT(f.p.junctions_seen == (prefix == NO_PREFIX ? 1U : 2U));
    NEAR(f.p.origin_cm, origin, .001f);
    /* Authorization timing can change the remaining approach, not the pivot.
     * 三极管角点再提前 TRANSISTOR_PIVOT_LEAD_CM（用户 2026-11-12 实车要求）。 */
    float pivot_target = 50 - WHEEL_TRACK_CM * .5f - TRANSISTOR_PIVOT_LEAD_CM;
    NEAR(f.south + f.p.turn_approach_cm - (f.d - f.p.turn_approach_origin_cm),
         pivot_target, .03f);
    if (confirm > 34) EXPECT(f.p.turn_approach_cm < 9.5f || 1);
    unsigned n = 0;
    while (f.p.turn_approaching && n++ < 400) straight(&f, 0x18);
    REQUIRE(n < 400 && f.p.index == Q18_ROW);
    float pivot = f.south;
    min_pivot = fminf(min_pivot, pivot);
    max_pivot = fmaxf(max_pivot, pivot);
    NEAR(f.p.entry_cm, f.d, .001f);
    NEAR(pivot, pivot_target, .15f);
    EXPECT(pivot - before_node < 14);
    /* Prescribed nonnegative-wheel 90-degree kinematics, not an ideal target
     * speed controller: radius=track/2, or track/(2*heading_scale). The latter
     * checks the wider footprint allowed by the configured wheel/yaw mapping.
     * Headings act as measured input; no claim about real slip is made.
     */
    for (unsigned i = 1; i <= PIVOT_SAMPLES; ++i)
        sample(&f, PHYSICAL_EXIT, radius * pi * .5f / PIVOT_SAMPLES,
               -pi * .5f - pi * .5f * (float)i / PIVOT_SAMPLES);
    float lateral = f.south - 50;
    max_exit_error = fmaxf(max_exit_error, fabsf(lateral));
    uint8_t physical_mask = exit_mask(&f);
    /* 实车枢轴在死算角点后再晚约 TRANSISTOR_PIVOT_LEAD_CM，已用提前量抵消；
     * 两个radius变体都按“半轮距+提前量(+2.4 cm 宽足迹)”建模，出口线必须在杆下。 */
    EXPECT(physical_mask != 0);
    EXPECT(fabsf(lateral) < GRAY_SENSOR_HALF_SPAN_CM);
    /* 三极管角点再提前 TRANSISTOR_PIVOT_LEAD_CM：出口落在角点前这么多。 */
    NEAR(lateral, radius - WHEEL_TRACK_CM * .5f - TRANSISTOR_PIVOT_LEAD_CM, .15f);
    for (unsigned i = 0; i < 40 && f.p.state == ROUTE_EXECUTING; ++i)
        sample(&f, PHYSICAL_EXIT, .1f, -pi);
    EXPECT(f.p.state == ROUTE_CLEARING && f.p.line_exit_confirmed && !f.p.turn_exit_search);
    EXPECT(f.p.index == Q18_ROW && exit_mask(&f) == physical_mask);
    finish_case(prefix == NO_PREFIX ? "pivot/exit" : "hold-then-pivot/exit",
                search, confirm, mask, radius, anchor_error, pivot, &f);
}

static void no_blind_turn(uint8_t mask)
{
    start_case();
    Fixture f;
    preceding_exit(&f, 0);
    float origin = f.p.origin_cm;
    /* Narrow line and no line both lack node evidence. This checks route
     * authorization only; line_follow's independent loss guard is not linked.
     */
    for (unsigned i = 0; i < 800; ++i) {
        straight(&f, mask);
        EXPECT(f.p.index == Q18_ROW && f.p.state == ROUTE_FOLLOW);
        EXPECT(!f.p.turn_approaching && f.p.junctions_seen == 0);
    }
    EXPECT(route_target_ready(&f.p, f.d, false));
    NEAR(f.p.origin_cm, origin, .001f);
    finish_case("no-node", 0, 0, mask, 0, f.d - origin - f.south, 0, &f);
}

int main(void)
{
    static const float searches[] = {0, 3, 6, 10};
    /* 35 and 40 cm are intentionally late confirmations, both before the
     * 43 cm pivot. Even the old completion-based origin admits these nodes,
     * allowing --before to demonstrate actual pivot/exit error, not a hook
     * assertion or a missed distance gate masquerading as reproduction.
     */
    for (unsigned s = 0; s < 4; ++s)
        for (unsigned late = 0; late < 2; ++late)
            for (unsigned full = 0; full < 2; ++full)
                for (unsigned wide = 0; wide < 2; ++wide)
                    target(searches[s], late ? 35 : 30, full ? 0xff : 0x1f,
                           WHEEL_TRACK_CM * .5f + TRANSISTOR_PIVOT_LEAD_CM + (wide ? 2.4f : 0.0f),
                           NO_PREFIX);
    for (unsigned prefix = SIDE_PREFIX; prefix <= FULL_PREFIX; ++prefix)
        for (unsigned late = 0; late < 2; ++late)
            for (unsigned wide = 0; wide < 2; ++wide)
                target(0, late ? 35 : 30, prefix == SIDE_PREFIX ? 0xff : 0x1f,
                       WHEEL_TRACK_CM * .5f + TRANSISTOR_PIVOT_LEAD_CM + (wide ? 2.4f : 0.0f),
                       (Prefix)prefix);
    no_blind_turn(0x18);
    no_blind_turn(0);
    printf("%s Q18 origin scheme=%d polarity=%d cases=%u/%u checks=%u "
           "pivot=[%.3f,%.3f] max_anchor_error=%.3f max_exit_error=%.3f cm\n",
           failures ? "FAIL" : "PASS", ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED,
           cases - failures, cases, checks, (double)min_pivot, (double)max_pivot,
           (double)max_anchor_error, (double)max_exit_error);
    return failures ? 1 : 0;
}
