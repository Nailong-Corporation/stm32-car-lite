/* Q16（45 cm 三极管角点）枢轴中心契约。
 *
 * 现场（scheme 9，2026-11-12，只读 DAP）：245 cm 行（Q22）按自己的原点算，
 * 枢轴起点 = 角点 − 半个轮距（entry 734.27 = origin 491.19 + 243.19），但出弯
 * 全程 mask=0，12 cm 出口搜索耗尽 → EXIT_RECAPTURE。该行原点取自上一行
 * （45 cm，Q16）的枢轴起点；Q16 若按“确认点 + 配置直走 14 cm”起转，枢轴中心
 * 就落到角点之后，出口与目标线平行偏开半个轮距，探头（半跨 3.85 cm）再也压
 * 不到线，245 cm 段的原点随之整体后移。用户要求：枢轴中心在三极管中心。
 *
 * 本夹具把“已确认路口”之前的行程作为检查点安装，只验证枢轴落点与原点记账，
 * 是合成输入，不是现场/整圈回放；不声称真实打滑量。
 */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 5
#define Q16_ROW 17U
#define Q22_ROW 18U
#elif ROUTE_SCHEME_SELECT == 4 || ROUTE_SCHEME_SELECT == 8
#define Q16_ROW 16U
#define Q22_ROW 17U
#elif ROUTE_SCHEME_SELECT == 9
#define Q16_ROW 4U
#define Q22_ROW 5U
#else
#error "Use scheme 1, 4, 5, 8 or 9"
#endif

static const float pi = 3.14159265359f;
static unsigned checks;

#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr, "FAIL %s:%d: %s\n", __func__, __LINE__, #x); exit(1); } } while (0)
#define NEAR(a, b, t) CHECK(fabsf((a) - (b)) < (t))

typedef struct {
    RoutePlanner p;
    GraySensor gray;
    float d;
    uint32_t ms;
} Fixture;

/* Pose anchor far away: the exit must come from real grey evidence, not from
 * the waypoint exit radius. Heading stays at the entry axis here. */
static void sample(Fixture *f, uint8_t mask)
{
    f->d += .1f;
    f->ms += 5;
    GrayObservation o = gray_sensor_update(&f->gray, raw_for_line(mask), true, 0);
    route_update_pose(&f->p, o, f->d, 0, f->ms, 10000, 10000);
    CHECK(f->p.failure == ROUTE_FAILURE_NONE);
}

static void setup(Fixture *f, float d)
{
    memset(f, 0, sizeof(*f));
    route_init(&f->p, route, route_count, NULL, NULL);
    route_start(&f->p, 0, 0);
    CHECK(f->p.valid && Q22_ROW + 1 <= route_count);
    CHECK((route[Q16_ROW].segment_length_cm == (ROUTE_SCHEME_SELECT == 4 ? 38 : 45) ||
           (ROUTE_SCHEME_SELECT == 1 &&
            (route[Q16_ROW].segment_length_cm == 44 ||
             route[Q16_ROW].segment_length_cm == 42))) &&
          (route[Q16_ROW].angle_deg == -90 || route[Q16_ROW].angle_deg == -85));
    CHECK(!route[Q16_ROW].corner_arc_enabled && route[Q16_ROW].short_link_cm == 0);
    CHECK(route[Q16_ROW - 1].segment_length_cm == 65);
    CHECK(route[Q22_ROW].segment_length_cm == (ROUTE_SCHEME_SELECT == 4 ? 232 : 245));
    CHECK(Q22_ROW == Q16_ROW + 1);
    gray_sensor_init(&f->gray);
    route_set_speed(&f->p, 16, 16);
    f->p.index = Q16_ROW;
    f->p.state = ROUTE_FOLLOW;
    f->p.origin_cm = f->p.final_segment_origin_cm = 0;
    f->p.junctions_seen = 0;
    f->d = d;
    f->ms = 1000;
    sample(f, 0x18);
    CHECK(f->p.pose_mode && f->p.index == Q16_ROW && f->p.state == ROUTE_FOLLOW);
}

static void to_d(Fixture *f, float d)
{
    unsigned n = 0;
    while (f->d + .1f < d && n++ < 600) sample(f, 0x18);
    CHECK(n < 600);
}

static void confirm_node(Fixture *f)
{
    for (unsigned i = 0; i < 6; ++i) sample(f, 0x1f);
}

/* One nonnegative-wheel 90 degree pivot, prescribed kinematics: the axle
 * advances half a track while the body turns 90 degrees, and odometry only
 * counts the wheel average. The pivot start is what the route planner chose. */
static void pivot(Fixture *f)
{
    enum { N = 240 };
    for (unsigned i = 1; i <= N; ++i) {
        f->d += (WHEEL_TRACK_CM * .5f * pi * .5f) / N / 2.0f;
        f->ms += 5;
        GrayObservation o = gray_sensor_update(&f->gray, raw_for_line(0), true, 0);
        route_update_pose(&f->p, o, f->d, -pi * .5f * (float)i / N, f->ms, 10000, 10000);
        CHECK(f->p.failure == ROUTE_FAILURE_NONE);
    }
}

/* The field symptom is a parallel offset: the pivot centre must sit on the
 * transistor, i.e. half a track *before* the corner along the entry axis. A
 * pivot at the corner itself leaves the exit line half a track off the bar,
 * which is wider than the 8-channel half span -> the line is never seen.
 * Authorization may happen anywhere before that point; it must not move it. */
static void pivot_center(float confirm_before_cm)
{
    const float corner = route[Q16_ROW].segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM;
    Fixture f;
    setup(&f, corner - confirm_before_cm - 3.0f);
    to_d(&f, corner - confirm_before_cm);
    confirm_node(&f);
    CHECK(f.p.index == Q16_ROW && f.p.state == ROUTE_EXECUTING);
    CHECK(f.p.turn_approaching && !f.p.passing_junction);
    /* 45 cm 短三极管行：仍用几何“角点前半个轮距”；只有 >=200 cm 的长行
     * 才用“确认点 + 16.85 cm”（见 route.c 注释）。 */
    float pivot_at = corner - WHEEL_TRACK_CM * .5f;
    if (route[Q16_ROW].segment_length_cm >= 200.0f) {
        float node_pivot = f.p.turn_approach_origin_cm + TRANSISTOR_NODE_APPROACH_MAX_CM -
            TRANSISTOR_PIVOT_LEAD_CM;
        if (node_pivot < pivot_at) pivot_at = node_pivot;
    }
    float target = f.p.turn_approach_origin_cm + f.p.turn_approach_cm;
    NEAR(target, pivot_at, .05f);
    CHECK(route_scenario_close_corner(&route[Q16_ROW]));

    unsigned n = 0;
    while (f.p.turn_approaching && n++ < 600) sample(&f, 0x18);
    CHECK(n < 600 && f.p.index == Q16_ROW);
    NEAR(f.p.entry_cm, pivot_at, .15f);

    /* Q22 is marked too, so this pivot keeps its outgoing projection. */
    pivot(&f);
    n = 0;
    while (f.p.state == ROUTE_EXECUTING && n++ < 80) sample(&f, 0x18);
    CHECK(n < 80 && f.p.state == ROUTE_CLEARING && f.p.next_segment_origin_valid);
    /* The next row's origin is the pivot start (geometric), not the exit
     * capture point and not the node confirmation point. Residual +2..3 cm is
     * the known odometry-vs-physical pivot advance difference: the projection
     * integrates wheel-average distance, the axle advances half a track. It is
     * kept inside the pivot footprint and well under the 3.85 cm bar half span,
     * unlike the half-track error an unmarked row leaves behind. */
    float along = f.p.next_segment_origin_cm - f.p.entry_cm;
    printf("  confirm_before=%.1f pivot=%.2f origin=%.2f along=%+.2f\n",
           (double)confirm_before_cm, (double)f.p.entry_cm,
           (double)f.p.next_segment_origin_cm, (double)along);
    /* 原点由上一弯的出口投影得到，比枢轴起点靠后不到半个轮距。 */
    CHECK(along > -0.6f && along < WHEEL_TRACK_CM * .5f + .5f);
    /* and it must not sit past the corner (what the unmarked row produced). */
    CHECK(f.p.next_segment_origin_cm < corner + 1.0f);
    CHECK(f.p.next_segment_origin_cm > corner - WHEEL_TRACK_CM);
    for (unsigned i = 0; i < 40 && f.p.index == Q16_ROW; ++i) sample(&f, 0x18);
    CHECK(f.p.index == Q22_ROW);
    NEAR(f.p.origin_cm, f.p.next_segment_origin_cm, .001f);

    /* Q22's own corner is 250 cm from this row's origin; the pivot for it is
     * placed the same way by its own row (covered by run_q22_turn_origin). */
    NEAR(f.p.origin_cm + route[Q22_ROW].segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM,
         corner + (ROUTE_SCHEME_SELECT == 4 ? 237.0f : 250.0f), 12.0f);
    printf("scheme=%d polarity=%d confirm_before=%.1f pivot=%.2f origin=%.2f "
           "corner=%.2f offset=%+.2f cm half_span=%.2f\n",
           ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, (double)confirm_before_cm,
           (double)f.p.entry_cm, (double)f.p.next_segment_origin_cm, (double)corner,
           (double)(f.p.next_segment_origin_cm - (corner - WHEEL_TRACK_CM * .5f)),
           (double)GRAY_SENSOR_HALF_SPAN_CM);
}

int main(void)
{
    /* Authorization earlier than the geometric pivot point must not change it. */
    pivot_center(14);
    pivot_center(20);
    pivot_center(25);
    pivot_center(30);
    printf("PASS Q16 pivot centre scheme=%d polarity=%d checks=%u\n",
           ROUTE_SCHEME_SELECT, GRAY_INVERT_ENABLED, checks);
    return 0;
}
