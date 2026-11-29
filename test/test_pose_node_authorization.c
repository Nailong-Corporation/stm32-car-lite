/* Positive distance arms the next confirmed grey node, never a turn. */
#include "route.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)
static uint32_t now;
static float distance;
static bool use_pose;
static void feed(RoutePlanner *p,uint8_t mask,float ds)
{
    distance+=ds;now+=5;
    /* A drifted pose must not veto a real grey node after the distance gate. */
    route_update_pose(p,gray_classify(mask,true,0),distance,0,now,
                      use_pose?80.0f:NAN,use_pose?90.0f:NAN);
}
static void setup(RoutePlanner *p,const RouteStep *s)
{
    route_init(p,s,s[0].action==STOP?1:2,NULL,NULL);route_start(p,0,0);p->repeat_count=1;
    route_set_speed(p,5,5);distance=0;now=0;
    CHECK(p->valid);
}
static void node(RoutePlanner *p)
{
    for(unsigned i=0;i<4;++i) feed(p,0x18,.06f);
    for(unsigned i=0;i<4;++i) feed(p,0x1f,.06f);
}
static void clear_node(RoutePlanner *p)
{
    for(unsigned i=0;i<45;++i) feed(p,0x18,.06f);
    CHECK(p->state==ROUTE_FOLLOW);
}
static void no_blind_turn(bool arc,float angle,uint8_t mask)
{
    /* Exact user row, including short_link_cm=0; only angle/arc vary. */
    RouteStep s[]={{ 50, 2, CUSTOM_TURN, 50, 20, angle, arc, 0.0f },
                   { 40, 3, STOP, 50, 20, 90, false, 0.0f }};
    RoutePlanner p;setup(&p,s);
    for(unsigned i=0;i<1000;++i) {
        distance+=.25f;now+=5;
        /* Exact pose crosses both the expected corner and distance fallback. */
        route_update_pose(&p,gray_classify(mask,true,0),distance,0,now,
                          use_pose?0:NAN,use_pose?110-distance:NAN);
        CHECK(p.state==ROUTE_FOLLOW);
        CHECK(p.junctions_seen==0 && p.index==0);
    }
    node(&p);
    CHECK(p.state==ROUTE_EXECUTING && !p.passing_junction);
    CHECK(p.junctions_seen==1);
}
static void distance_then_node(Action action,bool arc)
{
    RouteStep s[]={{ 50, 1, action, 50, 20, 90, arc, 0.0f },
                   { 40, 3, STOP, 50, 20, 0, false, 0.0f }};
    if(action==STOP) {s[0]=s[1];s[0].segment_length_cm=50;}
    RoutePlanner p;setup(&p,s);
    /* 2026-11-10：门禁按探头里程计，翻转点在 segment_length - ROUTE_GATE_LOOKAHEAD_CM。
     * 夹具用同一个常量表达，保持“刚过门禁才 ready”的原意。 */
    const float gate=50.0f-ROUTE_GATE_LOOKAHEAD_CM;
    CHECK(!route_target_ready(&p,gate-0.01f,true));
    CHECK(route_target_ready(&p,gate,false));
    /* Even enough counted nodes before 50 cm cannot authorize the action. */
    for(unsigned i=0;i<3;++i) {
        node(&p);
        CHECK(p.state==ROUTE_CLEARING && p.passing_junction);
        CHECK(p.junctions_seen==i+1 && p.index==0);
        clear_node(&p);
        CHECK(p.origin_cm==0);
    }
    distance=49.0f;
    for(unsigned i=0;i<100;++i) feed(&p,0x18,.1f);
    CHECK(p.state==ROUTE_FOLLOW && p.index==0 && p.junctions_seen==3);
    /* This node is well beyond the old waypoint, and count is irrelevant. */
    node(&p);
    CHECK(p.state==(action==STOP?ROUTE_FINISHED:ROUTE_EXECUTING));
    CHECK(!p.passing_junction && p.junctions_seen==4);
}
static void zero_distance_uses_count(void)
{
    RouteStep s[]={{ 0, 2, CUSTOM_TURN, 50, 20, 90, false, 0.0f },
                   { 40, 3, STOP, 50, 20, 0, false, 0.0f }};
    RoutePlanner p;setup(&p,s);
    node(&p);CHECK(p.state==ROUTE_CLEARING && p.passing_junction);
    clear_node(&p);node(&p);
    CHECK(p.state==ROUTE_EXECUTING && p.junctions_seen==2);
}
static void full_bar_without_center_history(void)
{
    /* 2026-11-13（方案 1 实车）：环岛出口后车体略偏，接近段只有偏边窄线，
     * |position|<=2 的中心记忆始终没建立；段末整排横杠必须仍能授权本行动作，
     * 否则会像现场一样直行出赛道（rejection=HISTORY）。 */
    RouteStep s[]={{ 50, 1, CUSTOM_TURN, 50, 20, -90, false, 9 },
                   { 40, 1, STOP, 50, 20, 0, false, 0.0f }};
    RoutePlanner p;setup(&p,s);
    for(unsigned i=0;i<120;++i) feed(&p,0x06,.2f); /* 偏边窄线 position=-4 */
    CHECK(p.state==ROUTE_FOLLOW && p.junctions_seen==0);
    CHECK(distance>=50.0f-ROUTE_GATE_LOOKAHEAD_CM);
    for(unsigned i=0;i<4;++i) feed(&p,0xff,.06f);
    CHECK(p.state==ROUTE_EXECUTING);
    CHECK(!p.passing_junction && p.junctions_seen==1);
}
static void entry_speed_gate(void)
{
    RouteStep s[]={{ 50, 2, CUSTOM_TURN, 50, 20, 90, false, 0.0f },
                   { 40, 3, STOP, 50, 20, 0, false, 0.0f }};
    RoutePlanner p;setup(&p,s);distance=60;route_set_speed(&p,60,60);
    node(&p);CHECK(p.state==ROUTE_BRAKING && p.junctions_seen==1);
    route_set_speed(&p,5,5);feed(&p,0x18,.06f);
    CHECK(p.state==ROUTE_EXECUTING && p.junctions_seen==1);
}
int main(void)
{
    for(unsigned pose=0;pose<2;++pose) {
        use_pose=pose==0;
        for(unsigned arc=0;arc<2;++arc) {
            no_blind_turn(arc!=0,90,0x18);
            no_blind_turn(arc!=0,-90,0);
            distance_then_node(CUSTOM_TURN,arc!=0);
        }
        no_blind_turn(false,62,0x18);
        no_blind_turn(false,122,0x18);
        distance_then_node(LEFT,false);
        distance_then_node(RIGHT,false);
        distance_then_node(HEXAGON,false);
        distance_then_node(STRAIGHT,false);
        distance_then_node(STOP,false);
        zero_distance_uses_count();entry_speed_gate();
        full_bar_without_center_history();
    }
    printf("PASS: distance AND confirmed grey node, pose and grey-only (%u checks)\n",checks);
    return 0;
}
