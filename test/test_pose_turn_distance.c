/* Grey-node authorization plus configured custom-turn exit-angle regression. */
#include "route.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)

static void feed(RoutePlanner *p,float *d,uint32_t *now,float x,float y,float h,uint8_t m)
{
    *d+=0.6f;*now+=5;
    route_update_pose(p,gray_classify(m,true,0),*d,h,*now,x,y);
}

/* A narrow straight line cannot authorize a turn even past the pose corner. */
static void test_pose_waits_for_grey_node(void)
{
    for(unsigned arc=0;arc<2;++arc) {
        RouteStep s[]={{ 50, 2, CUSTOM_TURN, 50, 20, 90, arc!=0, 0.0f },
                       { 40, 3, STOP, 50, 20, 0, false, 0.0f }};
        RoutePlanner p;route_init(&p,s,2,NULL,NULL);route_start(&p,0,0);
        CHECK(p.valid);route_set_speed(&p,10,10);
        float d=0;uint32_t now=0;
        for(unsigned i=0;i<500;++i) {
            feed(&p,&d,&now,0,110-d,0,0x18);
            CHECK(p.state==ROUTE_FOLLOW && p.junctions_seen==0);
        }
    }
}

/* Preserve the configured-angle exit after a real grey node authorizes entry. */
static float executed_turn_angle(float angle,float sign,uint8_t pivot_mask)
{
    RouteStep s[]={{ 62.0f, 5, CUSTOM_TURN, 50.0f, 20.0f, angle, false, 0.0f },
                   { 210.0f, 2, CUSTOM_TURN, 50.0f, 20.0f, angle, false, 0.0f },
                   { 80.0f, 3, STOP, 50.0f, 20.0f, 60.0f, false, 0.0f }};
    RoutePlanner p;route_init(&p,s,3,NULL,NULL);p.repeat_count=1;route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,10,10);
    float d=0.0f;uint32_t now=0;float h=0.0f;float exit_angle=-1.0f;
    for(unsigned i=0;i<6000;++i) {
        /* A pivot rotates about the axle: hold the axle while pivoting. */
        if(p.state!=ROUTE_EXECUTING || p.turn_approaching) d+=0.6f;
        now+=5;
        RouteState before=p.state;
        uint8_t m=p.state==ROUTE_EXECUTING?pivot_mask:
            (d>=66.0f && d<69.0f?0x1f:0x18);
        route_update_pose(&p,gray_classify(m,true,0),d,h,now,0.0f,110.0f-d);
        if(before==ROUTE_EXECUTING && p.state==ROUTE_CLEARING) {
            exit_angle=fabsf(h-p.entry_heading);
            break;
        }
        if(p.state==ROUTE_EXECUTING) {
            float target=fabsf(route_turn_target_rad(&p));
            if(fabsf(h)<target) h+=sign*(1.57f/1000.0f)*5.0f;  /* ~90 deg/s */
        }
    }
    CHECK(exit_angle>0.0f);
    return exit_angle;
}

static void test_custom_turn_reaches_configured_angle(void)
{
    for(int i=0;i<2;++i) {
        float deg=(float[]){62.0f,122.0f}[i];
        float got=executed_turn_angle(deg,1.0f,0);
        float want=deg*0.0174532925f;
        CHECK(got>=want-0.02f && got<=want+0.05f);
    }
    /* Same contract with a visible centred line during the pivot (no early
     * capture hand-off for non-90 deg custom angles). */
    float with_line=executed_turn_angle(62.0f,1.0f,0x18);
    CHECK(with_line>=62.0f*0.0174532925f-0.02f && with_line<=62.0f*0.0174532925f+0.05f);
    /* Mirrored (left) direction must reach the same magnitude. */
    float left=executed_turn_angle(-62.0f,-1.0f,0);
    CHECK(left>=62.0f*0.0174532925f-0.02f);
}

/* The row holds the total approach, including coast during entry braking. */
static void check_pivot_approach(float approach,float angle,bool braking)
{
    RouteStep s[]={{ 50, 2, CUSTOM_TURN, 50, 20, angle, false, approach },
                   { 40, 3, STOP, 50, 20, 0, false, 0 }};
    RoutePlanner p;route_init(&p,s,2,NULL,NULL);route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,braking?40:10,braking?40:10);
    float d=0,confirmed=-1.0f;uint32_t now=0;bool saw_braking=false;
    for(unsigned i=0;i<1000;++i) {
        uint8_t m=(d>=50.0f && d<53.0f)?0x1f:0x18;
        d+=0.1f;now+=5;
        RouteState before=p.state;
        route_update_pose(&p,gray_classify(m,true,0),d,0.0f,now,0.0f,110.0f-d);
        if(before==ROUTE_CANDIDATE &&
           (p.state==ROUTE_EXECUTING || p.state==ROUTE_BRAKING)) confirmed=d;
        if(p.state==ROUTE_BRAKING) {
            saw_braking=true;
            if(d-confirmed>=1.0f) route_set_speed(&p,10,10);
        }
        if(p.state==ROUTE_EXECUTING) {
            CHECK(confirmed>=0.0f);
            CHECK(fabsf(p.turn_approach_origin_cm-confirmed)<0.001f);
            if(p.turn_approaching) CHECK(d-confirmed<approach+0.11f);
            else {
                CHECK(d-confirmed>=approach-0.001f);
                CHECK(d-confirmed<approach+0.11f);
                CHECK(saw_braking==braking);
                return;
            }
        }
    }
    CHECK(false);
}

static void test_configured_pivot_approach(void)
{
    for(unsigned left=0;left<2;++left)
        for(unsigned braking=0;braking<2;++braking) {
            check_pivot_approach(4.0f,left?-90.0f:90.0f,braking!=0);
            check_pivot_approach(6.0f,left?-90.0f:90.0f,braking!=0);
            check_pivot_approach(14.0f,left?-110.0f:110.0f,braking!=0);
        }
}

/* 探头到达角点时，轮轴仍在角点之前。 */
static bool corner_node_authorizes(float node_before_gate_cm)
{
    RouteStep s[]={{ 105, 2, CUSTOM_TURN, 50, 20, 90, false, 0 },
                   { 40, 3, STOP, 50, 20, 0, false, 0 }};
    RoutePlanner p;route_init(&p,s,2,NULL,NULL);route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,10,10);
    float d=0;uint32_t now=0;
    float node_at=105.0f-node_before_gate_cm;
    for(unsigned i=0;i<600;++i) {
        uint8_t m=(d>=node_at && d<node_at+2.5f)?0x1f:0x18;
        d+=0.5f;now+=5;
        route_update_pose(&p,gray_classify(m,true,0),d,0.0f,now,0.0f,110.0f-d);
        if(p.state==ROUTE_EXECUTING && !p.turn_approaching) return true;
    }
    return false;
}

/* 校验前置探头对动作门禁的影响。 */
static bool corner_node_authorizes_at(float node_start_cm,float segment_cm)
{
    RouteStep s[]={{ segment_cm, 2, CUSTOM_TURN, 50, 20, 90, false, 0 },
                   { 40, 3, STOP, 50, 20, 0, false, 0 }};
    RoutePlanner p;route_init(&p,s,2,NULL,NULL);route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,10,10);
    float d=0;uint32_t now=0;                    /* 0.14 cm ≈ 5 ms × 28 cm/s */
    for(unsigned i=0;i<2000;++i) {
        uint8_t m=(d>=node_start_cm && d<node_start_cm+2.5f)?0x1f:0x18;
        d+=0.14f;now+=5;
        route_update_pose(&p,gray_classify(m,true,0),d,0.0f,now,0.0f,110.0f-d);
        if(p.state==ROUTE_EXECUTING && !p.turn_approaching) return true;
    }
    return false;
}

static void test_corner_node_authorizes_before_probe_gate(void)
{
    CHECK(corner_node_authorizes(1.0f)); /* 角点落在探头门禁之后：授权 */
    /* 检查前瞻范围内的角点授权。 */
    CHECK(corner_node_authorizes_at(109.2f,135.0f));
    /* 前瞻加长不等于放宽距离：比门禁再早 20 cm 的角点仍只能计数 */
    CHECK(!corner_node_authorizes_at(85.0f,135.0f));
    /* 段落前 40 cm 的节点绝对不能授权 */
    CHECK(!corner_node_authorizes(40.0f));
}

static void test_corner_node_authorizes_at_bar(void)
{
    test_corner_node_authorizes_before_probe_gate();
}

int main(void)
{
    test_pose_waits_for_grey_node();
    test_custom_turn_reaches_configured_angle();
    test_configured_pivot_approach();
    test_corner_node_authorizes_at_bar();
    printf("pose_turn_distance: %u checks passed\n",checks);
    return 0;
}
