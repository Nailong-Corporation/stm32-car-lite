/* Real-table configuration and synthetic node authorization; no field replay. */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifndef ROUTE_SCHEME_SELECT
#error "The runner must select the fixture scheme explicitly"
#endif
static unsigned checks;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL scheme=%d %s:%d: %s\n",ROUTE_SCHEME_SELECT,__func__,__LINE__,#x); \
    exit(1); } } while(0)
#define NEAR(a,b) CHECK(fabsf((a)-(b))<.002f)

static void hook_scope(void)
{
    size_t r17=route_count;
#if ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 5
    r17=14;
#elif ROUTE_SCHEME_SELECT == 4 || ROUTE_SCHEME_SELECT == 8
    r17=13;
#elif ROUTE_SCHEME_SELECT == 9
    r17=1;
#endif
    size_t q22=route_count;
#if ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 5
    q22=18;
#elif ROUTE_SCHEME_SELECT == 4 || ROUTE_SCHEME_SELECT == 8
    q22=17;
#elif ROUTE_SCHEME_SELECT == 9
    q22=5;
#endif
    /* Q16 sits three rows after R17 in every scheme that carries this chain. */
    size_t q16=route_count;
    if(r17<route_count) q16=r17+3;
    unsigned marked=0;
    CHECK(!route_scenario_close_corner(NULL));
    for(size_t i=0;i<route_count;++i) {
        bool expected=(r17<route_count && (i==r17 || i==r17+1)) ||
            (q16<route_count && i==q16) ||
            (q22<route_count && i==q22);
        CHECK(route_scenario_close_corner(&route[i])==expected);
        RouteStep copy=route[i];
        CHECK(!route_scenario_close_corner(&copy));
        if(expected) ++marked;
    }
    CHECK(marked==(r17<route_count?2U:0U)+(q16<route_count?1U:0U)+
            (q22<route_count?1U:0U));
    const RouteStartPose *pose=route_scenario_start_pose();
    CHECK(pose!=NULL);
#if ROUTE_SCHEME_SELECT == 9
    NEAR(pose->x_cm,375);NEAR(pose->y_cm,220);
    NEAR(pose->heading_rad,-1.570796327f);
#else
    CHECK(pose->x_cm!=375 || pose->y_cm!=220);
#endif
}

#if ROUTE_SCHEME_SELECT == 9
extern const RouteStep scheme4_route[];
extern const size_t scheme4_route_count;
static void suffix_and_waypoints(void)
{
    static const float points[][2]={
        {375,0},{275,0},{275,50},{345,50},{345,0},{95,0},
        {95,40},{165,40},{165,80},{245,80},{245,40},{95,40},
        {95,140},{55,140},{55,220},{0,220},{0,110}
    };
    CHECK(route_count==17 && scheme4_route_count==29);
    for(size_t i=0;i<route_count;++i) {
        const RouteStep *a=&route[i],*b=&scheme4_route[i+12];
        CHECK(a->junction_count==b->junction_count);
        CHECK(a->action==b->action && a->corner_arc_enabled==b->corner_arc_enabled);
        NEAR(a->turn_speed,b->turn_speed);CHECK(a->cruise_speed==b->cruise_speed);
        NEAR(a->angle_deg,b->angle_deg);NEAR(a->segment_length_cm,b->segment_length_cm);
        NEAR(a->short_link_cm,b->short_link_cm);
        /* Q4 calibration is shared by the production route and its suffix. */
        NEAR(a->turn_approach_cm,b->turn_approach_cm);
    }
    NEAR(route[12].turn_approach_cm,15);
    CHECK(route[0].junction_count==5 && route[0].segment_length_cm==215);
    CHECK(route[0].action==CUSTOM_TURN && route[0].angle_deg==-90);
    CHECK(route[16].action==STOP && route[16].angle_deg==0);
    RoutePlanner p;route_init(&p,route,route_count,NULL,NULL);
    CHECK(p.valid && p.repeat_count==1);
    route_start(&p,0,0);
    CHECK(p.state==ROUTE_FOLLOW && p.index==0 && p.junctions_seen==0);
    NEAR(p.start_x_cm,375);NEAR(p.start_y_cm,220);
    NEAR(p.start_heading_rad,-1.570796327f);
    for(size_t i=0;i<route_count;++i) {
        NEAR(p.waypoint_x_cm[i],points[i][0]);
        NEAR(p.waypoint_y_cm[i],points[i][1]);
    }
}
typedef struct {
    RoutePlanner p;
    GraySensor gray;
    float d;
    uint32_t ms;
} Fixture;
static void setup(Fixture *f)
{
    memset(f,0,sizeof(*f));gray_sensor_init(&f->gray);
    route_init(&f->p,route,route_count,NULL,NULL);route_start(&f->p,0,0);
    route_set_speed(&f->p,16,16);CHECK(f->p.valid);
}
static void tick(Fixture *f,uint8_t mask)
{
    f->d+=.1f;f->ms+=5;
    GrayObservation o=gray_sensor_update(&f->gray,raw_for_line(mask),true,0);
    route_update_pose(&f->p,o,f->d,0,f->ms,375,220-f->d);
    CHECK(f->p.failure==ROUTE_FAILURE_NONE && f->p.index==0);
}
static void to_distance(Fixture *f,float d)
{
    while(f->d<d) tick(f,0x18);
}
static void no_blind_turn(void)
{
    Fixture f;setup(&f);
    for(unsigned i=0;i<2500;++i) {
        tick(&f,0x18);
        CHECK(f.p.state==ROUTE_FOLLOW && f.p.junctions_seen==0);
        CHECK(!f.p.turn_approaching);
    }
    CHECK(f.d>220 && route_target_ready(&f.p,f.d,false));
    NEAR(f.p.pose_cross_cm,0);NEAR(f.p.pose_seg_heading_rad,0);
}
static void confirmed_node(Fixture *f)
{
    for(unsigned i=0;i<6;++i) tick(f,0x1f);
}
static void gate_then_node(void)
{
    Fixture f;setup(&f);
    const float gate=215-ROUTE_GATE_LOOKAHEAD_CM;
    CHECK(!route_target_ready(&f.p,gate-.01f,true));
    CHECK(route_target_ready(&f.p,gate+.01f,false));
    to_distance(&f,gate-30);
    confirmed_node(&f);
    CHECK(f.p.state==ROUTE_CLEARING && f.p.passing_junction);
    CHECK(f.p.junctions_seen==1 && !f.p.turn_approaching);
    NEAR(f.p.origin_cm,0);
    for(unsigned i=0;i<45;++i) tick(&f,0x18);
    CHECK(f.p.state==ROUTE_FOLLOW);
    to_distance(&f,gate+.5f);
    CHECK(f.p.state==ROUTE_FOLLOW && f.p.junctions_seen==1);
    confirmed_node(&f);
    CHECK(f.p.state==ROUTE_EXECUTING && !f.p.passing_junction);
    CHECK(f.p.turn_approaching && route_current_action(&f.p)==LEFT);
    CHECK(f.p.junctions_seen==2); /* Count 5 cannot be a prerequisite for positive distance. */
    NEAR(f.p.entry_heading,0);NEAR(f.p.origin_cm,0);
}
#endif

int main(void)
{
    hook_scope();
#if ROUTE_SCHEME_SELECT == 9
    suffix_and_waypoints();no_blind_turn();gate_then_node();
#endif
    printf("PASS scheme9 start/table/hooks scheme=%d polarity=%d (%u checks)\n",
           ROUTE_SCHEME_SELECT,GRAY_INVERT_ENABLED,checks);
    return 0;
}
