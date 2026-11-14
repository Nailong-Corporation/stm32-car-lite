/* Synthetic preceding pivot/search -> R17 -> (275,0), using the real table.
 * Starts at an authorized preceding approach, not a full-lap field replay. */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if ROUTE_SCHEME_SELECT == 4
#define ROW 13U
#elif ROUTE_SCHEME_SELECT == 1
#define ROW 14U
#elif ROUTE_SCHEME_SELECT == 9
#define ROW 1U
#else
#error "Use scheme 1, 4 or 9"
#endif
static const float pi=3.14159265359f;
static unsigned checks;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s:%d: %s\n",__func__,__LINE__,#x);exit(1); \
} } while(0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))
typedef struct {
    RoutePlanner p;
    GraySensor sensor;
    float d,h,west;
    uint32_t ms;
    bool near_exit;
} Fixture;
enum { PHYSICAL_EXIT = 256, PIVOT_SAMPLES = 240 };
/* A 1.3 cm wide outgoing line at west=100. Each channel has its actual
 * forward offset and lateral pitch, so a parallel displaced exit stays lost. */
static uint8_t exit_mask(const Fixture *f)
{
    uint8_t mask=0;
    for(unsigned i=0;i<8;++i) {
        float right=((float)i-3.5f)*GRAY_SENSOR_PITCH_CM;
        float west=f->west-GRAY_FORWARD_OFFSET_CM*sinf(f->h)-right*cosf(f->h);
        if(fabsf(west-100.0f)<=.65f) mask|=(uint8_t)(1U<<i);
    }
    return mask;
}
static void sample(Fixture *f,unsigned mask,float ds,float h)
{
    /* Independent physical displacement model, outgoing axis is west. */
    float dh=h-f->h,half=.5f*dh;
    float chord=fabsf(half)<.00001f?1:sinf(half)/half;
    f->west+=ds*chord*cosf(.5f*(h+f->h)+pi*.5f);
    f->d+=ds;f->h=h;f->ms+=5;
    if(mask==PHYSICAL_EXIT) mask=exit_mask(f);
    GrayObservation o=gray_sensor_update(&f->sensor,raw_for_line((uint8_t)mask),true,0);
    float x=f->near_exit?f->p.waypoint_x_cm[ROW-1]:10000;
    float y=f->near_exit?f->p.waypoint_y_cm[ROW-1]:10000;
    route_update_pose(&f->p,o,f->d,h,f->ms,x,y);
    CHECK(f->p.failure==ROUTE_FAILURE_NONE);
}
static void straight(Fixture *f,uint8_t mask)
{ sample(f,mask,.1f,-pi*.5f); }
static void to_west(Fixture *f,float end)
{
    for(unsigned n=0;f->west+.1f<end && n<1000;++n) straight(f,0x18);
    CHECK(end-f->west<.101f);
}
static void begin_pivot(Fixture *f)
{
    memset(f,0,sizeof(*f));
    route_init(&f->p,route,route_count,NULL,NULL);route_start(&f->p,0,0);
    CHECK(f->p.valid && route_scenario_close_corner(&route[ROW]));
    CHECK(route[ROW-1].angle_deg==-90 && route[ROW-1].segment_length_cm==215);
    CHECK(route[ROW].segment_length_cm==(ROUTE_SCHEME_SELECT==4?92:95));
    gray_sensor_init(&f->sensor);route_set_speed(&f->p,16,16);
    f->d=1000;f->ms=1000;
    /* Only the already-authorized previous approach is installed. Actual
     * approach completion starts tracking; pivot, search and handoff are real. */
    f->p.index=ROW-1;f->p.state=ROUTE_EXECUTING;
    f->p.turn_approaching=true;f->p.turn_approach_origin_cm=f->d;
    f->p.turn_approach_cm=0;f->p.phase_ms=f->ms;
    f->p.entry_heading=f->p.action_start_heading=0;
    sample(f,0,0,0);
    CHECK(!f->p.turn_approaching);
#ifndef TEST_R17_BEFORE
    CHECK(f->p.close_corner_tracking && !f->p.short_link_tracking);
#endif
}
static void preceding_exit(Fixture *f,float search)
{
    begin_pivot(f);
    for(unsigned i=1;i<=PIVOT_SAMPLES;++i)
        sample(f,0,7*pi*.5f/PIVOT_SAMPLES,-pi*.5f*(float)i/PIVOT_SAMPLES);
    CHECK(f->p.turn_exit_search && f->p.index==ROW-1);
    NEAR(f->west,7,.002f);
    for(unsigned i=0;i<(unsigned)(search*10);++i) straight(f,0);
    for(unsigned i=0;i<6 && f->p.state==ROUTE_EXECUTING;++i) straight(f,0x18);
    CHECK(f->p.state==ROUTE_CLEARING && f->p.next_segment_origin_valid);
    float completion=f->d,advance=f->west;
    printf("scheme=%d search=%.1f completion=%.4f west_advance=%.4f anchor=%.4f\n",
        ROUTE_SCHEME_SELECT,(double)search,(double)completion,(double)advance,
        (double)f->p.next_segment_origin_cm);
    /* Gate and geometric pivot share the preceding pivot's outgoing origin;
     * no outgoing travel may disappear merely because exit capture was late. */

    for(unsigned i=0;i<25 && f->p.index==ROW-1;++i) straight(f,0x18);
    CHECK(f->p.index==ROW && f->p.state==ROUTE_FOLLOW);

    CHECK(f->p.junctions_seen==0);
}
static void target(float search,float corner,uint8_t mask,float radius)
{
    Fixture f;preceding_exit(&f,search);
    /* R17 is independently confirmed before the distance gate; full bar must
     * neither grant an early pivot nor reset the corrected segment origin. */
    to_west(&f,60);
    float origin=f.p.origin_cm;
    for(unsigned i=0;i<5;++i) straight(&f,0xff);
    CHECK(f.p.passing_junction && f.p.junctions_seen==1);
    CHECK(!f.p.turn_approaching);
    to_west(&f,corner);
    CHECK(f.p.state==ROUTE_FOLLOW && !f.p.turn_approaching);
    bool ready=route_target_ready(&f.p,f.d,false);
    for(unsigned i=0;i<5;++i) straight(&f,mask);
    printf("corner_west=%.3f gate_ready=%d state=%d passing=%d count=%u\n",
        (double)f.west,ready,f.p.state,f.p.passing_junction,f.p.junctions_seen);
    bool first_target=f.p.state==ROUTE_EXECUTING && f.p.turn_approaching;
    if(!first_target) {
        to_west(&f,106);
        for(unsigned i=0;i<5;++i) straight(&f,mask);
        printf("MISSED first corner; next-node west=%.3f state=%d approaching=%d count=%u\n",
            (double)f.west,f.p.state,f.p.turn_approaching,f.p.junctions_seen);
    }
    CHECK(first_target);
    NEAR(f.d-f.p.origin_cm,f.west,.06f);
    CHECK(f.p.index==ROW && !f.p.passing_junction);
    CHECK(f.p.junctions_seen==2 && route_current_action(&f.p)==LEFT);
    NEAR(f.p.origin_cm,origin,.0001f);
    unsigned n=0;
    while(f.p.turn_approaching && n++<400) straight(&f,0x18);
    CHECK(n<400 && !f.p.turn_approaching);
    float pivot=f.west;
    CHECK(pivot<110 && f.p.index==ROW);
    /* Continue through the CURRENT turn, rather than stopping at its start.
     * Prescribed nonnegative-wheel kinematics use radius track/2, plus a
     * wider footprint model derived from the configured heading scale. */
    for(unsigned i=1;i<=PIVOT_SAMPLES;++i)
        sample(&f,PHYSICAL_EXIT,radius*pi*.5f/PIVOT_SAMPLES,
               -pi*.5f-pi*.5f*(float)i/PIVOT_SAMPLES);
    for(unsigned i=0;i<30 && f.p.state==ROUTE_EXECUTING;++i)
        sample(&f,PHYSICAL_EXIT,.1f,-pi);
    float lateral=f.west-100;
    printf("exit radius=%.4f pivot_west=%.4f lateral=%.4f mask=0x%02x state=%d search=%d\n",
        (double)radius,(double)pivot,(double)lateral,exit_mask(&f),f.p.state,f.p.turn_exit_search);
    CHECK(f.p.state==ROUTE_CLEARING && f.p.line_exit_confirmed && !f.p.turn_exit_search);
    CHECK(f.p.index==ROW && exit_mask(&f)!=0);
    CHECK(fabsf(lateral)<GRAY_SENSOR_HALF_SPAN_CM);
    /* 本行是 R17 特例行，不加三极管提前量；方案 4 校准为 92 cm。 */
    float expected_corner=route[ROW].segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM;
    NEAR(pivot,expected_corner-WHEEL_TRACK_CM*.5f,.15f);
    if(fabsf(radius-WHEEL_TRACK_CM*.5f)<.01f)
        NEAR(f.west,expected_corner,.15f);
    printf("PASS R17 origin and physical exit search=%.1f corner=%.1f mask=0x%02x radius=%.4f\n",
        (double)search,(double)corner,mask,(double)radius);
}
#ifndef TEST_R17_BEFORE
static void lifecycle_and_pose(void)
{
    for(unsigned search=0;search<2;++search) {
        Fixture f;begin_pivot(&f);
        if(search) {
            for(unsigned i=1;i<=PIVOT_SAMPLES;++i)
                sample(&f,0,7*pi*.5f/PIVOT_SAMPLES,-pi*.5f*(float)i/PIVOT_SAMPLES);
            straight(&f,0);
            CHECK(f.p.turn_exit_search);
        }
        CHECK(f.p.close_corner_tracking);
        route_start(&f.p,f.d,f.ms);
        CHECK(!f.p.close_corner_tracking && f.p.index==0);
        NEAR(f.p.origin_cm,f.d,.0001f);
    }
    Fixture f;begin_pivot(&f);
    /* Expire the actual action, then exercise the production recovery API. */
    GrayObservation none={0};
    f.ms+=JUNCTION_ACTION_TIMEOUT_MS;
    route_update_pose(&f.p,none,f.d,0,f.ms,10000,10000);
    CHECK(f.p.failure==ROUTE_FAILURE_ACTION_TIMEOUT);
    CHECK(route_recover_navigation(&f.p,f.d,0,f.ms));
    CHECK(!f.p.close_corner_tracking && f.p.index==ROW-1);

    begin_pivot(&f);f.near_exit=true;
    for(unsigned i=1;i<=224;++i)
        sample(&f,0,7*pi*.5f/PIVOT_SAMPLES,-pi*.5f*(float)i/PIVOT_SAMPLES);
    CHECK(f.p.state==ROUTE_CLEARING && !f.p.turn_exit_search);
    CHECK(f.p.next_segment_origin_valid && !f.p.close_corner_tracking);
    NEAR(f.d-f.p.next_segment_origin_cm,f.west,.005f);
    puts("PASS R17 tracking cleared on active START/recovery and pose exit anchored once");
}
#endif
int main(void)
{
    for(unsigned search=0;search<3;++search)
        for(unsigned edge=0;edge<2;++edge)
            for(unsigned bar=0;bar<2;++bar)
                for(unsigned wide=0;wide<2;++wide)
                    target(search==0?6:search==1?10:0,edge?76.0f:72.4f,bar?0xff:0x1f,
                           WHEEL_TRACK_CM*.5f/(wide?ODOMETRY_HEADING_SCALE:1.0f));
#ifndef TEST_R17_BEFORE
    lifecycle_and_pose();
#endif
    printf("PASS R17 preceding-turn origin scheme=%d polarity=%d checks=%u\n",
        ROUTE_SCHEME_SELECT,GRAY_INVERT_ENABLED,checks);
    return 0;
}
