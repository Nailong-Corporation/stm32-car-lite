/* Synthetic R17 -> (275,0) cases, not a reconstruction of the DAP run.
 * The latest index-14 stop cannot establish the complete preceding 95 cm row.
 * Link the real table to exercise row identity, GraySensor and controller. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if ROUTE_SCHEME_SELECT == 4
#define ROW 13U
#define EXPECTED_COUNT 2U
#elif ROUTE_SCHEME_SELECT == 1
#define ROW 14U
#define EXPECTED_COUNT 3U
#elif ROUTE_SCHEME_SELECT == 9
#define ROW 1U
#define EXPECTED_COUNT 2U
#else
#error "Use the real scheme 1, 4 or 9 table"
#endif
static unsigned checks;
static const char *case_name;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s %s:%d: %s\n",case_name,__func__,__LINE__,#x);exit(1); \
} } while(0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))
static void table_contract(void)
{
    CHECK(route_count>ROW+1);
    CHECK(route[ROW].junction_count==EXPECTED_COUNT);
    float seg_len=route[ROW].segment_length_cm;
    CHECK((seg_len==(ROUTE_SCHEME_SELECT==4?92:95)) &&
          (route[ROW].turn_speed==28 || route[ROW].turn_speed==50));
    CHECK(route[ROW].action==CUSTOM_TURN && route[ROW].angle_deg==-90);
    CHECK(!route[ROW].corner_arc_enabled && route[ROW].short_link_cm==0);
    CHECK(route[ROW].turn_approach_cm>0);
#ifdef TEST_CLOSE_CORNER_APPROACH_CM
    NEAR(route[ROW].turn_approach_cm,TEST_CLOSE_CORNER_APPROACH_CM,.0001f);
#endif
    NEAR(seg_len-ROUTE_GATE_LOOKAHEAD_CM,(ROUTE_SCHEME_SELECT==4?64.15f:67.15f),.0001f);
}
typedef struct {
    RoutePlanner p;
    RouteStep copy[ROUTE_MAX_STEPS];
    GraySensor gray;
    GrayObservation o;
    float d,bar,clear;
    uint32_t ms;
    unsigned prior;
} Fixture;
static void sample(Fixture *f,uint8_t mask,float ds,uint32_t dt)
{
    f->d+=ds;f->ms+=dt;
    f->o=gray_sensor_update(&f->gray,raw_for_line(mask),true,0);
    route_update_pose(&f->p,f->o,f->d,0,f->ms,10000,10000);
    CHECK(f->p.failure==ROUTE_FAILURE_NONE && f->p.index==ROW);
    NEAR(f->p.origin_cm,0,.0001f);
}
static void tick(Fixture *f,uint8_t mask) { sample(f,mask,.1f,5); }
static void setup(Fixture *f,bool copied,float start)
{
    memset(f,0,sizeof(*f));table_contract();
    CHECK(route_count<=ROUTE_MAX_STEPS);
    memcpy(f->copy,route,route_count*sizeof(route[0]));
    /* The unmarked ordinary-row control keeps its original 9 cm behavior. */
    if(copied) f->copy[ROW].turn_approach_cm=9;
    route_init(&f->p,copied?f->copy:route,route_count,NULL,NULL);
    route_start(&f->p,0,0);CHECK(f->p.valid);
    f->p.index=ROW;f->p.origin_cm=f->p.final_segment_origin_cm=0;
    /* Scheme 1 has the preceding Q16 already counted; schemes 4/9 need only
     * R17 + target. The real table's counts and row pointers are preserved. */
    f->prior=EXPECTED_COUNT-2;f->p.junctions_seen=(uint16_t)f->prior;
    f->d=start;route_set_speed(&f->p,20,20);gray_sensor_init(&f->gray);
    for(unsigned i=0;i<6;++i) sample(f,0x18,0,5);
    for(unsigned i=0;i<5;++i) {
        tick(f,0xff);
        if(f->o.line_mask==0xff && !f->bar) f->bar=f->d;
    }
    CHECK(f->p.state==ROUTE_CLEARING && f->p.passing_junction);
    CHECK(f->p.junctions_seen==f->prior+1 && !f->p.turn_approaching);
    CHECK(!route_target_ready(&f->p,f->d,false));f->clear=f->p.clear_cm;
}
static float branch(Fixture *f,uint8_t mask)
{
    float first=0;
    /* Four raw frames, then two center frames: the short branch is entirely
     * gone before clear+2 cm, so waiting for another node cannot pass. */
    for(unsigned i=0;i<6;++i) {
        tick(f,i<4?mask:0x18);
        if(f->o.line_mask==mask && !first) first=f->d;
    }
    CHECK(first>0 && f->d-f->clear<2 && f->o.line_mask==0x18);
    return first;
}
static float pre_gate_start(void)
{
    return route[ROW].segment_length_cm - ROUTE_GATE_LOOKAHEAD_CM - 1.55f;
}
static void route_target(uint8_t mask)
{
    float gate=route[ROW].segment_length_cm-ROUTE_GATE_LOOKAHEAD_CM;
    float start_d=pre_gate_start();
    Fixture f;setup(&f,false,start_d);
    NEAR(f.bar,start_d+.2f,.001f);NEAR(f.clear,start_d+.4f,.001f);
    for(unsigned i=0;i<8;++i) tick(&f,0x18);
    float first=branch(&f,mask);
    printf("synthetic route scheme=%d mask=0x%02x R17_first=%.5f clear=%.5f "
           "corner_first=%.5f current=%.5f count=%u state=%d\n",
           ROUTE_SCHEME_SELECT,mask,(double)f.bar,(double)f.clear,(double)first,
           (double)f.d,f.p.junctions_seen,f.p.state);
    CHECK(f.p.state==ROUTE_EXECUTING && f.p.turn_approaching && !f.p.passing_junction);
    CHECK(f.p.junctions_seen==EXPECTED_COUNT && route_current_action(&f.p)==LEFT);
    CHECK(first<gate && f.p.entry_cm>=gate);
    CHECK(f.p.entry_cm-f.clear<2);
    /* Start half a track before the geometric corner, allowing the axle's
     * forward motion during a single-wheel 90 degree pivot. */
    float origin=f.p.turn_approach_origin_cm;
    NEAR(origin,f.p.entry_cm,.001f);
    float corner=f.p.origin_cm+route[ROW].segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM;
    float pivot=corner-WHEEL_TRACK_CM*.5f;
    NEAR(f.p.turn_approach_cm,pivot-origin,.01f);
    CHECK(f.p.turn_approach_cm>19);
    while(f.p.turn_approaching) tick(&f,0x07);
    CHECK(!f.p.turn_approaching);
    NEAR(f.d,pivot,.25f);
}
static void table_scope(void)
{
    table_contract();unsigned marked=0;
    for(size_t i=0;i<route_count;++i) {
        bool yes=route_scenario_close_corner(&route[i]);
        bool expected=i==ROW || i==ROW+1; /* R17, Q18 */
        expected=expected || i==ROW+3 || i==ROW+4; /* Q16 (actual 16/4/17), Q22 (17/5/18). */
        CHECK(yes==expected);if(yes) ++marked;
        RouteStep copy=route[i];CHECK(!route_scenario_close_corner(&copy));
    }
    CHECK(marked==4);
    CHECK(!route_scenario_close_corner(NULL));
}
static void ordinary_copy(void)
{
    Fixture f;setup(&f,true,pre_gate_start());
    CHECK(!route_scenario_close_corner(&f.copy[ROW]));
    for(unsigned i=0;i<8;++i) tick(&f,0x18);
    (void)branch(&f,0x1f);
    CHECK(f.p.state==ROUTE_CLEARING && f.p.passing_junction);
    CHECK(f.p.junctions_seen==f.prior+1 && !f.p.turn_approaching);
    while(f.d-f.clear<1.9f) {tick(&f,0x18);CHECK(f.p.state==ROUTE_CLEARING);}
    for(unsigned i=0;i<3 && f.p.state==ROUTE_CLEARING;++i) tick(&f,0x18);
    CHECK(f.p.state==ROUTE_FOLLOW && !f.p.turn_approaching);
    CHECK(f.p.junctions_seen==f.prior+1);
}
static void no_repeat(Fixture *f,uint8_t mask,unsigned n)
{
    for(unsigned i=0;i<n;++i) {
        tick(f,mask);CHECK(f->p.junctions_seen==f->prior+1);
        CHECK(!f->p.turn_approaching && f->p.state!=ROUTE_EXECUTING && f->p.state!=ROUTE_BRAKING);
    }
}
static void negative(const char *name)
{
    Fixture f;setup(&f,false,pre_gate_start());
    if(!strcmp(name,"no_corridor")) {no_repeat(&f,0x1f,20);return;}
    if(!strcmp(name,"same_graphic")) {no_repeat(&f,0xff,80);return;}
    if(!strcmp(name,"wide_center")) {no_repeat(&f,0x3c,8);no_repeat(&f,0xff,10);return;}
    if(!strcmp(name,"short_time")) {
        /* Includes the extra filtered center sample when raw FF returns. */
        for(unsigned i=0;i<4;++i) tick(&f,0x18);
        no_repeat(&f,0xff,10);return;
    }
    if(!strcmp(name,"short_distance")) {
        for(unsigned i=0;i<8;++i) sample(&f,0x18,.025f,5);
        no_repeat(&f,0xff,10);return;
    }
    if(!strcmp(name,"interrupted")) {
        /* A corridor shorter than 20 ms/0.3 cm never becomes history. Move
         * beyond the centre-memory window before the symbol so the special
         * row cannot inherit the pre-resistor centre. */
        for(unsigned i=0;i<3;++i) sample(&f,0x18,.02f,5);
        for(unsigned i=0;i<3;++i) tick(&f,0);
        for(unsigned i=0;i<3;++i) sample(&f,0x18,.02f,5);
        no_repeat(&f,0x04,4);
        while(f.d-f.clear<JUNCTION_CENTER_MEMORY_CM+1.5f) no_repeat(&f,0x04,4);
        no_repeat(&f,0xff,8);return;
    }
    if(!strcmp(name,"sample_gap")) {
        for(unsigned i=0;i<4;++i) tick(&f,0x18);
        sample(&f,0x18,.1f,CONTROL_MAX_INTERVAL_MS+1);
        no_repeat(&f,0x1f,6);return;
    }
    CHECK(false);
}
static void side_change(void)
{
    Fixture f;setup(&f,false,pre_gate_start());
    for(unsigned i=0;i<8;++i) tick(&f,0x18);
    tick(&f,0x1f);tick(&f,0x1f);
    CHECK(f.p.state==ROUTE_CANDIDATE && f.p.junctions_seen==f.prior+1);
    tick(&f,0xf8);tick(&f,0xf8);
    CHECK(f.p.candidate_restarts>0 && f.p.junctions_seen==f.prior+1);
    for(unsigned i=0;i<4;++i) {
        tick(&f,0);CHECK(f.p.junctions_seen==f.prior+1 && !f.p.turn_approaching);
    }
    CHECK(f.p.state==ROUTE_FOLLOW);
}
static void before_gate(bool satisfied)
{
    Fixture f;setup(&f,false,60);
    if(satisfied) f.p.junctions_seen=EXPECTED_COUNT;
    unsigned initial=f.p.junctions_seen;
    for(unsigned i=0;i<8;++i) tick(&f,0x18);
    (void)branch(&f,0xff);
    CHECK(f.p.junctions_seen==initial+1 && f.p.passing_junction);
    CHECK(f.p.state==ROUTE_CLEARING && !f.p.turn_approaching);
    CHECK(!route_target_ready(&f.p,f.d,false));
    while(f.d<68) {
        tick(&f,0x18);CHECK(!f.p.turn_approaching && f.p.state!=ROUTE_EXECUTING);
    }
    CHECK(route_target_ready(&f.p,f.d,false));
    CHECK(f.p.state==ROUTE_FOLLOW && f.p.junctions_seen==initial+1);
}

static LineFollow car;
static GraySensor sensor;
static EncoderCounts counts;
static uint32_t now;
static void controller_step(uint8_t mask,bool start,bool move)
{
    if(move) {
        counts.left=(uint16_t)(counts.left+ENCODER_LEFT_SIGN*7);
        counts.right=(uint16_t)(counts.right+ENCODER_RIGHT_SIGN*7);
    }
    now+=5;
    GrayObservation o=gray_sensor_update(&sensor,raw_for_line(mask),
        line_follow_have_recent_position(&car,now),car.reliable_position);
    line_follow_update_heading(&car,o,counts,now,.005f,start,true,0);
    CHECK(car.state!=LINE_STOPPED && car.speed.fault==SPEED_FAULT_NONE);
    CHECK(car.route.failure==ROUTE_FAILURE_NONE && car.heading_source==HEADING_IMU);
}
static void controller(uint8_t mask)
{
    table_contract();
    OdometryCalibration c={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV,RIGHT_COUNTS_PER_WHEEL_REV,WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN,ENCODER_RIGHT_SIGN,true};
    line_follow_init(&car,c,route,route_count,NULL,NULL);
    gray_sensor_init(&sensor);counts=(EncoderCounts){30000,30000};now=0;
    for(unsigned i=0;i<6;++i) controller_step(0x18,i==5,false);
    CHECK(car.start_result==LINE_START_ACCEPTED);
    car.route.index=ROW;car.route.origin_cm=car.route.final_segment_origin_cm=0;
    car.route.junctions_seen=EXPECTED_COUNT-2;
    float gate=route[ROW].segment_length_cm-ROUTE_GATE_LOOKAHEAD_CM;
    car.odometry.distance_cm=gate-1.55f;car.odometry.x_cm=car.odometry.y_cm=10000;
    car.odometry.left_speed_cm_s=car.odometry.right_speed_cm_s=20;
    car.startup_elapsed_s=1;car.base=car.braking_slew.speed=20;
    car.left_target_cm_s=car.right_target_cm_s=20;
    /* The skipped long leg ends on centred line: establish the same real centre
     * history the route-level fixture produces before the resistor bar. */
    for(unsigned i=0;i<LINE_CONFIRM_SAMPLES+1;++i) controller_step(0x18,false,false);
    float bar=0;
    for(unsigned i=0;i<5;++i) {
        controller_step(0xff,false,true);
        if(car.observation.line_mask==0xff && !bar) bar=car.odometry.distance_cm;
        CHECK(!car.route.turn_approaching && !route_target_ready(&car.route,car.odometry.distance_cm,false));
    }
    CHECK(car.route.passing_junction && car.route.junctions_seen==EXPECTED_COUNT-1);
    float clear=car.route.clear_cm;
    for(unsigned i=0;i<8;++i) controller_step(0x18,false,true);
    float first=0,authorized=0;
    for(unsigned i=0;i<6;++i) {
        controller_step(i<4?mask:0x18,false,true);
        if(car.observation.line_mask==mask && !first) first=car.odometry.distance_cm;
        if(car.route.state==ROUTE_EXECUTING && !authorized) authorized=car.odometry.distance_cm;
    }
    printf("synthetic controller scheme=%d mask=0x%02x R17_first=%.5f clear=%.5f "
           "corner_first=%.5f authorize=%.5f count=%u state=%d\n",ROUTE_SCHEME_SELECT,
           mask,(double)bar,(double)clear,(double)first,(double)authorized,
           car.route.junctions_seen,car.route.state);
    CHECK(first>0 && authorized>=gate && authorized-clear<2);
    CHECK(car.observation.line_mask==0x18 && car.odometry.distance_cm-clear<2);
    CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(car.route.junctions_seen==EXPECTED_COUNT && car.route.index==ROW);
    CHECK(route_current_action(&car.route)==LEFT);
    float origin=car.route.turn_approach_origin_cm;
    NEAR(origin,car.route.entry_cm,.002f);
    float corner=car.route.origin_cm+route[ROW].segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM;
    float pivot=corner-WHEEL_TRACK_CM*.5f;
    NEAR(car.route.turn_approach_cm,pivot-origin,.02f);
    CHECK(car.route.turn_approach_cm>19);
    while(car.route.turn_approaching) {
        controller_step(0x07,false,true);CHECK(!car.pid.primed && car.route.index==ROW);
        NEAR(car.route.turn_approach_origin_cm,origin,.0001f);
    }
    float approach=car.odometry.distance_cm-origin;
    CHECK(approach>=car.route.turn_approach_cm-0.2f);
    CHECK(car.odometry.distance_cm-pivot>-0.3f && car.odometry.distance_cm-pivot<0.3f);
    CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<car.right_target_cm_s);
    printf("synthetic controller LEFT pivots before corner=%.5f pivot=%.5f approach=%.5f targets=%.3f/%.3f\n",
        (double)corner,(double)pivot,(double)approach,(double)car.left_target_cm_s,
        (double)car.right_target_cm_s);
}
int main(int argc,char **argv)
{
    if(argc!=2) return 2;case_name=argv[1];
    if(!strcmp(case_name,"controller_side")) controller(0x1f);
    else if(!strcmp(case_name,"controller_ff")) controller(0xff);
    else if(!strcmp(case_name,"route_side")) route_target(0x1f);
    else if(!strcmp(case_name,"route_ff")) route_target(0xff);
    else if(!strcmp(case_name,"table_scope")) table_scope();
    else if(!strcmp(case_name,"ordinary_copy")) ordinary_copy();
    else if(!strcmp(case_name,"side_change")) side_change();
    else if(!strcmp(case_name,"before_gate")) before_gate(false);
    else if(!strcmp(case_name,"count_first")) before_gate(true);
    else negative(case_name);
    printf("PASS close_resistor_corner %s scheme=%d polarity=%d checks=%u\n",
        case_name,ROUTE_SCHEME_SELECT,GRAY_INVERT_ENABLED,checks);
    return 0;
}
