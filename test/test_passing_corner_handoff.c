/* Passing-symbol clearance followed by a distinct nearby corner.
 * Uses real polarity conversion and the persistent majority filter. */
#include "route.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !POSE_NAV_ENABLED
#error "This regression exercises the pose clearance boundary"
#endif

typedef struct {
    RoutePlanner route;
    RouteStep rows[2];
    GraySensor gray;
    GrayObservation observation;
    float d, h, last_center_cm, resistor_bar_cm;
    uint32_t ms, last_center_ms;
} Fixture;
static unsigned checks;
static const char *case_name;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s %s:%d: %s\n",case_name,__func__,__LINE__,#x);exit(1); \
} } while(0)
#define NEAR(a,b) CHECK(fabsf((a)-(b))<0.002f)

static void sample(Fixture *f,uint8_t mask,float ds,float h,uint32_t dt)
{
    f->d+=ds;f->h=h;f->ms+=dt;
    f->observation=gray_sensor_update(&f->gray,raw_for_line(mask),true,0);
    GrayObservation o=f->observation;
    if(route_is_narrow_line(o) && !route_gray_shows_branch(o) &&
       o.white_count<=JUNCTION_STRAIGHT_EXIT_MAX_WIDTH && fabsf(o.position)<=JUNCTION_CENTER_LIMIT) {
        f->last_center_cm=f->d;f->last_center_ms=f->ms;
    }
    route_update_pose(&f->route,o,f->d,h,f->ms,0,110-f->d);
}
static void tick(Fixture *f,uint8_t mask,float h)
{
    sample(f,mask,0.1f,h,5);
    CHECK(f->route.failure==ROUTE_FAILURE_NONE);
    CHECK(f->route.index==0);
    NEAR(f->route.origin_cm,0);
}
static void center_to(Fixture *f,float end)
{
    for(unsigned i=0;f->d+0.1f<=end+0.002f && i<1000;++i) tick(f,0x18,0);
}
static void setup(Fixture *f,unsigned count,uint8_t resistor,float segment)
{
    memset(f,0,sizeof(*f));
    f->rows[0]=(RouteStep){count,28,CUSTOM_TURN,80,-90,false,segment,0,9};
    f->rows[1]=(RouteStep){1,28,STOP,80,0,false,50,0,0};
    route_init(&f->route,f->rows,2,NULL,NULL);route_start(&f->route,0,0);
    route_set_speed(&f->route,20,20);gray_sensor_init(&f->gray);
    CHECK(f->route.valid);
    /* Only the long straight before the resistor is skipped. All subsequent
     * filtering, confirmation, clearance and approach transitions are real. */
    f->d=180;
    center_to(f,184.9f);
    for(unsigned i=0;i<6;++i) {
        tick(f,resistor,0);
        if(f->observation.line_mask==0xff && f->resistor_bar_cm==0) f->resistor_bar_cm=f->d;
    }
    CHECK(f->route.state==ROUTE_CLEARING && f->route.passing_junction);
    CHECK(f->route.junctions_seen==1 && !f->route.turn_approaching);
}
static float corner(Fixture *f,uint8_t mask,float first_after_clear,float h)
{
    float first=f->route.clear_cm+first_after_clear;
    /* One raw transition frame is consumed by the real majority filter. */
    center_to(f,first-0.2f);
    float first_filtered=0,clear_cm=f->route.clear_cm;
    for(unsigned i=0;i<7;++i) {
        tick(f,mask,h);
        if(f->d-clear_cm<ROUTE_CLEAR_POSE_CM) {
            CHECK(f->route.junctions_seen==1);
            CHECK(f->route.state==ROUTE_CLEARING && !f->route.turn_approaching);
        }
        if(f->observation.line_mask==mask && first_filtered==0) first_filtered=f->d;
        if(f->route.state==ROUTE_CANDIDATE) {
            CHECK(f->route.have_approach_center);
            NEAR(f->route.approach_center_cm,f->last_center_cm);
            CHECK(f->route.approach_center_ms==f->last_center_ms);
        }
    }
    CHECK(first_filtered>0);
    return first_filtered;
}
static void target(Fixture *f,float first,uint8_t mask,float h)
{
    CHECK(f->route.state==ROUTE_EXECUTING && !f->route.passing_junction);
    CHECK(f->route.junctions_seen==2 && f->route.turn_approaching);
    CHECK(route_current_action(&f->route)==(f->rows[0].angle_deg<0?LEFT:RIGHT));
    float origin=f->route.turn_approach_origin_cm;
    if(mask==0xff) {
        NEAR(origin,first);
        NEAR(f->route.entry_heading,h);NEAR(f->route.action_start_heading,h);
        CHECK(origin>f->resistor_bar_cm+1.0f);
    } else CHECK(origin>=first);
    /* A later bar cannot replace either origin; the actual 9 cm approach
     * must finish before the pivot, without borrowing resistor travel. */
    while(f->d-origin<8.8f) {
        tick(f,0xff,h);
        CHECK(f->route.turn_approaching);
        NEAR(f->route.turn_approach_origin_cm,origin);
        CHECK(f->route.junctions_seen==2);
    }
    for(unsigned i=0;i<5 && f->route.turn_approaching;++i) tick(f,0x18,h);
    CHECK(!f->route.turn_approaching);
    CHECK(f->d-origin>=9.0f && f->d-origin<9.11f);
}
static void boundary(void)
{
    for(unsigned count=5;count<=6;++count)
        for(unsigned resistor=0;resistor<2;++resistor)
            for(unsigned mirror=0;mirror<2;++mirror)
                for(unsigned timing=0;timing<3;++timing) {
                    Fixture f;setup(&f,count,resistor?0xff:0x1f,215);
                    if(mirror) f.rows[0].angle_deg=90;
                    uint8_t mask=mirror?0xf8:0x1f;
                    float first=corner(&f,mask,1.8f+0.2f*(float)timing,0.12f);
                    target(&f,first,mask,0.12f);
                }
}
static void bar_origin(void)
{
    for(unsigned count=5;count<=6;++count)
        for(unsigned resistor=0;resistor<2;++resistor)
            for(unsigned timing=0;timing<3;++timing) {
                Fixture f;setup(&f,count,resistor?0xff:0x1f,215);
                float first=corner(&f,0xff,1.8f+0.2f*(float)timing,0.17f);
                target(&f,first,0xff,0.17f);
            }
}
static void late_bar(void)
{
    Fixture f;setup(&f,5,0xff,215);
    float first=corner(&f,0xff,3.0f,0.19f);
    target(&f,first,0xff,0.19f);
}
static void no_corridor(void)
{
    const uint8_t masks[]={0xff,0x1f,0x3c,0x04,0x55,0x00};
    for(unsigned kind=0;kind<sizeof(masks)/sizeof(masks[0]);++kind) {
        Fixture f;setup(&f,5,0xff,215);
        for(unsigned i=0;i<120;++i) {
            tick(&f,masks[kind],0);
            CHECK(f.route.junctions_seen==1 && !f.route.turn_approaching);
            CHECK(f.route.state!=ROUTE_EXECUTING && f.route.state!=ROUTE_BRAKING);
        }
    }
}
static void short_corridor(void)
{
    /* Four or fewer filtered center frames cannot satisfy 20 ms; a stationary
     * longer run cannot satisfy 0.3 cm. Neither may split a resistor in two. */
    for(unsigned n=1;n<=4;++n) {
        Fixture f;setup(&f,5,0xff,215);
        for(unsigned i=0;i<n;++i) tick(&f,0x18,0);
        for(unsigned i=0;i<80;++i) {
            tick(&f,0xff,0);
            CHECK(f.route.junctions_seen==1 && !f.route.turn_approaching);
        }
    }
    Fixture f;setup(&f,6,0xff,215);
    for(unsigned i=0;i<20;++i) sample(&f,0x18,0,0,5);
    for(unsigned i=0;i<80;++i) {
        tick(&f,0xff,0);
        CHECK(f.route.junctions_seen==1 && !f.route.turn_approaching);
    }
}
static void broken_history(void)
{
    for(unsigned loss=0;loss<2;++loss) {
        Fixture f;setup(&f,5,0xff,215);
        center_to(&f,f.route.clear_cm+1.7f);
        if(loss) {
            for(unsigned i=0;i<3;++i) tick(&f,0,0);
        } else {
            sample(&f,0x18,0.1f,0,CONTROL_MAX_INTERVAL_MS+1);
            CHECK(f.route.failure==ROUTE_FAILURE_NONE);
        }
        for(unsigned i=0;i<12;++i) tick(&f,0x1f,0);
        CHECK(f.route.junctions_seen==1 && !f.route.turn_approaching);
        CHECK(f.route.state==ROUTE_FOLLOW || f.route.state==ROUTE_CLEARING);
    }
}
static void distance_gate(void)
{
    for(unsigned count=5;count<=6;++count) {
        Fixture f;setup(&f,count,0xff,250);
        /* Count is already satisfied at this checkpoint, but the distance
         * gate remains closed. The new node may count, never authorize. */
        f.route.junctions_seen=(uint16_t)count;
        center_to(&f,f.route.clear_cm+1.8f);
        for(unsigned i=0;i<7;++i) tick(&f,0x1f,0);
        CHECK(f.route.junctions_seen==count+1);
        CHECK(f.route.passing_junction && !f.route.turn_approaching);
        CHECK(!route_target_ready(&f.route,f.d,false));
        center_to(&f,230);
        CHECK(f.route.state==ROUTE_FOLLOW && f.route.junctions_seen==count+1);
        /* Opening the gate later still cannot authorize without a new node. */
        CHECK(route_target_ready(&f.route,f.d,false));
        CHECK(!f.route.turn_approaching);
    }
}
static void confirmation(void)
{
    for(unsigned side_change=0;side_change<2;++side_change) {
        Fixture f;setup(&f,5,0xff,215);
        center_to(&f,f.route.clear_cm+1.8f);
        /* First filtered branch at the clearance boundary is only a candidate. */
        tick(&f,0x1f,0);tick(&f,0x1f,0);
        CHECK(f.route.state==ROUTE_CANDIDATE && f.route.junctions_seen==1);
        if(side_change) {
            tick(&f,0xf8,0);tick(&f,0xf8,0);
            CHECK(f.route.candidate_restarts>0);
        }
        for(unsigned i=0;i<3;++i) tick(&f,0,0);
        CHECK(f.route.state==ROUTE_FOLLOW && f.route.junctions_seen==1);
        CHECK(!f.route.turn_approaching);
    }
}
static void deadlines(void)
{
    Fixture f;setup(&f,5,0xff,215);
    center_to(&f,f.route.clear_cm+1.7f);
    f.ms=f.route.phase_ms+JUNCTION_CLEAR_TIMEOUT_MS-5;
    sample(&f,0x1f,0.4f,0,5);
    CHECK(f.route.state==ROUTE_FAILED && f.route.failure==ROUTE_FAILURE_ACTION_TIMEOUT);
    CHECK(f.route.junctions_seen==1 && !f.route.turn_approaching);
}
static void target_clear(void)
{
    Fixture f;setup(&f,5,0x1f,215);
    /* A completed target's checkpoint must retain the existing next-segment
     * anchor and never replay the same frame as a candidate on that step. */
    f.route.passing_junction=false;f.route.line_exit_confirmed=true;
    f.route.next_segment_origin_valid=true;
    f.route.next_segment_origin_cm=f.d-0.5f;f.route.next_segment_ms=f.ms-5;
    float origin=f.route.next_segment_origin_cm;
    sample(&f,0xff,2.1f,0,5);
    CHECK(f.route.state==ROUTE_FOLLOW && f.route.index==1);
    CHECK(f.route.junctions_seen==0 && !f.route.have_approach_center);
    NEAR(f.route.origin_cm,origin);
}
int main(int argc,char **argv)
{
    if(argc!=2) return 2;
    case_name=argv[1];
    if(!strcmp(case_name,"boundary")) boundary();
    else if(!strcmp(case_name,"bar_origin")) bar_origin();
    else if(!strcmp(case_name,"late_bar")) late_bar();
    else if(!strcmp(case_name,"no_corridor")) no_corridor();
    else if(!strcmp(case_name,"short_corridor")) short_corridor();
    else if(!strcmp(case_name,"broken_history")) broken_history();
    else if(!strcmp(case_name,"distance_gate")) distance_gate();
    else if(!strcmp(case_name,"confirmation")) confirmation();
    else if(!strcmp(case_name,"deadlines")) deadlines();
    else if(!strcmp(case_name,"target_clear")) target_clear();
    else return 2;
    printf("PASS passing_corner_handoff %s polarity=%d imu=%d checks=%u\n",
        case_name,GRAY_INVERT_ENABLED,MPU6050_ENABLED,checks);
    return 0;
}
