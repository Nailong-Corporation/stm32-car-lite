/* Scheme 9 Q4: a configured ordinary approach must stay independent of the
 * following 40 cm explicit link. Synthetic filtered inputs, not a hardware replay. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s:%d: %s\n",__func__,__LINE__,#x);exit(1); \
} } while(0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))

typedef struct {
    RoutePlanner p;
    RouteStep rows[ROUTE_MAX_STEPS];
    GraySensor sensor;
    GrayObservation o;
    float d,h;
    uint32_t ms;
} Fixture;

typedef struct {
    float anchor,confirmed,pivot,link_pivot;
} Result;

static void sample(Fixture *f,uint8_t mask,float ds,float heading)
{
    f->d+=ds;f->h=heading;f->ms+=5;
    f->o=gray_sensor_update(&f->sensor,raw_for_line(mask),true,0);
    /* Keep pose away from the exit radius, so only real exit evidence hands
     * off the explicit link. No steering/exit/short-link flags are seeded. */
    route_update_pose(&f->p,f->o,f->d,heading,f->ms,10000,10000);
    CHECK(f->p.failure==ROUTE_FAILURE_NONE);
}

static void setup(Fixture *f,float approach,bool real_table)
{
    memset(f,0,sizeof(*f));
    CHECK(route_count==17 && route[12].angle_deg==90);
    CHECK(route[12].segment_length_cm==95 && route[12].short_link_cm==0);
    CHECK(route[13].segment_length_cm==35 && route[13].short_link_cm==40);
    CHECK(!route_scenario_close_corner(&route[12]));
    memcpy(f->rows,route,route_count*sizeof(*route));
    f->rows[12].turn_approach_cm=approach;
    route_init(&f->p,real_table?route:f->rows,route_count,NULL,NULL);
    route_start(&f->p,0,0);
    CHECK(f->p.valid);
    f->p.index=12;f->p.origin_cm=f->p.final_segment_origin_cm=0;
    f->d=68;f->ms=1000;
    gray_sensor_init(&f->sensor);
    route_set_speed(&f->p,20,20);
    for(unsigned i=0;i<10;++i) sample(f,0x18,.1f,0);
    CHECK(f->p.state==ROUTE_FOLLOW && f->p.have_approach_center);
}

static Result run(float approach,bool bar,bool braking,bool real_table)
{
    Fixture f;setup(&f,approach,real_table);
    Result r={0};
    route_set_speed(&f.p,braking?40:20,braking?40:20);
    bool saw_braking=false;
    for(unsigned i=0;i<12 && f.p.state!=ROUTE_EXECUTING &&
        f.p.state!=ROUTE_BRAKING;++i) {
        sample(&f,bar?0xff:0x1f,.1f,0);
        if(bar && f.o.line_mask==0xff && r.anchor==0) r.anchor=f.d;
    }
    CHECK(f.p.junctions_seen==1 && !f.p.passing_junction);
    CHECK(f.p.state==ROUTE_BRAKING || f.p.state==ROUTE_EXECUTING);
    r.confirmed=f.d;
    if(!bar) r.anchor=f.d;
    if(braking) {
        CHECK(f.p.state==ROUTE_BRAKING);saw_braking=true;
        for(unsigned i=0;i<8;++i) sample(&f,0,.1f,0);
        route_set_speed(&f.p,20,20);sample(&f,0,.1f,0);
    }
    CHECK(saw_braking==braking);
    CHECK(f.p.state==ROUTE_EXECUTING && f.p.turn_approaching);
    CHECK(!f.p.short_link_active && !f.p.short_link_tracking);
    NEAR(f.p.turn_approach_cm,approach,.001f);
    NEAR(f.p.turn_approach_origin_cm,r.anchor,.001f);
    unsigned n=0;
    while(f.p.turn_approaching && n++<300) sample(&f,0,.1f,0);
    CHECK(n<300 && f.p.index==12);
    r.pivot=f.p.entry_cm;
    NEAR(r.pivot,r.anchor+approach,.11f);
    CHECK(f.p.short_link_tracking && !f.p.short_link_active);
    /* A prescribed half-track pivot plus the real filtered exit authorizes
     * index13. Its remaining approach comes from projection, independently
     * of either ordinary-row ninth column. */
    for(unsigned i=1;i<=100;++i)
        sample(&f,0,WHEEL_TRACK_CM*.5f*JUNCTION_TURN_TARGET_RAD/100,
               JUNCTION_TURN_TARGET_RAD*(float)i/100);
    CHECK(f.p.index==12 && f.p.turn_exit_search);
    for(unsigned i=0;i<10 && f.p.index==12;++i)
        sample(&f,0x18,.1f,JUNCTION_TURN_TARGET_RAD);
    CHECK(f.p.index==13 && f.p.short_link_active && f.p.turn_approaching);
    float remaining=40-f.p.short_link_pivot_lead_cm-f.p.short_link_forward_cm;
    CHECK(remaining>1);
    NEAR(f.p.turn_approach_cm-(f.d-f.p.turn_approach_origin_cm),remaining,.002f);
    float handoff=f.d;
    n=0;
    while(f.p.turn_approaching && n++<400)
        sample(&f,0,.1f,JUNCTION_TURN_TARGET_RAD);
    CHECK(n<400 && f.p.index==13 && !f.p.short_link_active);
    r.link_pivot=f.p.entry_cm-r.pivot;
    NEAR(f.d-handoff,remaining,.11f);
    printf("approach=%.1f bar=%d braking=%d real=%d anchor=%.3f confirm=%.3f "
           "pivot=%.3f link_delta=%.3f\n",(double)approach,bar,braking,real_table,
           (double)r.anchor,(double)r.confirmed,(double)r.pivot,(double)r.link_pivot);
    return r;
}

static LineFollow car;

/* Verify the externally visible steering command as well as the planner flag.
 * Feed quantized equal wheel travel and a steady healthy IMU heading; this is
 * a controller contract, not a motor/inertia model. The three rows retain the
 * real Q4/explicit-link/STOP parameters, rotated to a local starting heading. */
static float controller_pivot(float approach,bool bar)
{
    RouteStep rows[]={route[12],route[13],route[16]};
    rows[0].turn_approach_cm=approach;
    OdometryCalibration calibration={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV,RIGHT_COUNTS_PER_WHEEL_REV,WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN,ENCODER_RIGHT_SIGN,true};
    line_follow_init(&car,calibration,rows,3,NULL,NULL);
    GraySensor sensor;gray_sensor_init(&sensor);
    uint32_t now=0;
    for(unsigned i=0;i<6;++i) {
        now+=5;
        GrayObservation o=gray_sensor_update(&sensor,raw_for_line(0x18),true,0);
        line_follow_update_heading(&car,o,(EncoderCounts){30000,30000},now,.005f,
                                   i==5,true,0);
    }
    CHECK(car.start_result==LINE_START_ACCEPTED);
    for(unsigned i=1;i<1200;++i) {
        float travel=.1f*(float)i;
        uint8_t mask=travel<69?0x18:travel<70?(bar?0xff:0x1f):0;
        EncoderCounts counts={
            (uint16_t)(30000+ENCODER_LEFT_SIGN*(int)lroundf(travel/car.odometry.left_cm_per_count)),
            (uint16_t)(30000+ENCODER_RIGHT_SIGN*(int)lroundf(travel/car.odometry.right_cm_per_count))};
        now+=5;
        GrayObservation o=gray_sensor_update(&sensor,raw_for_line(mask),true,0);
        line_follow_update_heading(&car,o,counts,now,.005f,false,true,0);
        CHECK(car.state!=LINE_STOPPED && car.speed.fault==SPEED_FAULT_NONE);
        CHECK(car.route.index==0);
        if(car.route.state==ROUTE_EXECUTING) {
            if(car.route.turn_approaching) {
                NEAR(car.left_target_cm_s,car.right_target_cm_s,.02f);
                CHECK(!car.pid.primed);
            } else {
                CHECK(car.left_target_cm_s>car.right_target_cm_s+3);
                CHECK(car.route.short_link_tracking && !car.route.short_link_active);
                printf("controller approach=%.1f bar=%d pivot=%.3f targets=%.2f/%.2f\n",
                       (double)approach,bar,(double)car.route.entry_cm,
                       (double)car.left_target_cm_s,(double)car.right_target_cm_s);
                return car.route.entry_cm;
            }
        }
    }
    CHECK(false);return 0;
}

int main(void)
{
    for(unsigned bar=0;bar<2;++bar) for(unsigned braking=0;braking<2;++braking) {
        Result a=run(18,bar!=0,braking!=0,false);
        Result b=run(15,bar!=0,braking!=0,false);
        NEAR(a.anchor,b.anchor,.001f);
        NEAR(a.confirmed,b.confirmed,.001f);
        NEAR(a.pivot-b.pivot,3,.02f);
        NEAR(a.link_pivot,b.link_pivot,.02f);
    }
    NEAR(route[12].turn_approach_cm,18,.001f);
    run(route[12].turn_approach_cm,true,true,true);
    for(unsigned bar=0;bar<2;++bar) {
        float a=controller_pivot(18,bar!=0),b=controller_pivot(15,bar!=0);
        NEAR(a-b,3,.04f);
    }
    printf("PASS scheme9 Q4 approach polarity=%d checks=%u\n",GRAY_INVERT_ENABLED,checks);
    return 0;
}
