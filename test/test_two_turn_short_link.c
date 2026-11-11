/* Synthetic Q13 pair, not a replay of the index-3 DAP snapshot.
 * Real filter/node/approach/pivot/search/clearance transitions; no action or
 * exit flags are seeded. Wheel travel and IMU heading are prescribed inputs,
 * so this verifies the controller contract, not tyre grip or a complete lap. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static unsigned checks;
static const char *case_name;
#define CHECK(x) do { ++checks; if(!(x)) { \
    fprintf(stderr,"FAIL %s %s:%d: %s\n",case_name,__func__,__LINE__,#x);exit(1); \
} } while(0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))

typedef struct {
    RoutePlanner p;
    RouteStep rows[3];
    GraySensor sensor;
    GrayObservation o;
    float d,h,x,y,sign;
    uint32_t ms;
    bool near_pose,controller;
    float left_counts,right_counts;
} Fixture;
static LineFollow car;

static void setup(Fixture *f,int sign,bool near_pose,float approach)
{
    memset(f,0,sizeof(*f));f->sign=(float)sign;f->near_pose=near_pose;
    f->rows[0]=(RouteStep){1,28,CUSTOM_TURN,80,sign*90,false,105,0,14};
    f->rows[1]=(RouteStep){1,28,CUSTOM_TURN,80,sign*90,false,25,30,approach};
    f->rows[2]=(RouteStep){1,28,STOP,80,0,false,100,0,0};
    route_init(&f->p,f->rows,3,NULL,NULL);
    f->p.start_x_cm=375;f->p.start_y_cm=220;
    f->p.repeat_count=1;route_start(&f->p,0,0);
    f->x=375;f->y=220;gray_sensor_init(&f->sensor);
    route_set_speed(&f->p,20,20);CHECK(f->p.valid);
}

static void sample(Fixture *f,uint8_t mask,float ds,float h)
{
    float half=.5f*(h-f->h);
    float chord=fabsf(half)<.0001f?1:sinf(half)/half;
    float world=.5f*(h+f->h)+f->p.start_heading_rad;
    f->x+=ds*chord*cosf(world);f->y+=ds*chord*sinf(world);
    f->d+=ds;f->h=h;f->ms+=5;
    f->o=gray_sensor_update(&f->sensor,raw_for_line(mask),true,0);
    if(f->controller) {
        f->left_counts+=(ds+WHEEL_TRACK_CM*half)/car.odometry.left_cm_per_count;
        f->right_counts+=(ds-WHEEL_TRACK_CM*half)/car.odometry.right_cm_per_count;
        EncoderCounts counts={
            (uint16_t)(30000+ENCODER_LEFT_SIGN*(int)lroundf(f->left_counts)),
            (uint16_t)(30000+ENCODER_RIGHT_SIGN*(int)lroundf(f->right_counts))};
        line_follow_update_heading(&car,f->o,counts,f->ms,.005f,false,true,h);
        f->p=car.route;f->d=car.odometry.distance_cm;
        CHECK(car.state!=LINE_STOPPED && car.stop_reason==LINE_STOP_NONE);
        CHECK(car.speed.fault==SPEED_FAULT_NONE && car.heading_source==HEADING_IMU);
        CHECK(car.left_target_cm_s>=0 && car.right_target_cm_s>=0);
    } else {
        route_update_pose(&f->p,f->o,f->d,h,f->ms,
            f->near_pose?f->x:10000,f->near_pose?f->y:10000);
    }
}

static void healthy(const Fixture *f)
{
    CHECK(f->p.failure==ROUTE_FAILURE_NONE && f->p.navigation_recoveries==0);
    CHECK(f->p.state!=ROUTE_RECOVERING && f->p.state!=ROUTE_FAILED);
}

static void first_approach(Fixture *f,bool brake)
{
    while(f->d<85) {sample(f,0x18,.1f,0);CHECK(f->p.state==ROUTE_FOLLOW);}
    route_set_speed(&f->p,brake?40:20,brake?40:20);
    for(unsigned i=0;i<10 && f->p.state!=ROUTE_EXECUTING && f->p.state!=ROUTE_BRAKING;++i)
        sample(f,0xff,.1f,0);
    CHECK(f->p.junctions_seen==1 && !f->p.passing_junction);
    if(brake) {
        CHECK(f->p.state==ROUTE_BRAKING);
        float origin=f->p.entry_cm;
        for(unsigned i=0;i<8;++i) sample(f,0,.15f,f->sign*.002f*(float)(i+1));
        CHECK(f->p.state==ROUTE_BRAKING);
        route_set_speed(&f->p,20,20);sample(f,0,.1f,f->h);
        CHECK(f->p.turn_approach_origin_cm<=origin);
        NEAR(f->p.entry_heading,0,.0001f);
    }
    CHECK(f->p.state==ROUTE_EXECUTING && f->p.turn_approaching);
    while(f->p.turn_approaching) {sample(f,0,.1f,f->h);healthy(f);}
    CHECK(f->p.short_link_tracking && !f->p.short_link_active && f->p.index==0);
}

static void first_pivot(Fixture *f,bool watch_pose)
{
    float start=f->h,end=f->sign*JUNCTION_TURN_TARGET_RAD;
    bool saw_pose_search=false;
    for(unsigned i=1;i<=100;++i) {
        sample(f,0,7*fabsf(end-start)/100,start+(end-start)*(float)i/100);
        if(watch_pose && f->p.turn_exit_search) saw_pose_search=true;
        if(f->p.index!=0 || f->p.short_link_active)
            fprintf(stderr,"unproven handoff: mask=0x%02x heading=%.4f turn=%.4f index=%zu active=%d\n",
                f->o.line_mask,(double)f->h,(double)fabsf(f->h),f->p.index,f->p.short_link_active);
        CHECK(f->p.index==0 && !f->p.short_link_active);
        CHECK(!f->p.line_exit_confirmed);healthy(f);
    }
    CHECK(f->p.turn_exit_search && f->p.state==ROUTE_EXECUTING);
    if(watch_pose) CHECK(saw_pose_search);
}

static void real_exit(Fixture *f)
{
    float axis=f->sign*JUNCTION_TURN_TARGET_RAD;
    /* Filter warm-up plus 3 fresh valid frames. No prior exit is supplied. */
    for(unsigned i=0;i<10 && f->p.index==0;++i) {
        sample(f,0x18,.05f,axis);
        if(f->p.index==0) CHECK(!f->p.line_exit_confirmed && !f->p.short_link_active);
    }
    CHECK(f->p.index==1 && f->p.short_link_active && f->p.turn_approaching);
    CHECK(f->p.state==ROUTE_EXECUTING && f->p.junctions_seen==0);
    float left=30-f->p.short_link_pivot_lead_cm-f->p.short_link_forward_cm;
    CHECK(left>=1 && left<17);
    NEAR(f->p.turn_approach_cm-(f->d-f->p.turn_approach_origin_cm),left,.002f);
}

static void second_turn(Fixture *f,bool brake,bool coast)
{
    float axis=f->sign*JUNCTION_TURN_TARGET_RAD;
    NEAR(f->p.entry_heading,axis,.0001f);
    NEAR(f->p.action_start_heading,axis,.0001f);
    float start_d=f->d,forward=f->p.short_link_forward_cm;
    float remaining=30-f->p.short_link_pivot_lead_cm-forward;
    route_set_speed(&f->p,brake?40:20,brake?40:20);
    unsigned guard=0;
    while(f->p.state==ROUTE_EXECUTING && f->p.turn_approaching && guard++<250) {
        sample(f,0,.1f,axis);healthy(f);
        NEAR(f->p.entry_heading,axis,.0001f);
        if(f->d-start_d<remaining-.001f) CHECK(f->p.turn_approaching);
    }
    CHECK(guard<250);
    NEAR(f->d-start_d,remaining,.12f);
    if(brake) {
        CHECK(f->p.state==ROUTE_BRAKING && f->p.short_link_active);
        float phase=f->p.entry_heading;
        for(unsigned i=0;i<8;++i) {
            sample(f,0,.12f,axis+f->sign*(coast?.008f:0)*(float)(i+1));
            CHECK(f->p.state==ROUTE_BRAKING);NEAR(f->p.entry_heading,phase,.0001f);
        }
        route_set_speed(&f->p,20,20);sample(f,0,.05f,f->h);
    }
    CHECK(!f->p.turn_approaching && !f->p.short_link_active && f->p.index==1);
    NEAR(f->p.entry_heading,axis,.0001f);
    NEAR(f->p.action_start_heading,axis,.0001f);
    float start=f->h,end=axis+f->sign*JUNCTION_TURN_TARGET_RAD;
    for(unsigned i=1;i<=100;++i) {
        sample(f,0,7*fabsf(end-start)/100,start+(end-start)*(float)i/100);
        healthy(f);CHECK(f->p.index==1);
    }
    /* The second turn uses the existing ordinary pose exit or real-exit search. */
    for(unsigned i=0;i<60 && f->p.index==1;++i) {
        sample(f,0x18,.1f,end);healthy(f);
    }
    CHECK(f->p.index==2 && f->p.state==ROUTE_FOLLOW);
    CHECK(!f->p.stop_pending && !f->p.short_link_active);
    NEAR(f->h,2*f->sign*JUNCTION_TURN_TARGET_RAD,.0001f);
    printf("pair sign=%+.0f pose=%d braking=%d coast=%d configured=%.0f "
           "remaining=%.3f travel=%.3f final=%.3f index=%zu\n",
        (double)f->sign,f->near_pose,brake,coast,(double)f->rows[1].turn_approach_cm,
        (double)remaining,(double)(forward+remaining),(double)f->h,f->p.index);
}

static void pose_evidence(void)
{
    for(int sign=-1;sign<=1;sign+=2) {
        Fixture f;setup(&f,sign,true,14);first_approach(&f,false);first_pivot(&f,true);
        uint32_t deadline=f.p.capture_line_ms;float origin=f.p.capture_line_cm;
        for(unsigned i=0;i<10;++i) {
            sample(&f,0,.1f,f.h);
            CHECK(f.p.index==0 && f.p.turn_exit_search && !f.p.line_exit_confirmed);
            CHECK(f.p.capture_line_ms==deadline);NEAR(f.p.capture_line_cm,origin,.0001f);
        }
        real_exit(&f);second_turn(&f,false,false);
    }
}

static void heading_chain(void)
{
    /* Far pose isolates heading transfer from the independent pose-exit bug. */
    for(int sign=-1;sign<=1;sign+=2) for(unsigned configured=0;configured<2;++configured)
        for(unsigned brake=0;brake<2;++brake) {
            Fixture f;setup(&f,sign,false,configured?14:0);
            first_approach(&f,brake);first_pivot(&f,false);real_exit(&f);
            second_turn(&f,brake,true);
        }
}

static void boundaries(void)
{
    for(int sign=-1;sign<=1;sign+=2) for(unsigned kind=0;kind<4;++kind) {
        Fixture f;setup(&f,sign,true,14);first_approach(&f,false);first_pivot(&f,true);
        if(kind==0) {
            /* Full loss reaches the existing independent search timeout. */
            while(f.p.state==ROUTE_EXECUTING) sample(&f,0,0,f.h);
            CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
            CHECK(f.p.index==0 && !f.p.short_link_active);
        } else {
            /* Wide/multiple regions or a sample interruption cannot bank 2 frames. */
            for(unsigned i=0;i<4;++i) sample(&f,kind==1?0xff:0x23,.02f,f.h);
            CHECK(f.p.index==0 && f.p.exit_count==0 && !f.p.short_link_active);
            if(kind==3) {
                for(unsigned i=0;i<3;++i) sample(&f,0x18,.02f,f.h);
                CHECK(f.p.exit_count==2);
                f.ms+=CONTROL_MAX_INTERVAL_MS;
                sample(&f,0x18,.02f,f.h);
                CHECK(f.p.exit_count==0 && f.p.index==0);
            }
            real_exit(&f);second_turn(&f,false,false);
        }
    }
}

static void direct_exit(void)
{
    /* Genuine grey completion just before the pose threshold remains usable;
     * the guard must not require searching or a full 90 degrees in this path. */
    for(int sign=-1;sign<=1;sign+=2) {
        Fixture f;setup(&f,sign,true,14);first_approach(&f,false);
        for(unsigned i=1;i<=160 && f.p.index==0;++i) {
            float h=(float)sign*JUNCTION_TURN_TARGET_RAD*(float)i/160;
            sample(&f,i>=144?0x18:0,7*JUNCTION_TURN_TARGET_RAD/160,h);
            CHECK(!f.p.turn_exit_search);healthy(&f);
        }
        CHECK(f.p.index==1 && f.p.short_link_active);
        CHECK(f.o.line_mask==0x18 && fabsf(f.h)<JUNCTION_TURN_TARGET_RAD-ROUTE_WAYPOINT_EXIT_ANGLE_RAD);
        second_turn(&f,false,false);
    }
}

static void controller_chain(void)
{
    for(int sign=-1;sign<=1;sign+=2) for(unsigned braking=0;braking<2;++braking) {
        Fixture f;setup(&f,sign,true,14);
        OdometryCalibration calibration={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
            LEFT_COUNTS_PER_WHEEL_REV,RIGHT_COUNTS_PER_WHEEL_REV,WHEEL_TRACK_CM,
            ENCODER_LEFT_SIGN,ENCODER_RIGHT_SIGN,true};
        line_follow_init(&car,calibration,f.rows,3,NULL,NULL);
        car.route.start_x_cm=375;car.route.start_y_cm=220;
        for(unsigned i=0;i<6;++i) {
            f.ms+=5;f.o=gray_sensor_update(&f.sensor,raw_for_line(0x18),true,0);
            line_follow_update_heading(&car,f.o,(EncoderCounts){30000,30000},f.ms,.005f,i==5,true,0);
        }
        CHECK(car.start_result==LINE_START_ACCEPTED && car.route.pose_mode);
        f.controller=true;f.p=car.route;
        while(f.d<85) sample(&f,0x18,.1f,0);
        for(unsigned i=0;i<10 && f.p.state!=ROUTE_EXECUTING;++i) sample(&f,0xff,.1f,0);
        CHECK(f.p.turn_approaching && f.p.junctions_seen==1);
        while(f.p.turn_approaching) sample(&f,0,.1f,0);
        float axis=(float)sign*JUNCTION_TURN_TARGET_RAD;
        for(unsigned i=1;i<=160;++i) {
            sample(&f,0,7*JUNCTION_TURN_TARGET_RAD/160,axis*(float)i/160);
            CHECK(f.p.index==0 && !f.p.line_exit_confirmed && !f.p.short_link_active);
        }
        CHECK(f.p.turn_exit_search);
        /* Let measured yaw settle; search keeps the original outgoing axis. */
        for(unsigned i=0;i<10;++i) {
            sample(&f,0,.08f,axis);
            CHECK(car.left_target_cm_s<=16.001f && car.right_target_cm_s<=16.001f);
        }
        real_exit(&f);
        NEAR(f.p.entry_heading,axis,.0001f);NEAR(f.p.action_start_heading,axis,.0001f);
        /* A stable entry axis must command straight travel, not turn back to
         * the first pivot's incoming heading. */
        for(unsigned i=0;i<10;++i) sample(&f,0,.1f,axis);
        NEAR(car.left_target_cm_s,car.right_target_cm_s,.02f);
        CHECK(!car.pid.primed);
        unsigned guard=0;
        while(f.p.state==ROUTE_EXECUTING && f.p.turn_approaching && guard++<250)
            sample(&f,0,braking?.2f:.1f,axis);
        CHECK(guard<250);
        if(braking) {
            CHECK(f.p.state==ROUTE_BRAKING && f.p.short_link_active);
            for(unsigned i=0;i<8;++i) {
                sample(&f,0,.15f,axis+(float)sign*.006f*(float)(i+1));
                CHECK(f.p.state==ROUTE_BRAKING);
                NEAR(car.left_target_cm_s,0,.0001f);NEAR(car.right_target_cm_s,0,.0001f);
            }
            for(unsigned i=0;i<60 && f.p.state==ROUTE_BRAKING;++i)
                sample(&f,0,.05f,axis+(float)sign*.048f);
        }
        CHECK(f.p.state==ROUTE_EXECUTING && !f.p.turn_approaching && !f.p.short_link_active);
        NEAR(f.p.entry_heading,axis,.0001f);NEAR(f.p.action_start_heading,axis,.0001f);
        CHECK((car.left_target_cm_s-car.right_target_cm_s)*(float)sign>0);
        float begin=f.h,end=2*axis;
        for(unsigned i=1;i<=160;++i) {
            sample(&f,0,7*fabsf(end-begin)/160,begin+(end-begin)*(float)i/160);
            healthy(&f);CHECK(f.p.index==1);
        }
        for(unsigned i=0;i<60 && f.p.index==1;++i) sample(&f,0x18,.1f,end);
        CHECK(f.p.index==2 && f.p.state==ROUTE_FOLLOW);
        CHECK(car.observation.line_mask==0x18 && car.state==LINE_TRACKING);
        healthy(&f);
        printf("controller sign=%+d braking=%u final=%.3f index=%zu targets=%.2f/%.2f\n",
            sign,braking,(double)car.odometry.heading_rad,f.p.index,
            (double)car.left_target_cm_s,(double)car.right_target_cm_s);
    }
}

int main(int argc,char **argv)
{
    CHECK(argc==2);case_name=argv[1];
    if(!strcmp(case_name,"pose-evidence")) pose_evidence();
    else if(!strcmp(case_name,"heading-chain")) heading_chain();
    else if(!strcmp(case_name,"boundaries")) boundaries();
    else if(!strcmp(case_name,"controller")) controller_chain();
    else if(!strcmp(case_name,"direct-exit")) direct_exit();
    else CHECK(false);
    printf("PASS two_turn_short_link %s polarity=%d checks=%u\n",case_name,GRAY_INVERT_ENABLED,checks);
    return 0;
}
