/* Field regression: actual grey authorization, then bounded post-angle search.
 * Index 3 is a fixture checkpoint, not a synthesized action authorization.
 * Route-level samples isolate evidence frames; controller samples also exercise
 * the real polarity conversion and majority filter with encoder/IMU input. */
#include "line_follow.h"
#include "motion_config.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !POSE_NAV_ENABLED || !MPU6050_ENABLED
#error "Build with pose navigation and synthetic IMU heading enabled"
#endif

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr,"FAIL %s:%d: %s\n",__func__,__LINE__,#x); exit(1); \
} } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b)) < (t))
enum { SEARCH_MS=1200, FIELD_INDEX=3 };
static const float search_cm=12.0f, search_speed=16.0f;

typedef struct {
    RoutePlanner p;
    RouteStep rows[6];
    float d,h,sign;
    uint32_t now;
} Fixture;

static void rows_init(RouteStep rows[6],float sign,bool link)
{
    for(unsigned i=0;i<3;++i)
        rows[i]=(RouteStep){1,28,STRAIGHT,80,0,false,50,0,0};
    rows[3]=(RouteStep){3,28,CUSTOM_TURN,80,sign*90,false,185,0,19};
    rows[4]=(RouteStep){1,28,CUSTOM_TURN,80,sign*90,false,25,link?30.0f:0.0f,9};
    rows[5]=(RouteStep){1,28,STOP,80,0,false,100,0,0};
}

static GrayObservation observation(uint8_t mask)
{
    /* Decode the actual GPIO polarity without lending temporal samples to the
     * route FSM. Controller tests below use one persistent majority filter. */
    GraySensor sensor;
    gray_sensor_init(&sensor);
    GrayObservation o={0};
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        o=gray_sensor_update(&sensor,raw_for_line(mask),true,0);
    CHECK(o.line_mask==mask);
    return o;
}

static void tick(Fixture *f,uint8_t mask,float ds,float h,unsigned ms)
{
    f->d+=ds;f->h=h;f->now+=ms;
    /* Deliberately far from every cumulative waypoint, including the axle. */
    route_update_pose(&f->p,observation(mask),f->d,h,f->now,10000,10000);
}

static void setup(Fixture *f,float sign,bool link)
{
    memset(f,0,sizeof(*f));f->sign=sign;
    rows_init(f->rows,sign,link);
    route_init(&f->p,f->rows,6,NULL,NULL);
    f->p.repeat_count=1;route_start(&f->p,0,0);
    f->p.index=FIELD_INDEX;
    route_set_speed(&f->p,10,10);
    CHECK(f->p.valid && f->p.state==ROUTE_FOLLOW);
}

static void node(Fixture *f)
{
    for(unsigned i=0;i<8 && (f->p.state==ROUTE_FOLLOW || f->p.state==ROUTE_CANDIDATE);++i)
        tick(f,0xff,.1f,0,5);
}

static void authorize(Fixture *f,float sign,bool link)
{
    setup(f,sign,link);
    /* Three real nodes fill the count well before the positive-distance gate. */
    for(unsigned n=1;n<=3;++n) {
        for(unsigned i=0;i<80;++i) tick(f,0x18,.1f,0,5);
        node(f);
        CHECK(f->p.junctions_seen==n && f->p.passing_junction);
        CHECK(f->p.index==FIELD_INDEX && !f->p.turn_approaching);
        for(unsigned i=0;i<45;++i) tick(f,0x18,.1f,0,5);
        CHECK(f->p.state==ROUTE_FOLLOW && !f->p.passing_junction);
    }
    CHECK(f->d+ROUTE_GATE_LOOKAHEAD_CM<185);
    /* An already-full count and then crossing the distance gate are insufficient. */
    while(f->d<185-ROUTE_GATE_LOOKAHEAD_CM+1) {
        tick(f,0x18,.1f,0,5);
        CHECK(f->p.state==ROUTE_FOLLOW && f->p.index==FIELD_INDEX);
        CHECK(f->p.junctions_seen==3);
    }
    CHECK(route_target_ready(&f->p,f->d,false));
    node(f);
    CHECK(f->p.state==ROUTE_EXECUTING && !f->p.passing_junction);
    CHECK(f->p.junctions_seen==4 && f->p.turn_approaching);
    NEAR(f->p.turn_approach_cm,19,0.001f);
    float origin=f->p.turn_approach_origin_cm;
    while(f->p.turn_approaching) {
        tick(f,0,.1f,0,5);
        CHECK(f->p.state==ROUTE_EXECUTING && !f->p.turn_exit_search);
        CHECK(f->p.index==FIELD_INDEX && !f->p.line_exit_confirmed);
        if(f->p.turn_approaching) CHECK(f->d-origin<19.001f);
        else CHECK(f->d-origin>=19);
    }
    CHECK(f->d-origin<19.11f);
    NEAR(f->p.entry_heading,0,.001f);
    NEAR(route_turn_target_rad(&f->p),sign*JUNCTION_TURN_TARGET_RAD,.001f);
}

static void pivot(Fixture *f,uint8_t arrival_mask)
{
    float target=JUNCTION_TURN_TARGET_RAD;
    /* Radius 7 gives a measurable forward/lateral pivot footprint. */
    for(unsigned i=1;i<=80;++i) {
        tick(f,i==80?arrival_mask:0,7*target/80,f->sign*target*(float)i/80,5);
        CHECK(f->p.state==ROUTE_EXECUTING && f->p.index==FIELD_INDEX);
        CHECK(!f->p.line_exit_confirmed);
        if(i<80) CHECK(!f->p.turn_exit_search);
    }
    CHECK(f->p.turn_exit_search && !f->p.turn_approaching);
    CHECK(!f->p.line_exit_confirmed && !f->p.turn_ended_on_line);
    CHECK(f->p.exit_count==0); /* Arrival frame is never new exit evidence. */
    CHECK(f->p.capture_line_ms==f->now);
    NEAR(f->p.capture_line_cm,f->d,.001f);
    CHECK(!f->p.next_segment_origin_valid && !f->p.short_link_active);
}

static void arm(Fixture *f,float sign,bool link)
{
    authorize(f,sign,link);pivot(f,0);
}

static void searching(const Fixture *f,uint32_t origin_ms,float origin_cm)
{
    CHECK(f->p.state==ROUTE_EXECUTING && f->p.turn_exit_search);
    CHECK(f->p.index==FIELD_INDEX && !f->p.line_exit_confirmed);
    CHECK(!f->p.short_link_active && !f->p.next_segment_origin_valid);
    CHECK(f->p.capture_line_ms==origin_ms);
    NEAR(f->p.capture_line_cm,origin_cm,.001f);
}

static void failed(const Fixture *f)
{
    CHECK(f->p.state==ROUTE_FAILED && f->p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
    CHECK(f->p.index==FIELD_INDEX && !f->p.short_link_active);
    CHECK(!f->p.line_exit_confirmed);
}

static void test_authorization(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        Fixture f;authorize(&f,mirror?-1:1,true);
        CHECK(!f.p.turn_exit_search);
    }
}

static void test_search(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        Fixture f;arm(&f,mirror?-1:1,true);
        uint32_t ms=f.now;float cm=f.d;
        for(unsigned i=0;i<35;++i) {
            tick(&f,0,.1f,f.h,5);searching(&f,ms,cm);
        }
        CHECK(f.d-cm>2); /* Pose clearance may not advance an unproven exit. */
        /* Once latched, a small heading undershoot cannot restart the budget. */
        tick(&f,0,.1f,f.sign*(JUNCTION_TURN_TARGET_RAD-.01f),5);
        searching(&f,ms,cm);
    }
}

static void test_noise(void)
{
    const uint8_t interruptions[]={0,0x01,0x80,0x23,0x81,0xff,0x3c,0x07,0xe0};
    for(unsigned mirror=0;mirror<2;++mirror) {
        Fixture f;authorize(&f,mirror?-1:1,true);pivot(&f,0x18);
        uint32_t ms=f.now;float cm=f.d;
        for(unsigned i=0;i<sizeof(interruptions)/sizeof(interruptions[0]);++i) {
            tick(&f,0x18,.04f,f.h,5);CHECK(f.p.exit_count==1);
            tick(&f,0x18,.04f,f.h,5);CHECK(f.p.exit_count==2);
            tick(&f,interruptions[i],.04f,f.h,5);
            CHECK(f.p.exit_count==0);searching(&f,ms,cm);
        }
        tick(&f,0x18,.04f,f.h,5);tick(&f,0x18,.04f,f.h,5);
        tick(&f,0x18,.04f,f.h,CONTROL_MAX_INTERVAL_MS+1);
        CHECK(f.p.exit_count==0);searching(&f,ms,cm);
        tick(&f,0x18,.04f,f.h,5);CHECK(f.p.exit_count==1);
        tick(&f,0x18,.04f,f.h,5);CHECK(f.p.exit_count==2);
        searching(&f,ms,cm);
    }
}

static void test_deadline(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) for(unsigned distance=0;distance<2;++distance) {
        Fixture f;arm(&f,mirror?-1:1,false);
        uint32_t ms=f.now;float cm=f.d;
        if(distance) {
            /* Place the third valid exit frame exactly at the distance limit. */
            f.d=cm+search_cm-.125f;
            tick(&f,0x18,0,f.h,5);tick(&f,0x18,0,f.h,5);
            CHECK(f.p.exit_count==2);
            tick(&f,0x18,.125f,f.h,5);
        } else {
            /* Age the budget with invalid frames, then deliver valid evidence. */
            while(f.now-ms<SEARCH_MS-15) tick(&f,0,.01f,f.h,5);
            tick(&f,0x18,.01f,f.h,5);tick(&f,0x18,.01f,f.h,5);
            CHECK(f.p.exit_count==2);
            tick(&f,0x18,.01f,f.h,5);
            CHECK(f.now-ms==SEARCH_MS);
        }
        failed(&f);
    }
    /* Searching has its own deadline even if the original action budget ends. */
    Fixture f;authorize(&f,1,false);
    f.now=f.p.phase_ms+route_action_timeout_ms(&f.p)-405;
    pivot(&f,0);
    for(unsigned i=0;i<8;++i) tick(&f,0,.02f,f.h,5);
    CHECK(f.p.turn_exit_search && f.p.state==ROUTE_EXECUTING);
    /* Before search begins, reaching full angle at action timeout is too late. */
    authorize(&f,1,false);
    f.now=f.p.phase_ms+route_action_timeout_ms(&f.p)-5;
    tick(&f,0,0,JUNCTION_TURN_TARGET_RAD,5);
    CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_ACTION_TIMEOUT);
    CHECK(!f.p.turn_exit_search);
}

static void test_handoff(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) for(unsigned link=0;link<2;++link) {
        Fixture f;arm(&f,mirror?-1:1,link!=0);
        float forward=f.p.short_link_forward_cm,lateral=f.p.short_link_lateral_cm;
        if(link) {
            CHECK(f.p.short_link_tracking);
            NEAR(forward,7,.01f);NEAR(fabsf(lateral),7,.01f);
        }
        for(unsigned i=0;i<30;++i) tick(&f,0,.1f,f.h,5);
        tick(&f,0x18,.1f,f.h,5);CHECK(f.p.exit_count==1);
        tick(&f,0x18,.1f,f.h,5);CHECK(f.p.exit_count==2);
        CHECK(f.p.index==FIELD_INDEX && !f.p.line_exit_confirmed);
        tick(&f,0x18,.1f,f.h,5);
        CHECK(!f.p.turn_exit_search);
        if(link) {
            CHECK(f.p.index==FIELD_INDEX+1 && f.p.state==ROUTE_EXECUTING);
            CHECK(f.p.short_link_active && f.p.turn_approaching && f.p.junctions_seen==0);
            NEAR(f.p.short_link_forward_cm,forward+3.3f,.015f);
            NEAR(f.p.short_link_lateral_cm,lateral,.015f);
            float remaining=30-f.p.short_link_pivot_lead_cm-f.p.short_link_forward_cm;
            NEAR(f.p.turn_approach_cm-(f.d-f.p.turn_approach_origin_cm),remaining,.015f);
        } else {
            CHECK(f.p.index==FIELD_INDEX && f.p.state==ROUTE_CLEARING);
            CHECK(f.p.line_exit_confirmed && f.p.capture_line_seen);
            NEAR(f.p.clear_cm,f.d,.001f);
        }
    }
}

/* 2026-11-10 实车（索引 9，Q13 左转 90° 后去环岛）：枢轴转满角后出口线
 * 一直以 0x03 两路单区域停在探头最外侧（position=-6）。搜索冻结灰度 PID、
 * 只按出口航向直行，这条线永远回不到中心；旧规则要求连续 3 帧居中，于是
 * 直行 12 cm 后 EXIT_RECAPTURE 停车，车停在环岛斜边与 x=345 线的交点之前。
 * 持续可见的窄单区域线应当允许交接；单帧笔画/扫线残影仍必须被拒绝。 */
static void test_edge_line_stable(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        float sign=mirror?-1:1;
        uint8_t edge=mirror?0xc0:0x03; /* 单区域两路，停在 8 路杆最外侧 */
        Fixture f;arm(&f,sign,false);
        uint32_t ms=f.now;
        CHECK(f.p.turn_exit_search && f.p.state==ROUTE_EXECUTING);
        /* 单帧边缘线不是出口证据：即便随后久等，也不能凭它交接。 */
        tick(&f,edge,.1f,f.h,5);
        CHECK(f.p.exit_count==0 && f.p.turn_exit_search && !f.p.line_exit_confirmed);
        for(unsigned i=0;i<20;++i) tick(&f,0,.1f,f.h,5); /* 2 cm 中断，窗口重置 */
        CHECK(f.p.turn_exit_search && !f.p.line_exit_confirmed);
        tick(&f,edge,.1f,f.h,5);
        CHECK(f.p.exit_count==0 && f.p.turn_exit_search);
        /* 连续可见的窄边缘线走满稳定窗口后按真实出口交接。 */
        unsigned i=0;
        while(f.p.turn_exit_search && i<200) {tick(&f,edge,.1f,f.h,5);++i;}
        CHECK(!f.p.turn_exit_search);
        CHECK(f.p.line_exit_confirmed && f.p.capture_line_seen);
        CHECK(f.p.state==ROUTE_CLEARING && f.p.index==FIELD_INDEX);
        CHECK(f.d-f.p.capture_line_cm>=5.5f);
        CHECK(f.d-f.p.capture_line_cm<search_cm);
        CHECK(f.now-ms<SEARCH_MS);
    }
}

static void test_geometry(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) for(unsigned lateral=0;lateral<2;++lateral) {
        Fixture f;arm(&f,mirror?-1:1,true);
        /* Inject an already-exhausted geometric budget, keeping search fresh. */
        if(lateral) f.p.short_link_lateral_cm=14.1f;
        else f.p.short_link_forward_cm=22.5f; /* 30 - 7 - 22.5 < 1 */
        tick(&f,0,0,f.h,5);
        failed(&f);
    }
}

static void test_reset(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        Fixture f;arm(&f,mirror?-1:1,true);
        route_start(&f.p,f.d,f.now);
        CHECK(!f.p.turn_exit_search && !f.p.line_exit_confirmed);
        CHECK(!f.p.short_link_active && !f.p.short_link_tracking);
        CHECK(f.p.index==0 && f.p.state==ROUTE_FOLLOW);
    }
}

static LineFollow follow;
static GraySensor controller_gray;
static EncoderCounts encoder_counts;
static uint32_t controller_ms;
static float controller_heading;

static void controller_tick(uint8_t mask,bool start,float ds)
{
    float cm_per_count=(float)M_PI*LEFT_WHEEL_DIAMETER_CM/1560*ODOMETRY_DISTANCE_SCALE;
    int delta=(int)lroundf(ds/cm_per_count);
    encoder_counts.left=(uint16_t)(encoder_counts.left-delta);
    encoder_counts.right=(uint16_t)(encoder_counts.right+delta);
    controller_ms+=5;
    GrayObservation o=gray_sensor_update(&controller_gray,raw_for_line(mask),true,0);
    line_follow_update_heading(&follow,o,encoder_counts,controller_ms,.005f,start,true,controller_heading);
}

static void controller_arm(RouteStep rows[6],float sign)
{
    rows_init(rows,sign,true);
    OdometryCalibration c={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        1560,1560,WHEEL_TRACK_CM,-1,1,true};
    line_follow_init(&follow,c,rows,6,NULL,NULL);
    follow.route.repeat_count=1;encoder_counts=(EncoderCounts){30000,30000};
    gray_sensor_init(&controller_gray);controller_ms=0;controller_heading=0;
    for(unsigned i=0;i<5;++i) controller_tick(0x18,i==4,0);
    CHECK(follow.start_result==LINE_START_ACCEPTED);
    follow.route.index=FIELD_INDEX;
    /* The controller's measured odometry, not an assigned route state, drives
     * authorization/approach. A different pose anchor forces the far-gap path. */
    follow.route.start_x_cm=10000;follow.route.start_y_cm=10000;
    for(unsigned i=0;i<3000 && follow.odometry.distance_cm<170;++i)
        controller_tick(0x18,false,.08f);
    CHECK(follow.route.state==ROUTE_FOLLOW && follow.route.index==FIELD_INDEX);
    for(unsigned i=0;i<10 && follow.route.state!=ROUTE_EXECUTING;++i)
        controller_tick(0xff,false,.08f);
    CHECK(follow.route.state==ROUTE_EXECUTING && follow.route.turn_approaching);
    float origin=follow.route.turn_approach_origin_cm;
    for(unsigned i=0;i<400 && follow.route.turn_approaching;++i)
        controller_tick(0,false,.08f);
    CHECK(!follow.route.turn_approaching && follow.odometry.distance_cm-origin>=19);
    for(unsigned i=1;i<=80;++i) {
        controller_heading=sign*JUNCTION_TURN_TARGET_RAD*(float)i/80;
        controller_tick(0,false,.08f);
        CHECK(follow.state==LINE_JUNCTION && follow.route.state==ROUTE_EXECUTING);
        if(i<70) CHECK(sign*(follow.left_target_cm_s-follow.right_target_cm_s)>1);
    }
    CHECK(follow.route.turn_exit_search && follow.route.index==FIELD_INDEX);
}

static void controller_search_ok(void)
{
    CHECK(follow.state==LINE_JUNCTION && follow.stop_reason==LINE_STOP_NONE);
    CHECK(follow.route.state==ROUTE_EXECUTING && follow.route.turn_exit_search);
    CHECK(follow.route.index==FIELD_INDEX && !follow.route.line_exit_confirmed);
    CHECK(follow.left_target_cm_s>=0 && follow.right_target_cm_s>=0);
    CHECK(follow.left_target_cm_s<=search_speed+.001f);
    CHECK(follow.right_target_cm_s<=search_speed+.001f);
    CHECK(!follow.route.short_link_active);
    CHECK(!follow.pid.primed);
    NEAR(follow.pid.integral,0,.0001f);
    NEAR(follow.pid.derivative,0,.0001f);
}

static void test_controller(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        RouteStep rows[6];float sign=mirror?-1:1;
        controller_arm(rows,sign);controller_search_ok();
        uint32_t ms=follow.route.capture_line_ms;float cm=follow.route.capture_line_cm;
        /* Brief opposite graphic edges must yield identical search targets.
         * Keep both time and travel below the short-link edge capture window. */
        LineFollow saved=follow;GraySensor saved_gray=controller_gray;
        EncoderCounts saved_counts=encoder_counts;uint32_t saved_ms=controller_ms;
        float left[8],right[8];
        for(unsigned branch=0;branch<2;++branch) {
            follow=saved;controller_gray=saved_gray;encoder_counts=saved_counts;controller_ms=saved_ms;
            for(unsigned i=0;i<8;++i) {
                controller_tick(branch?0x80:0x01,false,.04f);controller_search_ok();
                if(!branch) {left[i]=follow.left_target_cm_s;right[i]=follow.right_target_cm_s;}
                else {NEAR(follow.left_target_cm_s,left[i],.001f);NEAR(follow.right_target_cm_s,right[i],.001f);}
            }
        }
        /* Hold a small positive/negative error long enough for yaw damping to
         * settle: positive current heading must request a left correction. */
        controller_heading=sign*JUNCTION_TURN_TARGET_RAD+.08f;
        for(unsigned i=0;i<35;++i) {controller_tick(0x23,false,.04f);controller_search_ok();}
        CHECK(follow.left_target_cm_s-follow.right_target_cm_s<-.1f);
        controller_heading=sign*JUNCTION_TURN_TARGET_RAD-.08f;
        for(unsigned i=0;i<35;++i) {controller_tick(0xff,false,.04f);controller_search_ok();}
        CHECK(follow.left_target_cm_s-follow.right_target_cm_s>.1f);
        CHECK(follow.route.capture_line_ms==ms);
        NEAR(follow.route.capture_line_cm,cm,.001f);
        /* Independently, sustained qualified edge evidence must hand over the
         * short link. Detailed interruptions/boundaries live in short_link_edge. */
        follow=saved;controller_gray=saved_gray;encoder_counts=saved_counts;controller_ms=saved_ms;
        controller_heading=sign*JUNCTION_TURN_TARGET_RAD;
        for(unsigned i=0;i<12;++i) {
            controller_tick(mirror?0x80:0x01,false,.06f);
            if(i<11) controller_search_ok();
        }
        CHECK(follow.route.index==FIELD_INDEX+1 && follow.route.state==ROUTE_EXECUTING);
        CHECK(follow.route.short_link_active && follow.route.turn_approaching);
        CHECK(!follow.route.turn_exit_search && follow.stop_reason==LINE_STOP_NONE);
        NEAR(follow.route.entry_heading,controller_heading,.0001f);
        NEAR(follow.route.action_start_heading,controller_heading,.0001f);
        /* A real accepted START, following an explicit stop, clears the latch. */
        line_follow_stop(&follow,LINE_STOP_REQUEST);
        for(unsigned i=0;i<5;++i) controller_tick(0x18,false,0);
        controller_tick(0x18,true,0);
        CHECK(follow.start_result==LINE_START_ACCEPTED);
        CHECK(!follow.route.turn_exit_search && follow.route.index==0);
    }
}

int main(int argc,char **argv)
{
    struct Test {const char *name;void (*run)(void);} tests[]={
        {"authorization",test_authorization},{"search",test_search},{"noise",test_noise},
        {"deadline",test_deadline},{"handoff",test_handoff},{"edge_line",test_edge_line_stable},
        {"geometry",test_geometry},
        {"reset",test_reset},{"controller",test_controller}
    };
    bool found=false;
    for(unsigned i=0;i<sizeof(tests)/sizeof(tests[0]);++i) {
        if(argc>1 && strcmp(argv[1],tests[i].name)!=0) continue;
        found=true;tests[i].run();
        printf("PASS pose_exit_search: %s (GRAY_INVERT_ENABLED=%d, checks=%u)\n",
            tests[i].name,GRAY_INVERT_ENABLED,checks);
    }
    CHECK(found);
    return 0;
}
