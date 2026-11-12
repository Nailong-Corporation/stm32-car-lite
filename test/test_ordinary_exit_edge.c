/* Upper-right transistor: replay only recorded navigation inputs from an
 * already-authorized index-12 search checkpoint. Later travel is synthetic;
 * neither sparse turn_trace nor the preceding lap is reconstructed. */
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
    uint32_t ms;
    float dt,h,d,vl,vr;
    uint16_t left,right;
    uint8_t input,filtered,prefilter,kind;
} FieldFrame;
#include "ordinary_field_trace.h"

typedef struct {
    RoutePlanner p;
    RouteStep rows[ROUTE_MAX_STEPS];
    float d;
    uint32_t ms;
} Fixture;
static GrayObservation observation(uint8_t mask)
{
    GraySensor s;gray_sensor_init(&s);GrayObservation o={0};
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        o=gray_sensor_update(&s,raw_for_line(mask),true,0);
    CHECK(o.line_mask==mask);return o;
}
static void search_checkpoint(RoutePlanner *p,size_t index,float d,float h,uint32_t ms)
{
    p->index=index;p->state=ROUTE_EXECUTING;p->failure=ROUTE_FAILURE_NONE;
    p->passing_junction=false;p->turn_approaching=false;
    p->short_link_tracking=p->short_link_active=false;
    p->phase_ms=p->last_sample_ms=ms;
    p->turn_exit_search=true;p->capture_line_ms=ms;p->capture_line_cm=d;
    p->entry_heading=p->action_start_heading=h-route_turn_target_rad(p);
    p->capture_line_seen=p->line_exit_confirmed=false;
    p->capture_line_samples=p->exit_count=0;p->exit_candidate_pending=false;
    p->short_exit_edge_side=p->short_exit_edge_samples=0;
    p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
    p->turn_capturing=p->component_recovery_active=false;
}
static void setup(Fixture *f,int sign)
{
    memset(f,0,sizeof(*f));CHECK(route_count==29);
    memcpy(f->rows,route,route_count*sizeof(route[0]));
    f->rows[12].angle_deg=(float)sign*90;
    route_init(&f->p,f->rows,route_count,NULL,NULL);route_start(&f->p,0,0);
    CHECK(f->p.valid);f->d=100;f->ms=100;
    search_checkpoint(&f->p,12,f->d,0,f->ms);route_set_speed(&f->p,10,10);
}
static void tick(Fixture *f,GrayObservation o,float ds,float h,uint32_t dt)
{
    f->d+=ds;f->ms+=dt;
    route_update_pose(&f->p,o,f->d,h,f->ms,10000,10000);
}
static void searching(const Fixture *f)
{
    CHECK(f->p.index==12 && f->p.state==ROUTE_EXECUTING && f->p.turn_exit_search);
    CHECK(!f->p.line_exit_confirmed && !f->p.next_segment_origin_valid);
}
static void captured(const Fixture *f)
{
    CHECK(f->p.index==12 && f->p.state==ROUTE_CLEARING && !f->p.turn_exit_search);
    CHECK(f->p.line_exit_confirmed && !f->p.short_link_active);
    CHECK(f->p.next_segment_origin_valid);
    NEAR(f->p.clear_cm,f->d,.0001f);NEAR(f->p.next_segment_origin_cm,f->d,.0001f);
}
static void window(Fixture *f,uint8_t mask)
{
    for(unsigned i=0;i<20;++i) {tick(f,observation(mask),.06f,0,5);searching(f);}
    tick(f,observation(mask),.06f,0,5);captured(f);
}
static void mirrors(void)
{
    const uint8_t edges[]={0x01,0x03,0x07,0x80,0xc0,0xe0,0x60,0x06};
    for(int sign=-1;sign<=1;sign+=2) for(unsigned e=0;e<sizeof(edges);++e) {
        Fixture f;setup(&f,sign);window(&f,edges[e]);
    }
}
static void fastcenter(void)
{
    const uint8_t centers[]={0x18,0x0c,0x30,0x1c,0x38};
    for(int sign=-1;sign<=1;sign+=2) for(unsigned e=0;e<sizeof(centers);++e) {
        Fixture f;setup(&f,sign);
        for(unsigned i=0;i<3;++i) {
            tick(&f,observation(centers[e]),.01f,0,5);
            if(i<2) searching(&f);else captured(&f);
        }
    }
    /* Position +/-3 remains an ordinary edge, not the short-link fast path. */
    for(unsigned e=0;e<2;++e) {
        Fixture f;setup(&f,-1);
        for(unsigned i=0;i<3;++i) {tick(&f,observation(e?0x70:0x0e),.2f,0,5);searching(&f);}
    }
}
static void same_side(void)
{
    for(int sign=-1;sign<=1;sign+=2) for(unsigned mirror=0;mirror<2;++mirror) {
        Fixture f;setup(&f,sign);
        for(unsigned i=0;i<21;++i) {
            uint8_t mask=i<7?0xe0:i<14?0x60:0x80;
            if(mirror) mask=i<7?0x07:i<14?0x06:0x01;
            tick(&f,observation(mask),.06f,0,5);
            if(i<20) searching(&f);else captured(&f);
        }
    }
}
static void interruption(unsigned kind)
{
    for(int sign=-1;sign<=1;sign+=2) {
        Fixture f;setup(&f,sign);
        for(unsigned i=0;i<20;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
        GrayObservation o=observation(0xe0);uint32_t dt=5;float h=0;
        switch(kind) {
        case 0:o=observation(0);break;
        case 1:o=observation(0xff);break;
        case 2:o=observation(0x81);break;
        case 3:o=observation(0xf0);break;
        case 4:dt=CONTROL_MAX_INTERVAL_MS+1;break;
        case 5:h=.3001f;break;
        case 6:h=-.3001f;break;
        case 7:o=observation(0x07);break;
        case 8:o.kind=GRAY_AMBIGUOUS;break;
        case 9:o.position=NAN;break;
        case 10:o.region_count=2;break;
        default:o.position=INFINITY;break;
        }
        tick(&f,o,.06f,h,dt);searching(&f);
        /* Returning from the opposite side must itself restart the window. */
        for(unsigned i=0;i<20;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
        tick(&f,observation(0xe0),.06f,0,5);captured(&f);
    }
}
static void alternating(void)
{
    Fixture f;setup(&f,-1);
    for(unsigned i=0;i<80;++i) {
        tick(&f,observation(i%2?0x07:0xe0),.06f,0,5);searching(&f);
    }
}
static void heading(void)
{
    for(int sign=-1;sign<=1;sign+=2) {
        Fixture f;setup(&f,sign);
        /* Exact inclusive boundary in an axis-zero frame. */
        for(unsigned i=0;i<21;++i) {
            tick(&f,observation(0xe0),.06f,(float)sign*.30f,5);
            if(i<20) searching(&f);else captured(&f);
        }
        /* Qualify every evidence frame, not just the confirming frame. */
        setup(&f,sign);
        for(unsigned i=0;i<21;++i) {
            tick(&f,observation(0xe0),.06f,i==1?(float)sign*.3001f:0,5);searching(&f);
        }
        /* Error is measured against entry+target, not zero/current capture h. */
        /* 0.4 exceeds the edge heading gate but keeps both mirror cases
         * inside the independent turn-limit protection at this checkpoint. */
        setup(&f,sign);f.p.entry_heading+=.4f;f.p.action_start_heading+=.4f;
        for(unsigned i=0;i<21;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
        for(unsigned i=0;i<21;++i) {
            tick(&f,observation(0xe0),.06f,.4f,5);
            if(i<20) searching(&f);else captured(&f);
        }
    }
}
static void nan_heading(void)
{
    Fixture f;setup(&f,-1);
    tick(&f,observation(0xe0),.1f,NAN,5);
    CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_INVALID);
    CHECK(!f.p.line_exit_confirmed && f.p.index==12);
}
static void minimum(void)
{
    Fixture f;setup(&f,-1);
    for(unsigned i=0;i<30;++i) {tick(&f,observation(0xe0),0,0,5);searching(&f);}
    tick(&f,observation(0xe0),.499f,0,5);searching(&f);
    tick(&f,observation(0xe0),.002f,0,5);captured(&f);
    setup(&f,-1);
    for(unsigned i=0;i<20;++i) {tick(&f,observation(0xe0),.2f,0,5);searching(&f);}
    tick(&f,observation(0xe0),0,0,5);captured(&f);
    /* 15 ms adjacent samples: at 90 ms still searching; 105 ms captures. */
    setup(&f,-1);
    for(unsigned i=0;i<7;++i) {tick(&f,observation(0xe0),.2f,0,15);searching(&f);}
    tick(&f,observation(0xe0),.2f,0,15);captured(&f);
    /* Even pre-aged time/travel evidence cannot bypass the 3-sample floor. */
    setup(&f,-1);tick(&f,observation(0xe0),0,0,5);
    f.p.exit_candidate_ms=f.ms-100;f.p.exit_candidate_cm=f.d-.6f;
    tick(&f,observation(0xe0),0,0,5);searching(&f);
    tick(&f,observation(0xe0),0,0,5);captured(&f);
}
static void priority(void)
{
    for(unsigned edge=0;edge<2;++edge) for(unsigned kind=0;kind<4;++kind) {
        Fixture f;setup(&f,-1);uint8_t mask=edge?0xe0:0x18;
        for(unsigned i=0;i<(edge?20U:2U);++i) tick(&f,observation(mask),.06f,0,5);
        if(kind==0) f.p.capture_line_ms=f.ms+5-JUNCTION_EXIT_SEARCH_TIMEOUT_MS;
        if(kind==1) f.p.capture_line_cm=f.d+.06f-JUNCTION_EXIT_SEARCH_MAX_CM;
        if(kind==2) f.p.capture_line_ms=f.ms+6-JUNCTION_EXIT_SEARCH_TIMEOUT_MS;
        if(kind==3) f.p.capture_line_cm=f.d+.061f-JUNCTION_EXIT_SEARCH_MAX_CM;
        tick(&f,observation(mask),.06f,0,5);
        if(kind<2) {
            CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
            CHECK(f.p.index==12 && !f.p.line_exit_confirmed && !f.p.next_segment_origin_valid);
        } else captured(&f);
    }
    /* Explicit links retain spatial priority over an otherwise mature edge. */
    for(unsigned kind=0;kind<4;++kind) {
        Fixture f;setup(&f,-1);search_checkpoint(&f.p,8,f.d,0,f.ms);
        f.p.short_link_tracking=true;f.p.short_link_heading=0;
        f.p.short_link_last_cm=f.d;f.p.short_link_last_heading=0;
        f.p.short_link_forward_cm=17;f.p.short_link_lateral_cm=9;
        for(unsigned i=0;i<10;++i) tick(&f,observation(0xe0),.06f,0,5);
        if(kind==0) f.p.short_link_forward_cm=20.001f-.06f;
        if(kind==1) f.p.short_link_lateral_cm=14.001f;
        if(kind==2) f.p.capture_line_ms=f.ms+5-JUNCTION_EXIT_SEARCH_TIMEOUT_MS;
        if(kind==3) f.p.capture_line_cm=f.d+.06f-JUNCTION_EXIT_SEARCH_MAX_CM;
        tick(&f,observation(0xe0),.06f,0,5);
        CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
        CHECK(f.p.index==8 && !f.p.short_link_active);
    }
}
static void short_unchanged(void)
{
    for(unsigned fast=0;fast<2;++fast) for(int sign=-1;sign<=1;sign+=2) {
        Fixture f;setup(&f,sign);f.rows[8].angle_deg=(float)sign*90;
        search_checkpoint(&f.p,8,f.d,0,f.ms);
        f.p.short_link_tracking=true;f.p.short_link_heading=0;
        f.p.short_link_last_cm=f.d;f.p.short_link_last_heading=0;
        f.p.short_link_forward_cm=17;f.p.short_link_lateral_cm=9;
        for(unsigned i=0;i<(fast?3U:11U);++i) {
            tick(&f,observation(fast?0x70:0xe0),.06f,0,5);
            if(i<(fast?2U:10U)) CHECK(f.p.index==8 && f.p.turn_exit_search);
        }
        CHECK(f.p.index==9 && f.p.short_link_active && f.p.turn_approaching);
        CHECK(!f.p.turn_exit_search);
    }
}

static LineFollow car;
static GraySensor sensor;
static EncoderCounts counts;
static uint32_t now;
static float imu_heading;
static void controller_tick(uint8_t mask,bool start)
{
    GrayObservation o=gray_sensor_update(&sensor,raw_for_line(mask),
        line_follow_have_recent_position(&car,now),car.reliable_position);
    line_follow_update_heading(&car,o,counts,now,.005f,start,true,imu_heading);
}
static void controller_init(void)
{
    OdometryCalibration c={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV,RIGHT_COUNTS_PER_WHEEL_REV,WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN,ENCODER_RIGHT_SIGN,true};
    line_follow_init(&car,c,route,route_count,NULL,NULL);
    gray_sensor_init(&sensor);counts=(EncoderCounts){30000,30000};now=0;imu_heading=0;
    for(unsigned i=0;i<6;++i) {now+=5;controller_tick(0x18,i==5);}
    CHECK(car.start_result==LINE_START_ACCEPTED);
    CHECK(route_count==29 && route[12].segment_length_cm==215);
    CHECK(route[13].junction_count==2 && route[13].segment_length_cm==95);
    /* Search is restored from a recorded checkpoint below; its preceding
     * approach distance may be tuned in the live table. */
    CHECK(route[13].angle_deg==-90 && route[13].turn_approach_cm>0);
    CHECK(route[13].short_link_cm==0 && !route[13].corner_arc_enabled);
}
static void synthetic_tick(uint8_t mask)
{
    counts.left=(uint16_t)(counts.left+ENCODER_LEFT_SIGN*6);
    counts.right=(uint16_t)(counts.right+ENCODER_RIGHT_SIGN*6);
    now+=5;controller_tick(mask,false);
    CHECK(car.state!=LINE_STOPPED && car.route.failure==ROUTE_FAILURE_NONE);
    CHECK(car.speed.fault==SPEED_FAULT_NONE && car.heading_source==HEADING_IMU);
}
static void center_until(float progress)
{
    unsigned n=0;
    while(car.odometry.distance_cm-car.route.origin_cm<progress && n++<1500) {
        synthetic_tick(0x18);
        CHECK(car.route.index==13 && !car.route.turn_approaching);
        CHECK(car.route.state!=ROUTE_EXECUTING && car.route.state!=ROUTE_BRAKING);
    }
    CHECK(n<1500);
}
static void synthetic_continuation(float capture_d)
{
    /* Prescribed GPIO/encoder/IMU continuation, never recorded post-stop data. */
    unsigned n=0;
    while(car.route.index==12 && n++<40) {
        synthetic_tick(0x18);
        if(car.odometry.distance_cm-capture_d<ROUTE_CLEAR_POSE_CM)
            CHECK(car.route.index==12 && car.route.state==ROUTE_CLEARING);
    }
    CHECK(n<40 && car.route.index==13 && car.route.state==ROUTE_FOLLOW);
    NEAR(car.route.origin_cm,capture_d,.004f);
    CHECK(car.odometry.distance_cm-capture_d>=2 && car.odometry.distance_cm-capture_d<2.1f);
    printf("synthetic clearance index=13 travel=%.5f origin=%.5f\n",
        (double)(car.odometry.distance_cm-capture_d),(double)car.route.origin_cm);
    center_until(15);
    float first=0;
    for(unsigned i=0;i<8;++i) {
        synthetic_tick(0x1f);
        if(car.observation.line_mask==0x1f) {
            if(!first) first=car.odometry.distance_cm;
            CHECK(route_bar_hold_active(&car.route,car.odometry.distance_cm));
            CHECK(!car.pid.primed);
        }
        CHECK(car.route.index==13 && !car.route.turn_approaching);
        CHECK(!route_target_ready(&car.route,car.odometry.distance_cm,false));
    }
    CHECK(first>0 && car.route.junctions_seen==1);
    CHECK(route_bar_hold_active(&car.route,car.odometry.distance_cm));
    while(car.odometry.distance_cm-first<route[13].turn_approach_cm-.2f) {
        synthetic_tick(0x07);
        CHECK(car.route.index==13 && !car.route.turn_approaching);
        CHECK(route_bar_hold_active(&car.route,car.odometry.distance_cm) && !car.pid.primed);
        CHECK(car.left_target_cm_s>=0 && car.right_target_cm_s>=0);
        CHECK(fabsf(car.left_target_cm_s-car.right_target_cm_s)<1.0f);
    }
    /* A second early symbol satisfies count=2, still cannot override distance. */
    center_until(40);
    for(unsigned i=0;i<8;++i) synthetic_tick(0xff);
    CHECK(car.route.junctions_seen==2 && car.route.passing_junction);
    CHECK(!route_target_ready(&car.route,car.odometry.distance_cm,false));
    CHECK(!car.route.turn_approaching && car.route.index==13);
    float gate=95-ROUTE_GATE_LOOKAHEAD_CM;
    center_until(gate+3);
    CHECK(route_target_ready(&car.route,car.odometry.distance_cm,false));
    CHECK(car.route.state==ROUTE_FOLLOW && !car.route.turn_approaching);
    float corner_first=0;
    for(unsigned i=0;i<8;++i) {
        synthetic_tick(0xff);
        if(car.observation.line_mask==0xff && !corner_first) corner_first=car.odometry.distance_cm;
    }
    CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(route_current_action(&car.route)==LEFT && car.route.index==13);
    /* 2026-11-11 special case (user-authorized): this resistor-then-corner row
     * places the pivot on the geometric corner instead of 9 cm after the
     * confirmation, so the exit line is not missed. */
    float corner_cm=car.route.origin_cm+route[13].segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM;
    NEAR(car.route.turn_approach_origin_cm,car.route.entry_cm,.004f);
    NEAR(car.route.turn_approach_cm,corner_cm-car.route.entry_cm,.02f);
    while(car.route.turn_approaching) {
        synthetic_tick(0x07);CHECK(!car.pid.primed);
    }
    float traveled=car.odometry.distance_cm-car.route.turn_approach_origin_cm;
    CHECK(traveled>=car.route.turn_approach_cm-.05f && traveled<car.route.turn_approach_cm+.3f);
    CHECK(car.odometry.distance_cm-corner_cm>-0.3f && car.odometry.distance_cm-corner_cm<0.3f);
    CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<car.right_target_cm_s);
    printf("synthetic row13: early Q16 + symbol passed; pivot at corner=%.5f "
        "approach=%.5f left targets=%.3f/%.3f\n",(double)(corner_cm-capture_d),
        (double)traveled,(double)car.left_target_cm_s,(double)car.right_target_cm_s);
}
static void synthetic(void)
{
    controller_init();float d=100;
    car.odometry.distance_cm=d;car.odometry.x_cm=10000;car.odometry.y_cm=10000;
    car.odometry.left_speed_cm_s=car.odometry.right_speed_cm_s=16;
    car.state=LINE_JUNCTION;car.startup_elapsed_s=1;
    search_checkpoint(&car.route,12,d,0,now);
    car.route.state=ROUTE_CLEARING;car.route.turn_exit_search=false;
    car.route.line_exit_confirmed=true;car.route.line_exit_heading_rad=0;
    car.route.clear_cm=car.route.next_segment_origin_cm=d;
    car.route.next_segment_origin_valid=true;car.route.next_segment_ms=now;
    synthetic_continuation(d);
}
static void field_replay(void)
{
    controller_init();const FieldFrame *first=&field[0];
    CHECK(sizeof(field)/sizeof(field[0])==128);
    search_checkpoint(&car.route,12,first->d,first->h,first->ms-5);
    restore_field_route(&car.route);
    car.route.last_sample_ms=first->ms-5;
    car.odometry.distance_cm=first->d;car.odometry.heading_rad=first->h;
    car.odometry.left_speed_cm_s=first->vl;car.odometry.right_speed_cm_s=first->vr;
    /* Convert the recorded stop axle pose back into local START coordinates,
     * then undo only the recorded chord increments to locate the checkpoint. */
    float x=car.route.pose_axle_x_cm-car.route.start_x_cm;
    float y=car.route.pose_axle_y_cm-car.route.start_y_cm;
    float a=car.route.start_heading_rad;
    car.odometry.x_cm=x*cosf(a)+y*sinf(a);
    car.odometry.y_cm=-x*sinf(a)+y*cosf(a);
    for(unsigned i=127;i>0;--i) {
        float half=.5f*(field[i].h-field[i-1].h);
        float chord=fabsf(half)<.00001f?1:sinf(half)/half;
        float mid=.5f*(field[i].h+field[i-1].h),ds=field[i].d-field[i-1].d;
        car.odometry.x_cm-=ds*chord*cosf(mid);car.odometry.y_cm-=ds*chord*sinf(mid);
    }
    /* Frame 0 establishes counts at the checkpoint; no invented predecessor.
     * primed=false retains seeded wheel speeds/distance on that baseline frame. */
    car.odometry.primed=false;car.state=LINE_JUNCTION;car.startup_elapsed_s=1;
    car.last_reliable_ms=43278;car.abnormal=true;
    car.abnormal_origin_cm=car.route.entry_cm;car.hold_heading_rad=first->h;
    gray_sensor_init(&sensor);
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        (void)gray_sensor_update(&sensor,raw_for_line(first->input),false,0);
    float capture_d=0;unsigned inputs=0;
    for(unsigned i=0;i<128;++i) {
        const FieldFrame *s=&field[i];now=s->ms;imu_heading=s->h;
        counts=(EncoderCounts){s->left,s->right};controller_tick(s->input,false);++inputs;
        CHECK(car.sample_ms==s->ms && car.sample_counts.left==s->left && car.sample_counts.right==s->right);
        CHECK(car.observation.raw_mask==raw_for_line(s->input));
        CHECK(car.observation.line_mask==s->filtered && car.observation.prefilter_mask==s->prefilter);
        CHECK((unsigned)car.observation.kind==s->kind);
        NEAR(car.odometry.distance_cm,s->d,.004f);NEAR(car.odometry.heading_rad,s->h,.00001f);
        NEAR(car.odometry.left_speed_cm_s,s->vl,.004f);NEAR(car.odometry.right_speed_cm_s,s->vr,.004f);
        CHECK(car.speed.fault==SPEED_FAULT_NONE && car.heading_source==HEADING_IMU);
        if(now<45228) {
            CHECK(car.route.index==12 && car.route.turn_exit_search && !car.route.line_exit_confirmed);
            CHECK(!car.pid.primed && car.route.capture_line_ms==44523);
            CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<=16.001f);
            CHECK(car.right_target_cm_s>=0 && car.right_target_cm_s<=16.001f);
        } else if(now==45228 && car.route.state==ROUTE_CLEARING) {
            capture_d=car.odometry.distance_cm;
            CHECK(car.route.index==12 && car.route.line_exit_confirmed && !car.route.turn_exit_search);
            NEAR(capture_d,1471.32507f,.004f);
            printf("field capture=%u mask=0x%02x position=%.1f d=%.5f edge_age=100 "
                "edge_travel=%.5f search_age=%u search_travel=%.5f time_left=%u distance_left=%.5f\n",
                now,car.observation.line_mask,(double)car.observation.position,(double)capture_d,
                (double)(capture_d-1469.74377f),now-44523,(double)(capture_d-1460.32153f),
                1200-(now-44523),(double)(12-(capture_d-1460.32153f)));
        }
        if(car.state==LINE_STOPPED) {
            CHECK(now==45293 && car.route.index==12 && car.stop_reason==LINE_STOP_ROUTE);
            CHECK(car.route.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
            printf("field missed edge: stop=%u d=%.5f search_age=%u search_travel=%.5f "
                "edge_age=%u edge_travel=%.5f\n",now,(double)car.odometry.distance_cm,
                now-car.route.capture_line_ms,(double)(car.odometry.distance_cm-car.route.capture_line_cm),
                now-car.route.exit_candidate_ms,(double)(car.odometry.distance_cm-car.route.exit_candidate_cm));
        } else CHECK(car.stop_reason==LINE_STOP_NONE);
    }
    printf("field matched %u/128 recorded GPIO/filter/count/IMU/distance/speed frames; first=%u last=%u\n",
        inputs,field[0].ms,field[127].ms);
    CHECK(capture_d>0 && car.state!=LINE_STOPPED);
    CHECK(car.route.index==12 && car.route.state==ROUTE_CLEARING);
    synthetic_continuation(capture_d);
}
int main(int argc,char **argv)
{
    if(argc!=2) return 2;
    case_name=argv[1];
    if(!strcmp(case_name,"field")) field_replay();
    else if(!strcmp(case_name,"synthetic")) synthetic();
    else if(!strcmp(case_name,"mirrors")) mirrors();
    else if(!strcmp(case_name,"fastcenter")) fastcenter();
    else if(!strcmp(case_name,"same_side")) same_side();
    else if(!strcmp(case_name,"minimum")) minimum();
    else if(!strcmp(case_name,"heading")) heading();
    else if(!strcmp(case_name,"nan_heading")) nan_heading();
    else if(!strcmp(case_name,"priority")) priority();
    else if(!strcmp(case_name,"short_unchanged")) short_unchanged();
    else if(!strcmp(case_name,"alternating")) alternating();
    else if(!strncmp(case_name,"break",5)) interruption((unsigned)strtoul(case_name+5,NULL,10));
    else return 2;
    printf("PASS ordinary_exit_edge %s polarity=%d checks=%u\n",case_name,GRAY_INVERT_ENABLED,checks);
    return 0;
}
