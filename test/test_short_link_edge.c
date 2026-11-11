/* New Q13 evidence: navigation_trace is raw input only from 32313 ms onward.
 * Earlier 20 ms turn_trace samples are not expanded into invented GPIO frames.
 * Search checkpoints test the exit contract, not the preceding complete lap. */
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
    uint32_t ms;
    float h,d,vl,vr;
    uint16_t left,right;
    uint8_t input,filtered;
} FieldFrame;
#include "edge_field_trace.h"

typedef struct {RoutePlanner p;RouteStep rows[ROUTE_MAX_STEPS];float d,h;uint32_t ms;} Fixture;

static void checkpoint(RoutePlanner *p,float d,float axis,float h,uint32_t ms)
{
    p->index=8;p->state=ROUTE_EXECUTING;p->failure=ROUTE_FAILURE_NONE;
    p->junctions_seen=3;p->passing_junction=false;p->turn_approaching=false;
    p->short_link_tracking=true;p->short_link_active=false;p->short_link_heading=axis;
    p->entry_heading=p->action_start_heading=axis+JUNCTION_TURN_TARGET_RAD;
    p->short_link_last_cm=d;p->short_link_last_heading=h;
    p->phase_ms=p->short_link_ms=p->last_sample_ms=ms;
    p->turn_exit_search=true;p->capture_line_ms=ms;p->capture_line_cm=d;
    p->capture_line_seen=p->line_exit_confirmed=false;
    p->capture_line_samples=p->exit_count=0;p->exit_candidate_pending=false;
    p->short_link_forward_cm=17;p->short_link_lateral_cm=9;
    p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
}
static float remaining(const RoutePlanner *p)
{
    return p->steps[9].short_link_cm-fmaxf(WHEEL_TRACK_CM*.5f,fabsf(p->short_link_lateral_cm))-
        p->short_link_forward_cm;
}
static GrayObservation observation(uint8_t mask)
{
    GraySensor s;gray_sensor_init(&s);GrayObservation o={0};
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        o=gray_sensor_update(&s,raw_for_line(mask),true,0);
    CHECK(o.line_mask==mask);return o;
}
static void setup(Fixture *f,int sign)
{
    memset(f,0,sizeof(*f));CHECK(route_count<=ROUTE_MAX_STEPS);
    memcpy(f->rows,route,route_count*sizeof(route[0]));
    f->rows[8].angle_deg=f->rows[9].angle_deg=(float)sign*90;
    route_init(&f->p,f->rows,route_count,NULL,NULL);route_start(&f->p,0,0);
    CHECK(f->p.valid);f->d=100;f->ms=100;
    checkpoint(&f->p,f->d,0,0,f->ms);
    f->p.entry_heading=f->p.action_start_heading=-(float)sign*JUNCTION_TURN_TARGET_RAD;
    route_set_speed(&f->p,10,10);
}
static void tick(Fixture *f,GrayObservation o,float ds,float h,uint32_t dt)
{
    f->d+=ds;f->h=h;f->ms+=dt;
    route_update_pose(&f->p,o,f->d,h,f->ms,10000,10000);
}
static void searching(const Fixture *f)
{
    CHECK(f->p.index==8 && f->p.state==ROUTE_EXECUTING && f->p.turn_exit_search);
    CHECK(!f->p.line_exit_confirmed && !f->p.short_link_active);
}
static void captured(const Fixture *f)
{
    CHECK(f->p.index==9 && f->p.state==ROUTE_EXECUTING && f->p.short_link_active);
    CHECK(f->p.turn_approaching && !f->p.turn_exit_search);
    NEAR(f->p.entry_heading,0,.0001f);NEAR(f->p.action_start_heading,0,.0001f);
    NEAR(f->p.turn_approach_cm-(f->d-f->p.turn_approach_origin_cm),remaining(&f->p),.002f);
}
static void window(Fixture *f,uint8_t mask)
{
    for(unsigned i=0;i<10;++i) {tick(f,observation(mask),.06f,0,5);searching(f);}
    tick(f,observation(mask),.06f,0,5);captured(f);
}
static void mirrors(void)
{
    const uint8_t edges[]={0x01,0x03,0x07,0x80,0xc0,0xe0};
    for(int sign=-1;sign<=1;sign+=2) for(unsigned e=0;e<sizeof(edges);++e) {
        Fixture f;setup(&f,sign);window(&f,edges[e]);
    }
    /* Shape/position can move within the same side, matching 07 -> 03 -> 01. */
    for(unsigned mirror=0;mirror<2;++mirror) {
        Fixture f;setup(&f,-1);
        for(unsigned i=0;i<11;++i) {
            uint8_t mask=i<3?0x07:i<7?0x03:0x01;
            if(mirror) mask=i<3?0xe0:i<7?0xc0:0x80;
            tick(&f,observation(mask),.06f,0,5);
            if(i<10) searching(&f);else captured(&f);
        }
    }
}
static void fast(void)
{
    for(int sign=-1;sign<=1;sign+=2) for(unsigned side=0;side<2;++side) {
        Fixture f;setup(&f,sign);
        for(unsigned i=0;i<3;++i) {
            tick(&f,observation(side?0x0e:0x70),.02f,0,5);
            if(i<2) {searching(&f);CHECK(f.p.exit_count==i+1);} else captured(&f);
        }
    }
}
static void interruptions(void)
{
    for(int sign=-1;sign<=1;sign+=2) for(unsigned kind=0;kind<11;++kind) {
        Fixture f;setup(&f,sign);
        for(unsigned i=0;i<10;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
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
        default:o.region_count=2;break;
        }
        tick(&f,o,.06f,h,dt);searching(&f);
        /* Ten following frames cannot reuse the old window (side change back
         * restarts it as well); the eleventh is a complete fresh window. */
        for(unsigned i=0;i<10;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
        tick(&f,observation(0xe0),.06f,0,5);captured(&f);
    }
    Fixture f;setup(&f,-1);
    for(unsigned i=0;i<40;++i) {
        tick(&f,observation(i%2?0x07:0xe0),.06f,0,5);searching(&f);
    }
}
static void priority(void)
{
    for(unsigned kind=0;kind<6;++kind) {
        Fixture f;setup(&f,-1);
        for(unsigned i=0;i<10;++i) tick(&f,observation(0xe0),.06f,0,5);
        if(kind==0) f.p.capture_line_ms=f.ms+5-JUNCTION_EXIT_SEARCH_TIMEOUT_MS;
        if(kind==1) f.p.capture_line_cm=f.d+.06f-JUNCTION_EXIT_SEARCH_MAX_CM;
        if(kind==2) f.p.short_link_forward_cm=20.001f-.06f;
        if(kind==3) f.p.short_link_lateral_cm=14.001f;
        if(kind==4) f.p.short_link_forward_cm=20-.06f; /* exactly 1 cm remains */
        if(kind==5) {f.p.short_link_lateral_cm=14;f.p.short_link_forward_cm=15-.06f;}
        tick(&f,observation(0xe0),.06f,0,5);
        if(kind<4) {
            CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
            CHECK(f.p.index==8 && !f.p.short_link_active && !f.p.line_exit_confirmed);
        } else {captured(&f);NEAR(remaining(&f.p),1,.001f);}
    }
    /* A heading error on either early evidence frame cannot be banked. */
    for(unsigned bad=0;bad<2;++bad) {
        Fixture f;setup(&f,-1);
        for(unsigned i=0;i<11;++i) {
            tick(&f,observation(0xe0),.06f,i==bad?.3001f:0,5);searching(&f);
        }
    }
}
static void minimum(void)
{
    /* Time and distance are both necessary; the 3-frame floor also applies
     * when elapsed time and travel are large in sparse but adjacent samples. */
    Fixture f;setup(&f,-1);
    for(unsigned i=0;i<20;++i) {tick(&f,observation(0xe0),0,0,5);searching(&f);}
    tick(&f,observation(0xe0),.5f,0,5);captured(&f);
    setup(&f,-1);
    tick(&f,observation(0xe0),0,0,5);
    tick(&f,observation(0xe0),.6f,0,5);searching(&f);
    for(unsigned i=0;i<8;++i) {tick(&f,observation(0xe0),0,0,5);searching(&f);}
    tick(&f,observation(0xe0),0,0,5);captured(&f);
    /* Continuous 15 ms sampling: 4 frames give 45 ms, fifth gives 60 ms. */
    setup(&f,-1);
    for(unsigned i=0;i<4;++i) {tick(&f,observation(0xe0),.2f,0,15);searching(&f);}
    tick(&f,observation(0xe0),.2f,0,15);captured(&f);
    for(int sign=-1;sign<=1;sign+=2) {
        setup(&f,sign);
        for(unsigned i=0;i<11;++i) {
            tick(&f,observation(0xe0),.06f,(float)sign*.30f,5);
            if(i<10) searching(&f);else captured(&f);
        }
    }
}
static void scope(void)
{
    for(unsigned mode=0;mode<3;++mode) {
        Fixture f;setup(&f,-1);
        if(mode==0) f.p.short_link_tracking=false;
        if(mode==1) {f.rows[9].short_link_cm=0;f.p.short_link_forward_cm=-20;}
        if(mode==2) f.p.count=9;
        for(unsigned i=0;i<11;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
        /* Ordinary search requires 100 ms AND 0.5 cm: the 50 ms short-link
         * edge window above must not capture an ordinary exit. */
        CHECK(f.ms-f.p.exit_candidate_ms==50);
        CHECK(f.d-f.p.exit_candidate_cm>=0.5f);
        for(unsigned i=0;i<9;++i) {tick(&f,observation(0xe0),.06f,0,5);searching(&f);}
        CHECK(f.ms-f.p.exit_candidate_ms==95);
        tick(&f,observation(0xe0),.06f,0,5);
        CHECK(f.p.index==8 && f.p.state==ROUTE_CLEARING && f.p.line_exit_confirmed);
    }
}

static LineFollow car;
static GraySensor sensor;
static EncoderCounts counts;
static uint32_t now;
static float heading;
static void controller_tick(uint8_t mask,bool start)
{
    GrayObservation o=gray_sensor_update(&sensor,raw_for_line(mask),
        line_follow_have_recent_position(&car,now),car.reliable_position);
    line_follow_update_heading(&car,o,counts,now,.005f,start,true,heading);
}
static void field_replay(void)
{
    CHECK(route[8].angle_deg==-90 && route[9].angle_deg==-90);
    CHECK(route[9].short_link_cm==30 && route[9].turn_approach_cm==14);
    OdometryCalibration c={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV,RIGHT_COUNTS_PER_WHEEL_REV,WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN,ENCODER_RIGHT_SIGN,true};
    line_follow_init(&car,c,route,route_count,NULL,NULL);
    gray_sensor_init(&sensor);counts=(EncoderCounts){30000,30000};
    for(unsigned i=0;i<6;++i) {now+=5;controller_tick(0x18,i==5);}
    CHECK(car.start_result==LINE_START_ACCEPTED);
    const FieldFrame *first=&field[0];
    now=first->ms;heading=first->h;counts=(EncoderCounts){first->left,first->right};
    car.odometry.previous=counts;car.odometry.distance_cm=first->d;
    car.odometry.heading_rad=heading;
    car.odometry.left_speed_cm_s=first->vl;car.odometry.right_speed_cm_s=first->vr;
    car.odometry.x_cm=car.odometry.y_cm=10000;car.state=LINE_JUNCTION;
    checkpoint(&car.route,first->d,field_short_link_heading,first->h,first->ms);
    car.route.entry_heading=car.route.action_start_heading=field_entry_heading;
    car.route.capture_line_ms=32173;car.route.capture_line_cm=field_capture_line_cm;
    car.route.phase_ms=car.route.short_link_ms=31313;
    float forward=field_short_link_forward_cm,lateral=field_short_link_lateral_cm;
    for(unsigned i=127;i>0;--i) {
        float half=.5f*(field[i].h-field[i-1].h);
        float chord=fabsf(half)<.0001f?1:sinf(half)/half;
        float a=.5f*(field[i].h+field[i-1].h)-field_short_link_heading;
        float ds=field[i].d-field[i-1].d;
        forward-=ds*chord*cosf(a);lateral-=ds*chord*sinf(a);
    }
    car.route.short_link_forward_cm=forward;car.route.short_link_lateral_cm=lateral;
    gray_sensor_init(&sensor);
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        (void)gray_sensor_update(&sensor,raw_for_line(first->input),false,0);
    float capture_d=0,capture_remaining=0;
    for(unsigned i=1;i<128;++i) {
        const FieldFrame *s=&field[i];now=s->ms;heading=s->h;
        counts=(EncoderCounts){s->left,s->right};controller_tick(s->input,false);
        NEAR(car.odometry.distance_cm,s->d,.004f);
        CHECK(car.observation.line_mask==s->filtered);
        if(car.state==LINE_STOPPED) {
            CHECK(now==32948 && car.stop_reason==LINE_STOP_ROUTE);
            CHECK(car.route.failure==ROUTE_FAILURE_EXIT_RECAPTURE && car.route.index==8);
            NEAR(car.route.short_link_forward_cm,field_short_link_forward_cm,.004f);
            NEAR(car.route.short_link_lateral_cm,field_short_link_lateral_cm,.004f);
            printf("field missed edge: stop=%u search_age=%u travel=%.5f remaining=%.5f\n",
                now,now-car.route.capture_line_ms,
                (double)(car.odometry.distance_cm-car.route.capture_line_cm),
                (double)remaining(&car.route));
        } else CHECK(car.stop_reason==LINE_STOP_NONE);
        CHECK(car.speed.fault==SPEED_FAULT_NONE && car.heading_source==HEADING_IMU);
        if(now<32938) {
            CHECK(car.route.index==8 && car.route.turn_exit_search && !car.route.line_exit_confirmed);
            CHECK(!car.route.short_link_active && car.route.capture_line_ms==32173);
            CHECK(!car.pid.primed);
            CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<=16.001f);
            CHECK(car.right_target_cm_s>=0 && car.right_target_cm_s<=16.001f);
        } else if(now==32938 && car.route.index==9) {
            CHECK(car.route.short_link_active && !car.route.turn_exit_search);
            capture_d=car.odometry.distance_cm;capture_remaining=remaining(&car.route);
            CHECK(capture_remaining>2.4f && capture_remaining<2.5f);
            NEAR(car.route.entry_heading,field_short_link_heading,.0001f);
            NEAR(car.route.action_start_heading,field_short_link_heading,.0001f);
            printf("field capture=%u mask=0x%02x position=%.1f d=%.5f remaining=%.5f heading_error=%.5f\n",
                now,car.observation.line_mask,(double)car.observation.position,(double)capture_d,
                (double)capture_remaining,(double)fabsf(heading-field_short_link_heading));
        }
    }
    CHECK(capture_d>0 && car.state!=LINE_STOPPED);
    /* All 128 frames are consumed. The following travel is explicitly synthetic,
     * checking that the short remaining distance is not restarted as 14 cm. */
    unsigned frames=0;
    while(car.route.turn_approaching && frames++<50) {
        counts.left=(uint16_t)(counts.left+ENCODER_LEFT_SIGN*6);
        counts.right=(uint16_t)(counts.right+ENCODER_RIGHT_SIGN*6);
        now+=5;controller_tick(0xe0,false);
        CHECK(car.state!=LINE_STOPPED && car.route.index==9);
    }
    CHECK(frames<50 && !car.route.turn_approaching);
    NEAR(car.odometry.distance_cm-capture_d,capture_remaining,.12f);
    CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<car.right_target_cm_s);
    printf("field 128 frames + synthetic approach=%.5f targets=%.3f/%.3f\n",
        (double)(car.odometry.distance_cm-capture_d),(double)car.left_target_cm_s,
        (double)car.right_target_cm_s);
    /* Continue the second left pivot and its actual exit contract using
     * prescribed IMU/wheel inputs. This is not recorded post-stop behaviour. */
    float start=heading,finish=car.route.entry_heading-JUNCTION_TURN_TARGET_RAD;
    for(unsigned i=1;i<=160;++i) {
        counts.right=(uint16_t)(counts.right+ENCODER_RIGHT_SIGN*10);
        heading=start+(finish-start)*(float)i/160;
        now+=5;controller_tick(0,false);
        CHECK(car.state!=LINE_STOPPED && car.route.index==9);
        CHECK(car.route.failure==ROUTE_FAILURE_NONE);
    }
    CHECK(car.route.turn_exit_search && car.route.index==9);
    for(unsigned i=0;i<60 && car.route.index==9;++i) {
        counts.left=(uint16_t)(counts.left+ENCODER_LEFT_SIGN*6);
        counts.right=(uint16_t)(counts.right+ENCODER_RIGHT_SIGN*6);
        now+=5;controller_tick(0x18,false);
        CHECK(car.state!=LINE_STOPPED && car.route.failure==ROUTE_FAILURE_NONE);
    }
    CHECK(car.route.index==10 && car.route.state==ROUTE_FOLLOW && car.state==LINE_TRACKING);
    printf("synthetic second left exit heading=%.5f index=%zu TRACKING\n",
        (double)car.odometry.heading_rad,car.route.index);
}
int main(int argc,char **argv)
{
    CHECK(argc==2);
    if(!strcmp(argv[1],"field")) field_replay();
    else if(!strcmp(argv[1],"mirrors")) mirrors();
    else if(!strcmp(argv[1],"fast")) fast();
    else if(!strcmp(argv[1],"interruptions")) interruptions();
    else if(!strcmp(argv[1],"priority")) priority();
    else if(!strcmp(argv[1],"scope")) scope();
    else if(!strcmp(argv[1],"minimum")) minimum();
    else CHECK(false);
    printf("PASS short_link_edge %s polarity=%d checks=%u\n",argv[1],GRAY_INVERT_ENABLED,checks);
    return 0;
}
