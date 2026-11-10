/* Search checkpoints only: no fabricated node/exit authorization before replay.
 * The runner decodes all 128 archived frames; controller replay uses raw GPIO,
 * encoder counts and IMU, while route cases isolate individual evidence frames. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !POSE_NAV_ENABLED || !MPU6050_ENABLED
#error "Requires pose navigation and IMU input"
#endif

static unsigned checks;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr,"ASSERTION %s:%d: %s\n",__func__,__LINE__,#x); exit(1); \
} } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))

typedef struct {
    uint32_t ms;
    float h,d,vl,vr;
    uint16_t left,right;
    uint8_t input,filtered;
} FieldFrame;
#include "field_trace.h"

static void checkpoint(RoutePlanner *p,float d,float h,uint32_t now)
{
    p->index=8;p->state=ROUTE_EXECUTING;p->failure=ROUTE_FAILURE_NONE;
    p->junctions_seen=2;p->passing_junction=false;
    p->turn_approaching=false;p->turn_exit_search=true;
    p->short_link_tracking=true;p->short_link_active=false;
    p->short_link_heading=h;p->short_link_last_heading=h;p->short_link_last_cm=d;
    p->short_link_ms=p->phase_ms=p->last_sample_ms=now;
    p->entry_heading=p->action_start_heading=h+JUNCTION_TURN_TARGET_RAD;
    p->entry_cm=d-14;p->capture_line_ms=now;p->capture_line_cm=d;
    p->short_link_forward_cm=17;p->short_link_lateral_cm=9;
    p->capture_line_seen=p->line_exit_confirmed=p->turn_ended_on_line=false;
    p->capture_line_samples=p->exit_count=0;p->exit_candidate_pending=false;
    p->next_segment_origin_valid=false;p->bar_hold_state=ROUTE_BAR_HOLD_NONE;
}

static float remaining(const RoutePlanner *p)
{
    return 30-fmaxf(WHEEL_TRACK_CM*.5f,fabsf(p->short_link_lateral_cm))-
        p->short_link_forward_cm;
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

static void test_field(void)
{
    CHECK(route_count==30 && route[8].angle_deg==-90 && route[9].angle_deg==-90);
    CHECK(route[8].short_link_cm==0 && route[9].short_link_cm==30);
    CHECK(route[9].turn_approach_cm==14 && !route[8].corner_arc_enabled);
    OdometryCalibration c={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        LEFT_COUNTS_PER_WHEEL_REV,RIGHT_COUNTS_PER_WHEEL_REV,WHEEL_TRACK_CM,
        ENCODER_LEFT_SIGN,ENCODER_RIGHT_SIGN,true};
    line_follow_init(&car,c,route,route_count,NULL,NULL);
    gray_sensor_init(&sensor);counts=(EncoderCounts){30000,30000};
    for(unsigned i=0;i<6;++i) {now+=5;controller_tick(0x18,i==5);}
    CHECK(car.start_result==LINE_START_ACCEPTED && car.route.pose_mode);
    NEAR(car.odometry.left_cm_per_count,.0141725997f,.0000001f);
    const FieldFrame *first=&field[0];
    now=first->ms;heading=first->h;counts=(EncoderCounts){first->left,first->right};
    car.odometry.previous=counts;car.odometry.distance_cm=first->d;
    car.odometry.heading_rad=heading;
    car.odometry.left_speed_cm_s=first->vl;car.odometry.right_speed_cm_s=first->vr;
    /* Translation does not affect the local projection. Keep the synthetic pose
     * far from the cumulative waypoint so the normal near-corner exit cannot win. */
    car.odometry.x_cm=car.odometry.y_cm=10000;
    car.state=LINE_JUNCTION;
    checkpoint(&car.route,first->d,-1.57220817f,first->ms);
    car.route.capture_line_ms=39755;car.route.capture_line_cm=1094.81421f;
    car.route.phase_ms=car.route.short_link_ms=38815;
    car.route.short_link_last_heading=first->h;
    /* Reverse the archived projection integral from the stop frame to the head.
     * No earlier heading/grey history is invented or claimed to be replayed. */
    float forward=19.7385788f,lateral=9.27279949f;
    for(unsigned i=127;i>0;--i) {
        float dh=field[i].h-field[i-1].h,half=.5f*dh;
        float chord=fabsf(half)<.0001f?1:sinf(half)/half;
        float angle=.5f*(field[i].h+field[i-1].h)-car.route.short_link_heading;
        float ds=field[i].d-field[i-1].d;
        forward-=ds*chord*cosf(angle);lateral-=ds*chord*sinf(angle);
    }
    car.route.short_link_forward_cm=forward;car.route.short_link_lateral_cm=lateral;
    gray_sensor_init(&sensor);
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        (void)gray_sensor_update(&sensor,raw_for_line(first->input),false,0);
    float captured_d=0,captured_remaining=0;uint8_t evidence[2]={0};
    for(unsigned i=1;i<128;++i) {
        const FieldFrame *s=&field[i];
        now=s->ms;heading=s->h;counts=(EncoderCounts){s->left,s->right};
        controller_tick(s->input,false);
        NEAR(car.odometry.distance_cm,s->d,.004f);
        CHECK(car.observation.line_mask==s->filtered);
        CHECK(car.stop_reason==LINE_STOP_NONE && car.speed.fault==SPEED_FAULT_NONE);
        CHECK(car.heading_source==HEADING_IMU);
        if(now<40415) {
            CHECK(car.route.index==8 && car.route.turn_exit_search);
            CHECK(!car.route.line_exit_confirmed && !car.route.short_link_active);
            CHECK(car.route.capture_line_ms==39755);
            NEAR(car.route.capture_line_cm,1094.81421f,.001f);
            CHECK(!car.pid.primed);
            CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<=16.001f);
            CHECK(car.right_target_cm_s>=0 && car.right_target_cm_s<=16.001f);
            if(now>=40405) evidence[(now-40405)/5]=car.route.exit_count;
        } else {
            CHECK(now==40415 && car.observation.position==3);
            printf("field third-frame ms=%u mask=0x%02x position=%.1f index=%zu search=%d "
                "exit_count=%u remaining=%.4f\n",now,car.observation.line_mask,
                (double)car.observation.position,car.route.index,car.route.turn_exit_search,
                car.route.exit_count,(double)remaining(&car.route));
            fflush(stdout);
            CHECK(car.route.index==9 && car.route.state==ROUTE_EXECUTING);
            CHECK(evidence[0]==1 && evidence[1]==2);
            CHECK(car.route.short_link_active && car.route.turn_approaching);
            CHECK(!car.route.turn_exit_search && car.route.junctions_seen==0);
            captured_d=car.odometry.distance_cm;captured_remaining=remaining(&car.route);
            NEAR(captured_remaining,2.519f,.01f);
            NEAR(car.route.turn_approach_cm-
                (captured_d-car.route.turn_approach_origin_cm),captured_remaining,.001f);
            break;
        }
    }
    CHECK(captured_d>0 && captured_remaining>1);
    /* Continue from the accepted real frame with straight wheel travel. The
     * 14 cm row value must not be restarted after the geometry handoff. */
    unsigned frames=0;
    while(car.route.turn_approaching && frames++<60) {
        counts.left=(uint16_t)(counts.left+ENCODER_LEFT_SIGN*6);
        counts.right=(uint16_t)(counts.right+ENCODER_RIGHT_SIGN*6);
        now+=5;controller_tick(0x70,false);
        CHECK(car.state!=LINE_STOPPED && car.route.index==9);
        CHECK(car.route.state==ROUTE_EXECUTING);
        if(car.odometry.distance_cm-captured_d<captured_remaining-.01f)
            CHECK(car.route.turn_approaching);
    }
    CHECK(frames<60 && !car.route.turn_approaching);
    NEAR(car.odometry.distance_cm-captured_d,captured_remaining,.12f);
    CHECK(car.left_target_cm_s>=0 && car.left_target_cm_s<car.right_target_cm_s);
    printf("field capture=40415 remaining=%.4f approach_travel=%.4f targets=%.2f/%.2f\n",
        (double)captured_remaining,(double)(car.odometry.distance_cm-captured_d),
        (double)car.left_target_cm_s,(double)car.right_target_cm_s);
}

typedef struct {RoutePlanner p;RouteStep rows[ROUTE_MAX_STEPS];float d,h;uint32_t ms;} Fixture;

static GrayObservation observation(uint8_t mask)
{
    GraySensor s;gray_sensor_init(&s);GrayObservation o={0};
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES;++i)
        o=gray_sensor_update(&s,raw_for_line(mask),false,0);
    CHECK(o.line_mask==mask);return o;
}

static void setup(Fixture *f,int sign)
{
    memset(f,0,sizeof(*f));CHECK(route_count<=ROUTE_MAX_STEPS);
    memcpy(f->rows,route,route_count*sizeof(route[0]));
    f->rows[8].angle_deg=f->rows[9].angle_deg=sign*90.0f;
    route_init(&f->p,f->rows,route_count,NULL,NULL);route_start(&f->p,0,0);
    CHECK(f->p.valid);f->d=100;f->ms=100;
    checkpoint(&f->p,f->d,0,f->ms);
    f->p.entry_heading=f->p.action_start_heading=-sign*JUNCTION_TURN_TARGET_RAD;
    route_set_speed(&f->p,10,10);
}

static void tick(Fixture *f,GrayObservation o,float ds,float h,unsigned ms)
{
    f->d+=ds;f->h=h;f->ms+=ms;
    route_update_pose(&f->p,o,f->d,h,f->ms,10000,10000);
}

static void searching(const Fixture *f)
{
    CHECK(f->p.index==8 && f->p.state==ROUTE_EXECUTING && f->p.turn_exit_search);
    CHECK(!f->p.line_exit_confirmed && !f->p.short_link_active);
    CHECK(f->p.failure==ROUTE_FAILURE_NONE);
}

static void captured(const Fixture *f)
{
    CHECK(f->p.index==9 && f->p.state==ROUTE_EXECUTING && f->p.short_link_active);
    CHECK(f->p.turn_approaching && !f->p.turn_exit_search);
    NEAR(f->p.turn_approach_cm-(f->d-f->p.turn_approach_origin_cm),remaining(&f->p),.001f);
}

static void two(Fixture *f)
{
    for(unsigned i=1;i<=2;++i) {
        tick(f,observation(0x18),0,0,5);searching(f);CHECK(f->p.exit_count==i);
    }
}

static void test_mirrors(void)
{
    for(int sign=-1;sign<=1;sign+=2) for(unsigned side=0;side<2;++side) {
        Fixture f;setup(&f,sign);GrayObservation o=observation(side?0x0e:0x70);
        NEAR(fabsf(o.position),3,.001f);
        for(unsigned i=1;i<=3;++i) {
            tick(&f,o,.05f,0,5);
            if(i<3) {searching(&f);CHECK(f.p.exit_count==i);} else captured(&f);
        }
    }
}

static void test_heading_boundary(void)
{
    for(int sign=-1;sign<=1;sign+=2) {
        Fixture f;setup(&f,sign);
        for(unsigned i=0;i<3;++i) tick(&f,observation(0x70),0,sign*.30f,5);
        captured(&f);
    }
}

static void test_scope(void)
{
    for(unsigned mode=0;mode<3;++mode) {
        Fixture f;setup(&f,-1);
        /* Isolate the row guard with a stale tracking latch and ample space. */
        if(mode==0) {f.rows[9].short_link_cm=0;f.p.short_link_forward_cm=-20;}
        if(mode==1) f.p.short_link_tracking=false;
        if(mode==2) f.p.count=9; /* No next row, even with tracking latched. */
        for(unsigned i=0;i<5;++i) {
            tick(&f,observation(0x70),0,0,5);searching(&f);CHECK(f.p.exit_count==0);
        }
        for(unsigned i=0;i<3;++i) tick(&f,observation(0x18),0,.31f,5);
        CHECK(f.p.index==8 && f.p.state==ROUTE_CLEARING && f.p.line_exit_confirmed);
    }
}

static void test_interruptions(void)
{
    /* Invalid shape, evidence metadata, position, sample gap and heading are
     * independent gates. Two fresh frames after each interruption cannot win. */
    for(unsigned kind=0;kind<9;++kind) {
        Fixture f;setup(&f,-1);two(&f);
        GrayObservation o=observation(0x70);float h=0;unsigned ms=5;
        switch(kind) {
        case 0:o=observation(0);break;
        case 1:o=observation(0x23);break;
        case 2:o=observation(0x78);break; /* Four channels, position +2. */
        case 3:o=observation(0xe0);break; /* Three channels, position +5. */
        case 4:ms=CONTROL_MAX_INTERVAL_MS+1;break;
        case 5:h=.3001f;break;
        case 6:h=-.3001f;break;
        case 7:o.kind=GRAY_AMBIGUOUS;break;
        default:o.region_count=2;break;
        }
        tick(&f,o,0,h,ms);searching(&f);CHECK(f.p.exit_count==0);
        CHECK(f.p.capture_line_ms==100);NEAR(f.p.capture_line_cm,100,.001f);
        two(&f);tick(&f,observation(0x18),0,0,5);captured(&f);
    }
    /* A bad heading on the first or second frame must not be banked and
     * accepted later merely because the final heading is within tolerance.
     * No count assertion on offset frames: archived code rejects them outright. */
    for(unsigned bad_frame=0;bad_frame<2;++bad_frame) {
        Fixture f;setup(&f,-1);
        for(unsigned i=0;i<3;++i) {
            tick(&f,observation(0x70),0,i==bad_frame?.3001f:0,5);
            searching(&f);
        }
    }
}

static void test_priority(void)
{
    for(unsigned kind=0;kind<6;++kind) {
        Fixture f;setup(&f,-1);two(&f);
        if(kind==0) f.p.capture_line_ms=f.ms+5-1200; /* Unsigned elapsed wrap is intentional. */
        if(kind==1) f.p.capture_line_cm=f.d-12;
        if(kind==2) f.p.short_link_forward_cm=20.001f; /* 30 - 9 - forward < 1. */
        if(kind==3) {f.p.short_link_lateral_cm=14.001f;f.p.short_link_forward_cm=10;}
        if(kind==4) f.p.short_link_forward_cm=20; /* Exactly 1 cm is still usable. */
        if(kind==5) {f.p.short_link_lateral_cm=14;f.p.short_link_forward_cm=15;}
        tick(&f,observation(0x18),0,0,5);
        if(kind>=4) {captured(&f);NEAR(remaining(&f.p),1,.001f);}
        else {
            CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
            CHECK(f.p.index==8 && !f.p.short_link_active && !f.p.line_exit_confirmed);
        }
    }
}

int main(int argc,char **argv)
{
    struct {const char *name;void (*run)(void);} cases[]={
        {"field",test_field},{"mirrors",test_mirrors},{"heading-boundary",test_heading_boundary},
        {"scope",test_scope},{"interruptions",test_interruptions},{"priority",test_priority}};
    CHECK(argc==2);
    for(unsigned i=0;i<sizeof(cases)/sizeof(cases[0]);++i) if(!strcmp(argv[1],cases[i].name)) {
        cases[i].run();printf("PASS short_link_exit_capture %s polarity=%d checks=%u\n",
            cases[i].name,GRAY_INVERT_ENABLED,checks);return 0;
    }
    CHECK(false);return 1;
}
