/* Complete-controller transverse-bar regression. No private hold fields used. */
#include "line_follow.h"
#include "gray_test_input.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if !POSE_NAV_ENABLED || !MPU6050_ENABLED
#error "Requires pose navigation and synthetic IMU heading"
#endif

static LineFollow car;
static GraySensor sensor;
static EncoderCounts counts;
static RouteStep rows[5];
static unsigned checks;
static size_t active_index;
static uint32_t now;
static float heading;
static const char *case_name;
#define CHECK(x) do { ++checks; if (!(x)) { \
    fprintf(stderr,"FAIL %s/%s:%d: %s [ms=%u d=%.4f route=%d index=%zu count=%u mask=%02x pid=%d targets=%.3f/%.3f stop=%d failure=%d]\n", \
        case_name,__func__,__LINE__,#x,now,(double)car.odometry.distance_cm, \
        car.route.state,car.route.index,car.route.junctions_seen,car.observation.line_mask, \
        car.pid.primed,(double)car.left_target_cm_s,(double)car.right_target_cm_s, \
        car.stop_reason,car.route.failure); exit(1); } } while (0)
#define NEAR(a,b,t) CHECK(fabsf((a)-(b))<(t))

static float distance(void) { return car.odometry.distance_cm; }
static float difference(void) { return car.left_target_cm_s-car.right_target_cm_s; }
static void tick(uint8_t mask,float ds,float h,bool start)
{
    const float cm_per_tick=(float)M_PI*LEFT_WHEEL_DIAMETER_CM/1560.0f*ODOMETRY_DISTANCE_SCALE;
    int delta=(int)lroundf(ds/cm_per_tick);
    counts.left=(uint16_t)(counts.left-delta);
    counts.right=(uint16_t)(counts.right+delta);
    now+=5;heading=h;
    GrayObservation obs=gray_sensor_update(&sensor,raw_for_line(mask),
        line_follow_have_recent_position(&car,now),car.reliable_position);
    line_follow_update_heading(&car,obs,counts,now,.005f,start,true,h);
}
static void alive(void)
{
    CHECK(car.state!=LINE_STOPPED && car.state!=LINE_IDLE);
    CHECK(car.speed.fault==SPEED_FAULT_NONE);
    CHECK(car.route.index==active_index);
    CHECK(car.left_target_cm_s>=0 && car.right_target_cm_s>=0);
    CHECK(car.left_target_cm_s<=WHEEL_TARGET_MAX_CM_S+.001f);
    CHECK(car.right_target_cm_s<=WHEEL_TARGET_MAX_CM_S+.001f);
}
static void frozen(void)
{
    alive();CHECK(!car.pid.primed);
    NEAR(car.pid.integral,0,.00001f);NEAR(car.pid.derivative,0,.00001f);
    /* Target corner / <3-junction rows cap to 28 cm/s; >=3-junction mid-row
     * pass/side holds freeze steering while keeping segment base_speed. */
    RouteStep s=rows[active_index];
    bool corner_bar=s.junction_count<ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS ||
        car.route.state==ROUTE_EXECUTING || car.route.state==ROUTE_BRAKING ||
        car.route.bar_hold_state==ROUTE_BAR_HOLD_TARGET ||
        (car.route.bar_hold_state==ROUTE_BAR_HOLD_PENDING &&
         (route_target_ready(&car.route,distance(),true) ||
          (car.route.bar_hold_origin_cm+s.turn_approach_cm+GRAY_FORWARD_OFFSET_CM>=
           car.route.origin_cm+s.segment_length_cm+ROUTE_WAYPOINT_MARGIN_CM &&
           route_target_ready(&car.route,car.route.bar_hold_origin_cm+s.turn_approach_cm,false))));
    float limit=corner_bar?28.001f:(float)s.cruise_speed+.001f;
    CHECK(car.left_target_cm_s<=limit && car.right_target_cm_s<=limit);
}
static void unapproved(void)
{
    alive();CHECK(car.route.state!=ROUTE_EXECUTING && car.route.state!=ROUTE_BRAKING);
    CHECK(!car.route.turn_approaching && !car.route.short_link_active);
}
static void init(Action action,bool arc,bool short_link)
{
    for(unsigned i=0;i<3;++i) rows[i]=(RouteStep){1,28,STRAIGHT,80,0,false,50,0,0};
    rows[2]=(RouteStep){1,28,CUSTOM_TURN,80,90,false,50,0,9};
    rows[3]=(RouteStep){3,28,action,80,action==HEXAGON?360:90,arc,185,short_link?30:0,19};
    rows[4]=(RouteStep){3,28,STOP,80,0,false,185,0,19};
    active_index=action==STOP?4:3;
    if(action==STOP) rows[3]=(RouteStep){3,28,STRAIGHT,80,0,false,185,0,19};
    OdometryCalibration c={LEFT_WHEEL_DIAMETER_CM,RIGHT_WHEEL_DIAMETER_CM,
        1560,1560,WHEEL_TRACK_CM,-1,1,true};
    line_follow_init(&car,c,rows,5,NULL,NULL);
    CHECK(car.route.valid);car.route.repeat_count=1;
    gray_sensor_init(&sensor);counts=(EncoderCounts){30000,30000};now=0;heading=0;
    for(unsigned i=0;i<6;++i) tick(0x18,0,0,i==5);
    CHECK(car.start_result==LINE_START_ACCEPTED);
    /* Checkpoint selects the user row; every subsequent state transition,
     * junction count and centimetre is produced by the actual controller. */
    car.route.index=active_index;
    car.route.start_x_cm=car.route.start_y_cm=10000;
}
static void travel(float end,float ds,uint8_t mask,float h)
{
    for(unsigned i=0;distance()<end && i<20000;++i) {tick(mask,ds,h,false);alive();}
    CHECK(distance()>=end);
}
static void node(uint8_t mask,float ds,float h)
{
    uint16_t before=car.route.junctions_seen;
    for(unsigned i=0;i<30 && car.route.junctions_seen==before;++i) {
        tick(mask,ds,h,false);alive();
    }
    CHECK(car.route.junctions_seen==before+1);
}
static void three_passes(void)
{
    for(unsigned n=1;n<=3;++n) {
        travel(distance()+5,.1f,0x18,0);node(0x1f,.1f,0);
        CHECK(car.route.passing_junction && car.route.state==ROUTE_CLEARING);
        CHECK(car.route.junctions_seen==n);unapproved();
        travel(distance()+3,.1f,0x18,0);
        CHECK(car.route.state==ROUTE_FOLLOW && !car.route.passing_junction);
    }
    CHECK(!route_target_ready(&car.route,distance(),false));
}
/* Return the FIRST filtered all-channel sample, never the raw GPIO edge. */
static float first_bar(float ds,float h)
{
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES+2;++i) {
        tick(0xff,ds,h,false);alive();
        if(car.observation.line_mask==0xff) return distance();
    }
    CHECK(false);return 0;
}
static void prepare_pass(float *origin,uint32_t *ms)
{
    init(CUSTOM_TURN,false,false);three_passes();
    /* A pass-through bar (resistor / mid-row transistor) is farther from the
     * row's end than this row's configured straight: its pivot point cannot
     * reach the corner, so it may only be counted, never authorize. */
    travel(140,.1f,0x18,0);
    *origin=first_bar(.1f,0);*ms=now;
    node(0xff,.1f,0);
    CHECK(car.route.junctions_seen==4 && car.route.passing_junction);
    CHECK(car.route.state==ROUTE_CLEARING);unapproved();
}

static void test_early_pass(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)ms;
        frozen();
        bool returned=false,crossed=false;
        uint32_t reliable=car.last_reliable_ms;
        /* Four disjoint regions do not supply a second real node. */
        const uint8_t masks[]={0x04,0x20,0x18,0x55,0x00};
        for(unsigned i=0;distance()-origin<18.8f && i<1000;++i) {
            uint8_t mask=masks[(i/8)%5];
            if(mirror && mask==0x04) mask=0x20;
            else if(mirror && mask==0x20) mask=0x04;
            tick(mask,.08f,0,false);frozen();unapproved();
            if(car.route.state==ROUTE_FOLLOW) returned=true;
            if(route_target_ready(&car.route,distance(),false)) crossed=true;
            CHECK(car.route.junctions_seen==4);
            CHECK(car.last_reliable_ms==reliable);
            NEAR(difference(),0,.12f);
            /* Broad/edge hold frames may not masquerade as reliable line. */
            if(car.observation.line_mask==0xff || car.observation.line_mask==0x04 ||
               car.observation.line_mask==0x20) CHECK(car.last_reliable_ms<now);
        }
        CHECK(returned && crossed && distance()-origin>=18.8f);
        travel(origin+19.3f,.08f,0x18,0);
        for(unsigned i=0;i<16;++i) tick(mirror?0x20:0x04,.08f,0,false);
        alive();CHECK(car.pid.primed && car.state==LINE_TRACKING);
        CHECK(mirror?difference()>1:difference()<-1);
        CHECK(car.route.junctions_seen==4);unapproved();
    }
}
/* 实车方案 1 第 3 行（185 cm、+90°、三极管直走 19 cm）：角点三极管的横杠
 * 首帧在 152.4，段距门禁在 157.15，旧实现把该节点当“通过型”丢弃，19 cm 直走后
 * 再无节点，盲行 30 cm 停车。横杠离段末不超过本行直走距离时必须授权本行动作，
 * 直走起点仍是横杠首帧（不是确认时的位置）。 */
static void test_corner_bar_target(void)
{
    init(CUSTOM_TURN,false,false);three_passes();
    float gate=car.route.origin_cm+rows[3].segment_length_cm-ROUTE_GATE_LOOKAHEAD_CM;
    travel(gate-4.75f,.1f,0x18,0);
    CHECK(!route_target_ready(&car.route,distance(),false));
    float bar=first_bar(.1f,0);frozen();
    node(0xff,.1f,0);
    CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(!car.route.passing_junction && car.route.junctions_seen==4);
    NEAR(car.route.turn_approach_origin_cm,bar,.001f);
    NEAR(car.route.entry_heading,0,.001f);
    NEAR(car.route.action_start_heading,0,.001f);
    for(unsigned i=0;i<2000 && car.route.turn_approaching;++i) {
        tick(0x18,.1f,0,false);alive();
        if(car.route.turn_approaching) frozen();
    }
    CHECK(!car.route.turn_approaching);
    CHECK(distance()-bar>=19);
    CHECK(distance()-bar<19.11f);
    CHECK(car.route.index==active_index);
}
/* 行中段的印刷横杠（电阻端壁等）离段末比本行直走距离更远：仍只是通过型节点，
 * 19 cm 保持后必须把转向交回位置 PID，不能提前起转。 */
static void test_mid_row_bar_passing(void)
{
    init(CUSTOM_TURN,false,false);three_passes();
    float gate=car.route.origin_cm+rows[3].segment_length_cm-ROUTE_GATE_LOOKAHEAD_CM;
    travel(gate-20,.1f,0x18,0);
    CHECK(!route_target_ready(&car.route,distance(),false));
    float bar=first_bar(.1f,0);frozen();
    node(0xff,.1f,0);
    CHECK(car.route.passing_junction && car.route.state==ROUTE_CLEARING);
    CHECK(car.route.junctions_seen==4);unapproved();
    while(distance()-bar<18.8f) {tick(0xff,.1f,0,false);frozen();unapproved();}
    for(unsigned i=0;i<16;++i) tick(0x04,.08f,0,false);
    alive();CHECK(car.pid.primed && car.state==LINE_TRACKING);
    CHECK(difference()<-1);unapproved();
    CHECK(car.route.index==active_index);
}
static void test_heading(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)ms;
        float sign=mirror?-1.0f:1.0f;
        for(unsigned i=0;i<40;++i) {tick(0x04,.06f,sign*.08f,false);frozen();unapproved();}
        CHECK(sign*difference()<-.1f);
        for(unsigned i=0;i<40;++i) {tick(0x20,.06f,-sign*.08f,false);frozen();unapproved();}
        CHECK(sign*difference()>.1f);
        for(unsigned i=0;i<80;++i) {tick(i%2?0x04:0x20,.06f,0,false);frozen();unapproved();}
        NEAR(difference(),0,.12f);CHECK(distance()-origin<19);
    }
}
static void test_bound_target(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        init(CUSTOM_TURN,false,false);float sign=mirror?-1:1;
        rows[3].angle_deg=sign*90;
        travel(170,.1f,0x18,.17f);
        for(unsigned i=0;i<40;++i) tick(0x18,.25f,.17f,false);
        CHECK(car.odometry.left_speed_cm_s>route_entry_speed_limit(&car.route));
        float origin=first_bar(.25f,.17f);uint32_t first_ms=now;
        frozen();CHECK(car.route.state==ROUTE_CANDIDATE);
        for(unsigned i=0;i<20 && car.route.state==ROUTE_CANDIDATE;++i) {
            tick(0xff,.25f,.19f,false);frozen();
        }
        CHECK(car.route.state==ROUTE_BRAKING && car.route.junctions_seen==1);
        float confirmed=distance();CHECK(confirmed>origin+.1f);
        for(unsigned i=0;i<5;++i) {
            tick(0xff,.25f,.21f,false);frozen();
            CHECK(car.route.state==ROUTE_BRAKING);
            NEAR(car.left_target_cm_s,0,.0001f);NEAR(car.right_target_cm_s,0,.0001f);
            CHECK(car.command.left==0 && car.command.right==0);
        }
        CHECK(distance()-confirmed>=1);
        for(unsigned i=0;i<100 && car.route.state==ROUTE_BRAKING;++i) {
            tick(0x04,.06f,.17f,false);frozen();
        }
        CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
        NEAR(car.route.turn_approach_origin_cm,origin,.001f);
        NEAR(car.route.action_start_heading,.17f,.001f);
        NEAR(car.route.entry_heading,.17f,.001f);
        CHECK(now>first_ms);
        for(unsigned i=0;i<500 && car.route.turn_approaching;++i) {
            tick(i%12<6?0x04:0x20,.08f,.17f,false);alive();
            if(car.route.turn_approaching) {
                frozen();CHECK(distance()-origin<19.001f);
                NEAR(car.route.entry_heading,.17f,.001f);
            }
        }
        CHECK(!car.route.turn_approaching && distance()-origin>=19);
        CHECK(distance()-origin<19.11f);
        /* If the confirmation/braking yaw was adopted, the full-angle search
         * would not start at first_bar_heading + configured_angle. */
        for(unsigned i=1;i<=80;++i) {
            tick(0,.05f,.17f+sign*JUNCTION_TURN_TARGET_RAD*(float)i/80,false);alive();
        }
        CHECK(car.route.turn_exit_search);
        NEAR(car.route.entry_heading,.17f,.001f);
    }
}
static void test_fresh_target(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)ms;
    while(!route_target_ready(&car.route,distance(),false)) {
        tick(0x18,.08f,.12f,false);alive();unapproved();
    }
    float before=distance();node(0x1f,.08f,.12f);
    CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(car.route.junctions_seen==5 && !car.route.passing_junction);
    CHECK(car.route.turn_approach_origin_cm>=before);
    CHECK(car.route.turn_approach_origin_cm>origin+14);
    NEAR(car.route.action_start_heading,.12f,.001f);
    NEAR(car.route.entry_heading,.12f,.001f);
    float fresh=car.route.turn_approach_origin_cm;
    while(car.route.turn_approaching && distance()-fresh<20) {
        tick(0x20,.08f,.12f,false);alive();
        if(car.route.turn_approaching) frozen();
    }
    CHECK(!car.route.turn_approaching && distance()-fresh>=19);
    CHECK(distance()-fresh<19.11f);
}
static void test_repeated_bar(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)ms;
    while(distance()-origin<18.8f) {
        tick(0xff,.08f,0,false);frozen();unapproved();
        CHECK(car.route.junctions_seen==4);
    }
    travel(origin+20,.08f,0xff,0);
    /* No centred recovery has occurred: a sustained bar may not restart the
     * 19 cm window. A narrow side stroke must now reach the normal PID. */
    for(unsigned i=0;i<16;++i) tick(0x04,.08f,0,false);
    alive();CHECK(car.pid.primed && difference()<-1);unapproved();
    for(unsigned i=0;i<50;++i) tick(0x18,.08f,.09f,false);
    CHECK(car.route.state==ROUTE_FOLLOW);
    /* A fresh bar is a target only once the distance gate has opened. */
    for(unsigned i=0;i<2000 && !route_target_ready(&car.route,distance(),false);++i)
        tick(0x18,.08f,.09f,false);
    CHECK(route_target_ready(&car.route,distance(),false));
    float fresh=first_bar(.08f,.09f);frozen();node(0xff,.08f,.09f);
    CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
    NEAR(car.route.turn_approach_origin_cm,fresh,.001f);
    NEAR(car.route.action_start_heading,.09f,.001f);
}
static void test_cancelled_candidate(void)
{
    init(CUSTOM_TURN,false,false);travel(140,.1f,0x18,0);
    float origin=first_bar(.04f,0);frozen();(void)origin;
    CHECK(car.route.state==ROUTE_CANDIDATE);
    for(unsigned i=0;i<12;++i) {tick(0x04,.04f,0,false);frozen();unapproved();}
    CHECK(car.route.state==ROUTE_FOLLOW && car.route.junctions_seen==0);
    /* The cancelled bar owns no approach origin even after the gate opens. */
    for(unsigned i=0;i<2000 && !route_target_ready(&car.route,distance(),false);++i) {
        tick(0x04,.08f,0,false);alive();
    }
    CHECK(route_target_ready(&car.route,distance(),false));
    CHECK(car.route.junctions_seen==0);unapproved();
}
static void test_deadline(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);
    /* 4 cm/s measured motion avoids STALL while remaining below 19 cm at
     * the independent 3 s deadline. An earlier existing loss stop is valid. */
    while(now-ms<JUNCTION_APPROACH_TIMEOUT_MS && car.state!=LINE_STOPPED &&
          car.route.state!=ROUTE_RECOVERING) {
        tick(0x04,.02f,0,false);
        CHECK(!car.pid.primed);
        if(car.state!=LINE_STOPPED && car.route.state!=ROUTE_RECOVERING) unapproved();
    }
    CHECK(distance()-origin<19);
    CHECK(car.state==LINE_STOPPED || car.route.state==ROUTE_RECOVERING);
    CHECK(!car.pid.primed);
    if(car.state==LINE_STOPPED) {
        for(unsigned i=0;i<8;++i) tick(0x18,0,0,false);
        CHECK(car.state==LINE_STOPPED && !car.command.enabled);
    }
}
static void test_exclusions(void)
{
    const Action actions[]={STOP,STRAIGHT,HEXAGON,CUSTOM_TURN,CUSTOM_TURN,CUSTOM_TURN};
    for(unsigned kind=0;kind<6;++kind) {
        init(actions[kind],kind==3,kind==4);
        if(kind==5) rows[3].turn_approach_cm=0;
        travel(80,.1f,0x18,0);
        float origin=first_bar(.1f,0);node(0xff,.1f,0);
        CHECK(car.route.passing_junction);unapproved();
        travel(origin+3,.1f,0x18,0);
        CHECK(car.route.state==ROUTE_FOLLOW);
        for(unsigned i=0;i<16;++i) tick(0x04,.08f,0,false);
        alive();CHECK(car.pid.primed && car.state==LINE_TRACKING);
        CHECK(difference()<-1 && distance()-origin<19);unapproved();
    }
}
static void test_restart(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)origin;(void)ms;
    line_follow_stop(&car,LINE_STOP_REQUEST);
    for(unsigned i=0;i<6;++i) tick(0x18,0,0,false);
    tick(0x18,0,0,true);
    CHECK(car.start_result==LINE_START_ACCEPTED && car.route.index==0);
    active_index=0;
    for(unsigned i=0;i<80;++i) tick(0x04,.08f,0,false);
    alive();CHECK(car.pid.primed && difference()<-1);
}


static void test_side_change(void)
{
    init(CUSTOM_TURN,false,false);travel(140,.1f,0x18,0);
    float origin=first_bar(.02f,0);frozen();(void)origin;
    /* Keep every candidate below the 0.1 cm confirmation distance while the
     * real majority filter moves both -> left -> right -> non-branch. */
    const uint8_t masks[]={0x0f,0x0f,0xf0,0xf0,0x04,0x04,0x04};
    for(unsigned i=0;i<sizeof(masks)/sizeof(masks[0]);++i) {
        tick(masks[i],.02f,0,false);frozen();unapproved();
        CHECK(car.route.junctions_seen==0);
    }
    CHECK(car.route.candidate_restarts>0 && car.route.state==ROUTE_FOLLOW);
    while(!route_target_ready(&car.route,distance(),false)) {
        tick(0x18,.08f,.12f,false);alive();unapproved();
    }
    float before=distance();node(0x1f,.08f,.12f);
    CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
    CHECK(car.route.junctions_seen==1 && car.route.turn_approach_origin_cm>=before);
    NEAR(car.route.entry_heading,.12f,.001f);
    NEAR(car.route.action_start_heading,.12f,.001f);
}

static void test_first_sample(void)
{
    for(unsigned after_gate=0;after_gate<2;++after_gate) {
        init(CUSTOM_TURN,false,false);
        travel(after_gate?170:150,.1f,0x18,0);
        CHECK(car.pid.primed);
        float origin=first_bar(.04f,0);(void)origin;
        CHECK(car.route.state==ROUTE_CANDIDATE && car.route.junctions_seen==0);
        frozen();
    }
}
static void test_loss_guard(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);
    while(car.state!=LINE_STOPPED && now-ms<=POSE_BOUNDED_LOSS_MS+100) {
        tick(0,.02f,0,false);
        if(car.state!=LINE_STOPPED) frozen();
    }
    CHECK(car.state==LINE_STOPPED && car.stop_reason==LINE_STOP_LOST);
    CHECK(distance()-origin<19);
    CHECK(now-ms<JUNCTION_APPROACH_TIMEOUT_MS);
    CHECK(!car.command.enabled && !car.pid.primed);
}
static void test_recovery(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)origin;(void)ms;
    /* Inject only the existing failure boundary, then enter recovery through
     * its public API. No independent hold implementation fields are touched. */
    car.route.failure=ROUTE_FAILURE_CONFIRM_TIMEOUT;car.route.state=ROUTE_FAILED;
    CHECK(route_recover_navigation(&car.route,distance(),heading,now));
    CHECK(car.route.state==ROUTE_RECOVERING);
    for(unsigned i=0;i<16;++i) tick(0x04,.08f,0,false);
    alive();CHECK(car.route.state==ROUTE_RECOVERING && car.pid.primed);
    CHECK(difference()<-1);
}
static void test_index_change(void)
{
    float origin;uint32_t ms;prepare_pass(&origin,&ms);(void)origin;(void)ms;
    /* Select the next checkpoint only after normal passage has returned to
     * FOLLOW. This isolates row ownership from STOP/START and pivot cleanup. */
    travel(distance()+3,.1f,0x18,0);
    CHECK(car.route.state==ROUTE_FOLLOW && !car.route.passing_junction);
    car.route.index=0;active_index=0;
    for(unsigned i=0;i<16;++i) tick(0x04,.08f,0,false);
    alive();CHECK(car.pid.primed && car.state==LINE_TRACKING && difference()<-1);
}

/* Later all-channel samples cannot adopt approach yaw or restart its distance.
 * The real controller, majority filter and encoder path run in both directions. */
static void test_late_bar(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        init(CUSTOM_TURN,false,false);
        float sign=mirror?-1.0f:1.0f;
        rows[3].angle_deg=sign*90;
        travel(170,.1f,0x18,0);
        node(0x1f,.08f,0);
        CHECK(car.route.state==ROUTE_EXECUTING && car.route.turn_approaching);
        CHECK(car.route.junctions_seen==1 && !car.route.passing_junction);
        float origin=car.route.turn_approach_origin_cm;
        float entry=car.route.entry_heading,action=car.route.action_start_heading;
        for(unsigned i=0;i<10;++i) tick(0x04,.08f,sign*.004f*(i+1),false);
        CHECK(distance()-origin>.7f);
        first_bar(.08f,sign*.04f);
        NEAR(car.route.turn_approach_origin_cm,origin,.001f);
        NEAR(car.route.entry_heading,entry,.001f);
        NEAR(car.route.action_start_heading,action,.001f);
        for(unsigned i=0;i<400 && car.route.turn_approaching;++i) {
            tick(0xff,.08f,sign*.04f,false);alive();
            CHECK(car.route.state==ROUTE_EXECUTING && car.route.junctions_seen==1);
            CHECK(!car.pid.primed);
            NEAR(car.route.turn_approach_origin_cm,origin,.001f);
            NEAR(car.route.entry_heading,entry,.001f);
            NEAR(car.route.action_start_heading,action,.001f);
            if(car.route.turn_approaching) CHECK(distance()-origin<19.001f);
        }
        CHECK(!car.route.turn_approaching && distance()-origin>=19);
        CHECK(distance()-origin<19.11f);
    }
}

/* Route-level fixtures isolate the independent first-bar deadline from the
 * controller's earlier grey-loss stop. Samples still use actual polarity and
 * a persistent majority filter. No private completion flag is inspected. */
typedef struct {
    RoutePlanner p;
    RouteStep steps[2];
    GraySensor gray;
    float d,first_d;
    uint32_t ms,first_ms;
} DeadlineFixture;
static GrayObservation deadline_tick(DeadlineFixture *f,uint8_t mask,float d,uint32_t ms)
{
    f->d=d;f->ms=ms;
    GrayObservation o=gray_sensor_update(&f->gray,raw_for_line(mask),true,0);
    route_update_pose(&f->p,o,d,0,ms,10000,10000);
    return o;
}
static void deadline_prepare(DeadlineFixture *f,bool target)
{
    memset(f,0,sizeof(*f));
    f->steps[0]=(RouteStep){3,28,CUSTOM_TURN,80,90,false,185,0,19};
    f->steps[1]=(RouteStep){1,28,STOP,80,0,false,100,0,0};
    route_init(&f->p,f->steps,2,NULL,NULL);route_start(&f->p,0,0);
    CHECK(f->p.valid);
    route_set_speed(&f->p,target?40:10,target?40:10);
    gray_sensor_init(&f->gray);f->d=target?170:50;f->ms=100;
    for(unsigned i=0;i<6;++i) deadline_tick(f,0x18,f->d+.1f,f->ms+5);
    for(unsigned i=0;i<12 && f->p.junctions_seen==0;++i) {
        GrayObservation o=deadline_tick(f,0xff,f->d+.1f,f->ms+5);
        if(o.line_mask==0xff && f->first_ms==0) {
            f->first_ms=f->ms;f->first_d=f->d;
        }
    }
    CHECK(f->first_ms!=0 && f->p.junctions_seen==1);
    CHECK(f->p.state==(target?ROUTE_BRAKING:ROUTE_CLEARING));
    CHECK(f->p.passing_junction==!target);
}
static void test_deadline_completion(void)
{
    DeadlineFixture f;deadline_prepare(&f,true);
    /* Confirmation consumed real samples and braking has its own unchanged
     * boundary. Return inside its 2 s limit, then finish 19 cm at bar+3 s. */
    route_set_speed(&f.p,10,10);
    deadline_tick(&f,0x04,f.first_d+1,f.first_ms+1900);
    CHECK(f.p.state==ROUTE_EXECUTING && f.p.turn_approaching);
    for(unsigned i=1;i<220;++i) {
        deadline_tick(&f,0x04,f.first_d+1+18.0f*(float)i/220,
            f.first_ms+1900+i*5);
        CHECK(f.p.state==ROUTE_EXECUTING && f.p.turn_approaching);
        CHECK(f.p.failure==ROUTE_FAILURE_NONE);
    }
    deadline_tick(&f,0x04,f.first_d+19,f.first_ms+JUNCTION_APPROACH_TIMEOUT_MS);
    if(f.p.state!=ROUTE_FAILED || f.p.failure!=ROUTE_FAILURE_EXIT_RECAPTURE)
        fprintf(stderr,"deadline completion: state=%d failure=%d approaching=%d age=%u travel=%.4f\n",
            f.p.state,f.p.failure,f.p.turn_approaching,f.ms-f.first_ms,(double)(f.d-f.first_d));
    CHECK(f.p.state==ROUTE_FAILED && f.p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
    CHECK(f.p.turn_approaching); /* The expired frame never starts the pivot. */
}
static void test_completed_wait(void)
{
    DeadlineFixture f;deadline_prepare(&f,false);
    while(f.ms-f.first_ms<1000) {
        uint32_t elapsed=f.ms+5-f.first_ms;
        deadline_tick(&f,0x04,f.first_d+19.0f*(float)elapsed/1000,f.ms+5);
        CHECK(f.p.failure==ROUTE_FAILURE_NONE && f.p.index==0);
    }
    CHECK(f.p.state==ROUTE_FOLLOW && f.d-f.first_d>=19);
    /* No centred line has appeared since the bar. Completion must stay
     * latched while awaiting rearm, including AFTER the old total deadline. */
    while(f.ms-f.first_ms<JUNCTION_APPROACH_TIMEOUT_MS+100) {
        deadline_tick(&f,0x04,f.first_d+19.25f,f.ms+5);
        CHECK(f.p.state==ROUTE_FOLLOW && f.p.failure==ROUTE_FAILURE_NONE);
        CHECK(f.p.index==0 && f.p.junctions_seen==1 && !f.p.turn_approaching);
    }
    for(unsigned i=0;i<SENSOR_FILTER_SAMPLES+LINE_CONFIRM_SAMPLES;++i) {
        deadline_tick(&f,0x18,f.d+.05f,f.ms+5);
        CHECK(f.p.state==ROUTE_FOLLOW && f.p.failure==ROUTE_FAILURE_NONE);
    }
    /* A fresh bar after stable centre is permitted, with a fresh budget. */
    for(unsigned i=0;i<12 && f.p.junctions_seen==1;++i) {
        deadline_tick(&f,0xff,f.d+.1f,f.ms+5);
        CHECK(f.p.failure==ROUTE_FAILURE_NONE && f.p.index==0);
    }
    CHECK(f.p.junctions_seen==2 && f.p.passing_junction && f.p.state==ROUTE_CLEARING);
}

/* Side-on Q4: the field entry was 0x1f -> 0x0f, never a full bar.
 * These are synthetic continuations through the V arms, not a full field replay. */
static void test_side_pass(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        init(CUSTOM_TURN,false,false);rows[3].cruise_speed=160;
        travel(7.2f,.1f,0x18,0);
        uint8_t branch=mirror?0xf8:0x1f;
        float origin=0;
        for(unsigned i=0;i<12 && !origin;++i) {
            tick(branch,.1f,0,false);alive();
            if(car.observation.line_mask==branch) {origin=distance();CHECK(!car.pid.primed);}
        }
        CHECK(origin>0);
        for(unsigned i=0;i<8;++i) {tick(branch,.1f,0,false);CHECK(!car.pid.primed);}
        CHECK(car.route.junctions_seen==1 && car.route.passing_junction);
        const uint8_t arms[]={0x0f,0x07,0x03,0x01,0x04};
        for(unsigned i=0;distance()-origin<18.7f && i<500;++i) {
            uint8_t mask=arms[i/25<4?i/25:4];
            if(mirror) {
                uint8_t reversed=0;
                for(unsigned bit=0;bit<8;++bit) reversed|=((mask>>bit)&1U)<<(7-bit);
                mask=reversed;
            }
            tick(mask,.08f,0,false);alive();unapproved();
            if(distance()-origin>=3) {
                frozen();
                CHECK(car.left_target_cm_s>28.5f && car.right_target_cm_s>28.5f);
            }
            NEAR(difference(),0,.12f);CHECK(car.route.junctions_seen==1);
        }
        CHECK(car.route.state==ROUTE_FOLLOW && distance()-origin>18.5f);
        travel(origin+20,.08f,0x18,0);
        for(unsigned i=0;i<20;++i) tick(mirror?0x20:0x04,.08f,0,false);
        alive();CHECK(car.pid.primed && car.state==LINE_TRACKING);
        CHECK(mirror?difference()>1:difference()<-1);
        CHECK(car.route.junctions_seen==1);unapproved();
    }
}
static void test_side_heading_and_loss(void)
{
    init(CUSTOM_TURN,false,false);travel(7.2f,.1f,0x18,0);
    node(0x1f,.1f,0);
    for(unsigned i=0;i<30;++i) {tick(0x04,.06f,.08f,false);frozen();}
    CHECK(difference()<-.1f);
    for(unsigned i=0;i<30;++i) {tick(0x20,.06f,-.08f,false);frozen();}
    CHECK(difference()>.1f);
    for(unsigned i=0;i<500 && car.state!=LINE_STOPPED;++i) tick(0,.02f,0,false);
    CHECK(car.state==LINE_STOPPED && car.stop_reason==LINE_STOP_LOST);
    CHECK(!car.command.enabled && car.route.index==3);
}
/* Latest DAP: origin=310.967285, first full bar=463.053223, confirm=463.414612.
 * The bar is before the 468.117285 distance gate. Test current corner binding
 * both directly and after a partial leading edge of the same live candidate. */
static void test_field_corner_bar(void)
{
    for(unsigned partial=0;partial<2;++partial) {
        DeadlineFixture f;memset(&f,0,sizeof(f));
        f.steps[0]=(RouteStep){3,28,CUSTOM_TURN,160,90,false,185,0,19};
        f.steps[1]=(RouteStep){1,28,STOP,80,0,false,100,0,0};
        route_init(&f.p,f.steps,2,NULL,NULL);route_start(&f.p,310.967285f,0);
        gray_sensor_init(&f.gray);route_set_speed(&f.p,23.1f,23.5f);
        for(unsigned i=0;i<6;++i) deadline_tick(&f,0x18,462.8f+.02f*i,100+5*i);
        if(partial) {
            deadline_tick(&f,0x1f,462.93f,130);
            deadline_tick(&f,0x1f,462.94f,135);
            CHECK(f.p.state==ROUTE_CANDIDATE);
        }
        float first=0;
        for(unsigned i=0;i<8 && f.p.state!=ROUTE_EXECUTING;++i) {
            GrayObservation o=deadline_tick(&f,0xff,463.0f+.053223f*i,140+5*i);
            if(o.line_mask==0xff && !first) first=f.d;
        }
        CHECK(first>0 && f.p.state==ROUTE_EXECUTING && f.p.turn_approaching);
        CHECK(!f.p.passing_junction && f.p.junctions_seen==1);
        CHECK(!route_target_ready(&f.p,f.d,false));
        NEAR(f.p.turn_approach_origin_cm,first,.001f);
        while(f.p.turn_approaching && f.d-first<20) {
            deadline_tick(&f,0x81,f.d+.1f,f.ms+5);
            CHECK(f.p.failure==ROUTE_FAILURE_NONE && f.p.state==ROUTE_EXECUTING);
        }
        CHECK(!f.p.turn_approaching && f.d-first>=19 && f.d-first<19.11f);
    }
}

int main(int argc,char **argv)
{
    const struct {const char *name;void (*run)(void);} tests[]={
        {"first_sample",test_first_sample},{"early_pass",test_early_pass},
        {"corner_bar_target",test_corner_bar_target},{"mid_row_bar_passing",test_mid_row_bar_passing},
        {"heading",test_heading},
        {"bound_target",test_bound_target},{"fresh_target",test_fresh_target},
        {"repeated_bar",test_repeated_bar},{"cancelled_candidate",test_cancelled_candidate},{"side_change",test_side_change},
        {"deadline",test_deadline},{"loss_guard",test_loss_guard},
        {"exclusions",test_exclusions},{"restart",test_restart},
        {"recovery",test_recovery},{"index_change",test_index_change},
        {"late_bar",test_late_bar},{"deadline_completion",test_deadline_completion},
        {"completed_wait",test_completed_wait},
        {"side_pass",test_side_pass},{"side_heading_and_loss",test_side_heading_and_loss},
        {"field_corner_bar",test_field_corner_bar}
    };
    bool found=false;
    for(unsigned i=0;i<sizeof(tests)/sizeof(tests[0]);++i) {
        if(argc>1 && strcmp(argv[1],tests[i].name)) continue;
        found=true;case_name=tests[i].name;tests[i].run();
        printf("PASS transverse_bar_hold: %s polarity=%d checks=%u\n",case_name,GRAY_INVERT_ENABLED,checks);
    }
    if(!found) {fprintf(stderr,"unknown test case\n");return 2;}
    return 0;
}
