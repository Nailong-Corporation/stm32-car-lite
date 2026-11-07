#include "route.h"
#include "motion_config.h"
#include <assert.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)
static uint32_t now;
static float distance;
static bool pose;
static void feed(RoutePlanner *p,uint8_t m,float h,float ds)
{
    now+=5;distance+=ds;
    route_update_pose(p,gray_classify(m,true,0),distance,h,now,
                      pose?0.0f:NAN,pose?0.0f:NAN);
}
static void setup(RoutePlanner *p,RouteStep *s,float angle,bool arc)
{
    s[0]=(RouteStep){1,18,CUSTOM_TURN,80,angle,arc,105,0};
    s[1]=(RouteStep){1,18,STOP,80,0,false,105,0};
    route_init(p,s,2,NULL,NULL);route_start(p,0,0);p->repeat_count=1;
    CHECK(p->valid);p->state=ROUTE_EXECUTING;p->entry_heading=0;
    p->phase_ms=0;p->turn_approaching=false;now=0;distance=0;
    route_set_speed(p,5,5);
}
int main(void)
{
    for(unsigned pm=0;pm<2;++pm) for(unsigned mirror=0;mirror<2;++mirror)
    for(unsigned custom=0;custom<2;++custom) for(unsigned arc=0;arc<2;++arc) {
        if(custom && arc) continue;
        pose=pm!=0;float deg=custom?135.0f:90.0f;
        float sign=mirror?-1.0f:1.0f,target=sign*deg*JUNCTION_TURN_TARGET_RAD/90.0f;
        RouteStep s[2];RoutePlanner p;setup(&p,s,sign*deg,arc!=0);
        /* The resistor's upper stroke stays narrow for much longer than the old
         * exit confirmation, but cannot complete 90 or 135 degrees early. */
        for(unsigned i=0;i<80;++i) feed(&p,0x18,target*.96f,.01f);
        CHECK(p.state==ROUTE_EXECUTING && !p.turn_exit_search);
        CHECK(!p.turn_capturing && !p.line_exit_confirmed);
        feed(&p,0x18,target*.999f,.01f);
        CHECK(p.state==ROUTE_EXECUTING);
        feed(&p,0,target+sign*.0001f,.01f);
        CHECK(p.state==ROUTE_CLEARING && p.turn_exit_search && p.index==0);
        CHECK(!p.line_exit_confirmed && !p.turn_ended_on_line);
        CHECK(p.line_exit_heading_rad==target);
        for(unsigned i=0;i<25;++i) feed(&p,0,target,.1f);
        for(unsigned i=0;i<3;++i) feed(&p,0x81,target,.1f);
        for(unsigned i=0;i<3;++i) feed(&p,0xff,target,.1f);
        for(unsigned i=0;i<3;++i) feed(&p,0x03,target,.1f);
        CHECK(p.turn_exit_search && p.index==0); /* >2 cm alone cannot unlock. */
        feed(&p,0x18,target,.05f);feed(&p,0x18,target,.05f);
        CHECK(p.turn_exit_search);
        feed(&p,0,target,.05f); /* noise breaks the consecutive-line evidence */
        for(unsigned i=0;i<3;++i) feed(&p,0x18,target,.05f);
        CHECK(!p.turn_exit_search && p.line_exit_confirmed && p.index==0);
        for(unsigned i=0;i<45;++i) feed(&p,0x18,target,.06f);
        CHECK(p.state==ROUTE_FOLLOW && p.index==1);

        setup(&p,s,sign*deg,arc!=0);feed(&p,0,target+sign*.0001f,.01f);
        now=p.phase_ms+COMPONENT_RECOVERY_TIMEOUT_MS-5;
        feed(&p,0x18,target,0);
        CHECK(p.state==ROUTE_FAILED && p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
        setup(&p,s,sign*deg,arc!=0);feed(&p,0,target+sign*.0001f,.01f);
        distance=p.clear_cm+COMPONENT_RECOVERY_MAX_CM;
        feed(&p,0x18,target,0);
        CHECK(p.state==ROUTE_FAILED && p.failure==ROUTE_FAILURE_EXIT_RECAPTURE);
        setup(&p,s,sign*deg,arc!=0);
        feed(&p,0,-sign*(JUNCTION_WRONG_WAY_RAD+.1f),0);
        CHECK(p.state==ROUTE_FAILED && p.failure==ROUTE_FAILURE_WRONG_WAY);
    }
    printf("PASS: full angle before exit, blank exit straight search, narrow reacquisition, fixed bounds (%u checks)\n",checks);
    return 0;
}
