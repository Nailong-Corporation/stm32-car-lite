/* Real grey nodes authorize normal legs even when odometry/pose drifts. */
#include "route.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)
static uint32_t now;
static float distance;
static void feed(RoutePlanner *p,uint8_t m,float ds,bool at_waypoint)
{
    distance+=ds;now+=5;
    /* h=0 points north: locate the bar either at or far from the waypoint. */
    float y=at_waypoint?p->waypoint_y_cm[0]+GRAY_FORWARD_OFFSET_CM:90.0f;
    route_update_pose(p,gray_classify(m,true,0),distance,0,now,0,y);
}
static void setup(RoutePlanner *p,const RouteStep *s)
{
    route_init(p,s,2,NULL,NULL);route_start(p,0,0);p->repeat_count=1;
    route_set_speed(p,5,5);distance=0;now=0;
    CHECK(p->valid);
}
static void node(RoutePlanner *p,bool at_waypoint)
{
    for(unsigned i=0;i<4;++i) feed(p,0x18,.06f,at_waypoint);
    feed(p,0x3c,.06f,at_waypoint);
    for(unsigned i=0;i<5;++i) feed(p,0x24,.06f,at_waypoint);
}
int main(void)
{
    for(unsigned max_count=2;max_count<=3;++max_count) {
        RouteStep s[]={{max_count,18,CUSTOM_TURN,160,90,false,120,0},
                       {1,18,STOP,160,0,false,105,0}};
        RoutePlanner p;setup(&p,s);
        /* Pose reaching/passing the corner, or distance overrun, is not a node. */
        feed(&p,0x18,.06f,true);
        CHECK(p.state==ROUTE_FOLLOW && p.junctions_seen==0);
        distance=150;feed(&p,0,.06f,false);
        CHECK(p.state==ROUTE_FOLLOW && p.junctions_seen==0);

        setup(&p,s);
        /* A first resistor near a drifted waypoint still counts only as #1. */
        node(&p,true);
        CHECK(p.junctions_seen==1 && p.state==ROUTE_CLEARING && p.passing_junction);
        /* Neither two cm nor a wide trailing cap releases the same symbol. */
        for(unsigned i=0;i<12;++i) feed(&p,0x24,.3f,true);
        for(unsigned i=0;i<5;++i) feed(&p,0x3c,.1f,true);
        CHECK(p.junctions_seen==1 && p.state==ROUTE_CLEARING);
        for(unsigned i=0;i<45;++i) feed(&p,0x18,.06f,false);
        CHECK(p.state==ROUTE_FOLLOW && p.junctions_seen==1);
        /* A real target must not be vetoed by the drifted pose (field stop). */
        p.junctions_seen=(uint16_t)(max_count-1);
        node(&p,false);
        CHECK(p.state==ROUTE_EXECUTING && !p.passing_junction);
        CHECK(p.junctions_seen==max_count);

        setup(&p,s);distance=121;
        node(&p,true);
        CHECK(p.state==ROUTE_EXECUTING && p.junctions_seen==1);
        setup(&p,s);p.junctions_seen=(uint16_t)(max_count-1);
        node(&p,false);
        CHECK(p.state==ROUTE_EXECUTING && !p.passing_junction);
        CHECK(p.junctions_seen==max_count);
    }
    puts("PASS: pose cannot bypass normal node authorization; resistor clearance and count OR distance");
    printf("%u checks\n",checks);
    return 0;
}
