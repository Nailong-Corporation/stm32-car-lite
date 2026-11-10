/* Grey-node authorization plus configured custom-turn exit-angle regression. */
#include "route.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)

static void feed(RoutePlanner *p,float *d,uint32_t *now,float x,float y,float h,uint8_t m)
{
    *d+=0.6f;*now+=5;
    route_update_pose(p,gray_classify(m,true,0),*d,h,*now,x,y);
}

/* A narrow straight line cannot authorize a turn even past the pose corner. */
static void test_pose_waits_for_grey_node(void)
{
    for(unsigned arc=0;arc<2;++arc) {
        RouteStep s[]={{2,20,CUSTOM_TURN,50,90,arc!=0,50,0},
                       {3,20,STOP,50,0,false,40,0}};
        RoutePlanner p;route_init(&p,s,2,NULL,NULL);route_start(&p,0,0);
        CHECK(p.valid);route_set_speed(&p,10,10);
        float d=0;uint32_t now=0;
        for(unsigned i=0;i<500;++i) {
            feed(&p,&d,&now,0,110-d,0,0x18);
            CHECK(p.state==ROUTE_FOLLOW && p.junctions_seen==0);
        }
    }
}

/* Preserve the configured-angle exit after a real grey node authorizes entry. */
static float executed_turn_angle(float angle,float sign,uint8_t pivot_mask)
{
    RouteStep s[]={{5,20.0f,CUSTOM_TURN,50.0f,angle,false,62.0f,0.0f},
                   {2,20.0f,CUSTOM_TURN,50.0f,angle,false,210.0f,0.0f},
                   {3,20.0f,STOP,50.0f,60.0f,false,80.0f,0.0f}};
    RoutePlanner p;route_init(&p,s,3,NULL,NULL);p.repeat_count=1;route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,10,10);
    float d=0.0f;uint32_t now=0;float h=0.0f;float exit_angle=-1.0f;
    for(unsigned i=0;i<6000;++i) {
        /* A pivot rotates about the axle: hold the axle while EXECUTING. */
        if(p.state!=ROUTE_EXECUTING) d+=0.6f;
        now+=5;
        RouteState before=p.state;
        uint8_t m=p.state==ROUTE_EXECUTING?pivot_mask:
            (d>=66.0f && d<69.0f?0x1f:0x18);
        route_update_pose(&p,gray_classify(m,true,0),d,h,now,0.0f,110.0f-d);
        if(before==ROUTE_EXECUTING && p.state==ROUTE_CLEARING) {
            exit_angle=fabsf(h-p.entry_heading);
            break;
        }
        if(p.state==ROUTE_EXECUTING) {
            float target=fabsf(route_turn_target_rad(&p));
            if(fabsf(h)<target) h+=sign*(1.57f/1000.0f)*5.0f;  /* ~90 deg/s */
        }
    }
    CHECK(exit_angle>0.0f);
    return exit_angle;
}

static void test_custom_turn_reaches_configured_angle(void)
{
    for(int i=0;i<2;++i) {
        float deg=(float[]){62.0f,122.0f}[i];
        float got=executed_turn_angle(deg,1.0f,0);
        float want=deg*0.0174532925f;
        CHECK(got>=want-0.02f && got<=want+0.05f);
    }
    /* Same contract with a visible centred line during the pivot (no early
     * capture hand-off for non-90 deg custom angles). */
    float with_line=executed_turn_angle(62.0f,1.0f,0x18);
    CHECK(with_line>=62.0f*0.0174532925f-0.02f && with_line<=62.0f*0.0174532925f+0.05f);
    /* Mirrored (left) direction must reach the same magnitude. */
    float left=executed_turn_angle(-62.0f,-1.0f,0);
    CHECK(left>=62.0f*0.0174532925f-0.02f);
}

int main(void)
{
    test_pose_waits_for_grey_node();
    test_custom_turn_reaches_configured_angle();
    printf("pose_turn_distance: %u checks passed\n",checks);
    return 0;
}
