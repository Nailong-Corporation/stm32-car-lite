/* 2026-11-09 field contract: the pose hand-off may not execute an action before
 * the row's own segment distance, and a grey node that appears before the row
 * distance must only count as a passing node.
 *
 * Field report (user, 2026-11-09): "未检测到路口就转弯，无论距离设置多少都在那里
 * 转弯".  Root cause: the parallel pose trigger fired as soon as the 24 cm look-ahead
 * bar reached the waypoint corner, which is ~24 cm of axle travel before the row's
 * table distance (table = geometry - 5); rows without a pivot approach stage
 * (non-90 deg CUSTOM_TURN / STOP) execute the action immediately there, and the
 * count-OR-distance rule let a real node authorize the turn even with the distance
 * gate unmet.  Now: distance gate first, then pose hand-off (for non-arc actions) or
 * grey node.
 *
 * The rolling-corner (90 deg + arc) contract keeps its bar-based lead: the arc entry
 * point E = K - R*u already sits 13 cm before the corner, so waiting for the row
 * distance would put the car past the entry point.  90 deg pivots keep the
 * TURN_PIVOT_APPROACH_CM stage that consumes the lead.
 */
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

/* Clean narrow line only: no grey junction at all. The pose is exact (the bar
 * reaches the waypoint corner where the code says it is). */
static int pose_only_turn_distance(float seg,float angle,bool arc)
{
    RouteStep s[]={{5,20.0f,CUSTOM_TURN,50.0f,angle,arc,seg,0.0f},
                   {2,20.0f,CUSTOM_TURN,50.0f,angle,false,210.0f,0.0f},
                   {3,20.0f,STOP,50.0f,60.0f,false,80.0f,0.0f}};
    RoutePlanner p;route_init(&p,s,3,NULL,NULL);p.repeat_count=1;
    route_start(&p,0,0);
    CHECK(p.valid);
    route_set_speed(&p,10,10);
    float d=0.0f;uint32_t now=0;int turn_at=-1;bool turned_before=false;
    for(unsigned i=0;i<3000 && turn_at<0;++i) {
        RouteState before=p.state;
        feed(&p,&d,&now,0.0f,110.0f-d,0.0f,0x18);
        if(before!=ROUTE_EXECUTING && p.state==ROUTE_EXECUTING) {
            turn_at=(int)lroundf(d);
            if(s[0].segment_length_cm>0.0f && d<s[0].segment_length_cm) turned_before=true;
        }
    }
    bool gated=(s[0].segment_length_cm>0.0f) && !arc &&
        fabsf(fabsf(angle)-90.0f)>=1e-4f;
    if(gated) CHECK(!turned_before);
    return turn_at<0?-1:turn_at;
}

static void test_pose_waits_for_row_distance(void)
{
    /* Non-90 deg custom turn and STOP have no approach stage, so the old code
     * pivoted 24 cm before the row distance. */
    for(unsigned i=0;i<3;++i) {
        float seg=(float[]){20.0f,62.0f,120.0f}[i];
        int at=pose_only_turn_distance(seg,62.0f,false);
        CHECK(at>0);
        /* 2026-11-10: the pivot now starts at the waypoint (table distance + the
         * 5 cm margin that the table subtracted from the geometry), i.e. at the
         * physical corner, not 5 cm before it. */
        CHECK(at>=(int)seg+4 && at<=(int)seg+7);
        /* Distance setting owns the pivot point: 20 -> 62 -> 120 must move it. */
        if(i>0) {
            int prev=pose_only_turn_distance((float[]){20.0f,62.0f,120.0f}[i-1],62.0f,false);
            CHECK(at-prev>30);
        }
    }
    /* 122 deg variant used in the field table is gated the same way. */
    CHECK(pose_only_turn_distance(62.0f,122.0f,false)>=(int)62+4);
    /* Regression guard: 90 deg rolling corner keeps the bar-based lead (~24 cm
     * before the corner => about seg-19 cm of axle travel). */
    int arc_at=pose_only_turn_distance(62.0f,90.0f,true);
    CHECK(arc_at>0 && arc_at<=(int)62-15);
    /* 90 deg pivot keeps the same lead (its approach stage consumes it). */
    int pivot_at=pose_only_turn_distance(62.0f,90.0f,false);
    CHECK(pivot_at>0 && pivot_at<=(int)62-15);
    /* Zero-length rows still refuse pose hand-off (START regression 2026-11-08). */
    RouteStep z[]={{2,20.0f,CUSTOM_TURN,50.0f,62.0f,false,0.0f,0.0f},
                   {3,20.0f,STOP,50.0f,60.0f,false,80.0f,0.0f}};
    RoutePlanner p;route_init(&p,z,2,NULL,NULL);p.repeat_count=1;route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,10,10);
    float d=0.0f;uint32_t now=0;
    for(unsigned i=0;i<30;++i) feed(&p,&d,&now,0.0f,110.0f-d,0.0f,0x18);
    CHECK(p.state==ROUTE_FOLLOW);
}

static void test_grey_node_before_distance_is_passing(void)
{
    /* A real target-side node under the look-ahead bar ~24 cm early: with the
     * count already satisfied the old code executed the turn there. */
    RouteStep s[]={{1,20.0f,CUSTOM_TURN,50.0f,62.0f,false,62.0f,0.0f},
                   {2,20.0f,CUSTOM_TURN,50.0f,62.0f,false,210.0f,0.0f},
                   {3,20.0f,STOP,50.0f,60.0f,false,80.0f,0.0f}};
    RoutePlanner p;route_init(&p,s,3,NULL,NULL);p.repeat_count=1;route_start(&p,0,0);
    CHECK(p.valid);route_set_speed(&p,10,10);
    float d=0.0f;uint32_t now=0;int turn_at=-1;
    for(unsigned i=0;i<3000 && turn_at<0;++i) {
        float bar=62.0f+5.0f-24.0f;   /* bar reaches the corner: axle ~43 cm */
        uint8_t m=(d>=bar && d<bar+3.0f)?0x1f:0x18;
        RouteState before=p.state;
        feed(&p,&d,&now,0.0f,110.0f-d,0.0f,m);
        if(before!=ROUTE_EXECUTING && p.state==ROUTE_EXECUTING) turn_at=(int)lroundf(d);
        /* The pre-distance node must be counted as a passing junction, never as
         * the accepted target. */
        CHECK(p.state!=ROUTE_BRAKING || d>=62.0f-1.0f);
    }
    CHECK(turn_at>=(int)62+4 && turn_at<=(int)62+7);
    CHECK(p.junctions_seen>=1);
}

/* The pivot now starts at the row distance (about 5 cm before the corner), so the
 * old "axle within 14 cm of the corner + 0.12 rad short" pose exit would hand the
 * row over at target-7 deg.  Non-90 deg custom turns must keep turning to the
 * configured angle (field report 2026-11-09: "转弯未达到设定角度"). */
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
        uint8_t m=p.state==ROUTE_EXECUTING?pivot_mask:0x18;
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
    test_pose_waits_for_row_distance();
    test_grey_node_before_distance_is_passing();
    test_custom_turn_reaches_configured_angle();
    printf("pose_turn_distance: %u checks passed\n",checks);
    return 0;
}
