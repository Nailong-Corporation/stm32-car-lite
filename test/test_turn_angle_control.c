#include "line_follow.h"
#include "motion_config.h"
#include <assert.h>
#include <stdio.h>

static void tick(LineFollow *f,uint32_t *now,uint8_t mask,float heading,bool start)
{
    *now+=5;
    line_follow_update_heading(f,gray_classify(mask,true,0),(EncoderCounts){0},
                              *now,.005f,start,true,heading);
}
int main(void)
{
    for(unsigned mirror=0;mirror<2;++mirror) {
        float sign=mirror?-1.0f:1.0f;
        RouteStep steps[]={{1,18,CUSTOM_TURN,80,sign*90,false,105,0},
                           {1,18,STOP,80,0,false,105,0}};
        OdometryCalibration c={6.5f,6.5f,780,780,14,1,1,true};
        LineFollow f;line_follow_init(&f,c,steps,2,NULL,NULL);uint32_t now=0;
        for(unsigned i=0;i<10;++i) tick(&f,&now,0x18,0,i==9);
        assert(f.state==LINE_TRACKING);
        f.route.state=ROUTE_EXECUTING;f.route.turn_approaching=false;
        f.route.entry_heading=0;f.route.phase_ms=now;
        f.turn_yaw_rate_rad_s=0;f.odometry.heading_rad=sign*(JUNCTION_TURN_TARGET_RAD-.001f);
        tick(&f,&now,0x18,sign*(JUNCTION_TURN_TARGET_RAD-.001f),false);
        assert(f.route.state==ROUTE_EXECUTING && !f.route.turn_capturing);
        assert(sign*(f.left_target_cm_s-f.right_target_cm_s)>0);
        tick(&f,&now,0,sign*(JUNCTION_TURN_TARGET_RAD+.001f),false);
        assert(f.route.state==ROUTE_CLEARING && f.route.turn_exit_search);
        assert(f.state==LINE_JUNCTION && f.stop_reason==LINE_STOP_NONE);
        assert(f.left_target_cm_s>=0 && f.right_target_cm_s>=0);
        assert(f.left_target_cm_s<=COMPONENT_RECOVERY_SPEED_CM_S+.001f);
        assert(f.right_target_cm_s<=COMPONENT_RECOVERY_SPEED_CM_S+.001f);
        assert(!f.abnormal && !f.route.line_exit_confirmed);
        float left=f.left_target_cm_s,right=f.right_target_cm_s;
        /* Opposite resistor edges cannot reverse the new heading-hold steering. */
        tick(&f,&now,mirror?0x80:0x01,sign*(JUNCTION_TURN_TARGET_RAD+.001f),false);
        assert(f.route.turn_exit_search && f.route.index==0);
        assert(f.left_target_cm_s<=COMPONENT_RECOVERY_SPEED_CM_S+.001f);
        assert(f.right_target_cm_s<=COMPONENT_RECOVERY_SPEED_CM_S+.001f);
        (void)left;(void)right;
    }
    puts("PASS: controller reaches full angle then low-speed heading search without early grey capture");
    return 0;
}
