/* HEXAGON ring: pose-driven polygon FSM (2026-11-07).
 *
 * The ring is a lollipop with one external connection at the right vertex V0
 * (345,165).  The maneuver is driven by the known 35 cm edges / 60 deg vertices
 * with odometry + IMU: entry turn 30 deg, five 60 deg vertices, exit turn
 * 30 deg, then the grey line confirms the outgoing line.  This test feeds the
 * axle pose along that polygon and checks the FSM transitions and the guards.
 * The legacy grey-only entry heuristics were retired with the pose maneuver.
 *
 * 2026-11-13: the entry straight is measured by the row's remaining segment
 * length (the last ~31 cm are odometry-accurate), and at the ENTERING ->
 * FOLLOWING pivot the fixed hexagon is translated onto the current pose
 * (translation only, no rotation).  A full lap accumulates tens of cm of pose
 * error before row 10 while the standalone ring (scheme 10) starts next to V0,
 * so an absolute V0 is unreachable.  The completion test runs twice: exact
 * pose and pose translated by (-25,+18) cm; the translated case must behave
 * identically. */
#include "route.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do{++checks;assert(x);}while(0)

static uint32_t now_ms;
static float dist_cm;
static float pose_dx,pose_dy;
static float yaw_off; /* 入口实测车头相对计划航向的残留偏差（整圈枢轴残差） */
/* ENTERING→FOLLOWING 当帧的轴位姿（夹具坐标，不含注入平移）。环岛内部按
 * 固定几何走，注入的位姿平移由 feed_pose 统一叠加。 */
static float ring_axle_x_cm,ring_axle_y_cm;

static void feed_pose(RoutePlanner *p,uint8_t m,float h,float x,float y,float ds)
{
    dist_cm+=ds;now_ms+=5;
    route_update_pose(p,gray_classify(m,true,0),dist_cm,h,now_ms,x+pose_dx,y+pose_dy);
}

/* Approach along the start line: the plate is 24 cm ahead of the axle, so the
 * ring edge enters the sensor before the axle reaches V0. */
static void feed_line(RoutePlanner *p,uint8_t m,float h,float ds)
{
    float diry=p->start_heading_rad>0.0f?1.0f:-1.0f;
    feed_pose(p,m,h,p->start_x_cm,p->start_y_cm+diry*(dist_cm+ds),ds);
}

/* Ring vertex i along the traversal: clockwise (+360) leaves V0 via the
 * bottom-right edge, counter-clockwise (-360) via the top-right edge. */
static void vertex(int sign,int i,float *x,float *y)
{
    int k=(sign>0)?(6-(i%6))%6:(i%6);
    float a=-(float)k*(float)M_PI/3.0f;
    *x=HEXAGON_CENTER_X_CM+HEXAGON_SIDE_CM*cosf(a);
    *y=HEXAGON_CENTER_Y_CM+HEXAGON_SIDE_CM*sinf(a);
}

static void setup_seg(RoutePlanner *p,int sign,float dx,float dy,float yaw,
                      float seg,float *h0)
{
    static RouteStep s[2];
    s[0]=(RouteStep){1,16.0f,HEXAGON,60,(float)sign*360.0f,false,seg,0};
    s[1]=(RouteStep){1,16.0f,STOP,60,0.0f,false,50.0f,0};
    route_init(p,s,2,NULL,NULL);
    CHECK(p->valid);
    /* +360 从 V0 北侧南下入环，-360 从南侧北上入环；起跑点必须与环岛几何
     * 一致，否则 waypoint 链（以及新的环岛位姿锚点）会整体错位。 */
    p->start_x_cm=345.0f;
    p->start_y_cm=sign>0?110.0f:220.0f;
    p->start_heading_rad=(sign>0?0.5f:-0.5f)*(float)M_PI;
    p->repeat_count=1;
    route_start(p,0,0);
    route_set_speed(p,12.0f,12.0f);
    dist_cm=0;now_ms=0;
    pose_dx=dx;pose_dy=dy;
    yaw_off=yaw;
    *h0=0.0f; /* planned row heading relative to START (the ring is fixed there) */
}
static void setup(RoutePlanner *p,int sign,float dx,float dy,float yaw,float *h0)
{
    setup_seg(p,sign,dx,dy,yaw,50.0f,h0);
}

/* Feed the approach until the distance gate is met and the ring entry node is
 * confirmed; the action then hands over to HEXAGON_ENTERING. */
static void enter_ring(RoutePlanner *p,float h0)
{
    /* 50 cm row: distance gate opens at 50 - 27.85 = 22.15 cm. The measured
     * vehicle yaw may carry a residual from earlier pivots (yaw_off); the ring
     * itself must still be anchored on the line, not on that yaw offset. */
    for(int i=0;i<45;i++) feed_line(p,0x18,yaw_off,0.5f);
    /* Entry node: central line + an adjacent branch, 3+ frames / 0.10 cm. */
    for(int i=0;i<8;i++) feed_line(p,0x19,yaw_off,0.05f);
    CHECK(p->state==ROUTE_EXECUTING);
    CHECK(p->junctions_seen==1);
    CHECK(p->hexagon.state==HEXAGON_ENTERING);
    /* 入环直行按段距剩余推进（不靠绝对 V0）；到枢轴点时用当前位姿定义锚点。 */
    int guard=0;
    while(p->hexagon.state==HEXAGON_ENTERING && ++guard<120)
        feed_line(p,0x18,yaw_off,0.4f);
    CHECK(p->hexagon.state==HEXAGON_FOLLOWING);
    ring_axle_x_cm=p->start_x_cm;
    ring_axle_y_cm=p->start_y_cm+(p->start_heading_rad>0.0f?1.0f:-1.0f)*dist_cm;
    /* 锚定 V0 = 当前轴 + entry_lead，方向取实测航向；位姿平移/旋转残差都在
     * 这里被吸收。检查与夹具喂入的位姿一致（含注入的平移和航向残差）。 */
    float lead=WHEEL_TRACK_CM*0.5f*tanf(0.5f*HEXAGON_ENTRY_TURN_RAD);
    float wh=yaw_off+p->start_heading_rad;
    float ex=(ring_axle_x_cm+pose_dx)+lead*cosf(wh);
    float ey=(ring_axle_y_cm+pose_dy)+lead*sinf(wh);
    CHECK(fabsf(p->hexagon.anchor_dx_cm-(ex-(HEXAGON_CENTER_X_CM+HEXAGON_SIDE_CM)))<0.05f);
    CHECK(fabsf(p->hexagon.anchor_dy_cm-(ey-HEXAGON_CENTER_Y_CM))<0.05f);
    (void)h0;
}

static float drive_ring(RoutePlanner *p,int sign,float h0)
{
    float cum[7]={0};
    for(int k=0;k<7;++k) {
        cum[k]=(k>0?cum[k-1]:0.0f)+
            (k==0||k==6?HEXAGON_ENTRY_TURN_RAD:HEXAGON_TURN_RAD);
    }
    float vx,vy;vertex(sign,0,&vx,&vy);
    /* 环岛内部按固定几何喂入；注入的位姿平移由 feed_pose 统一叠加，
     * 与固件“只平移不旋转”的锚点是同一组相对关系。 */
    float ax=ring_axle_x_cm,ay=ring_axle_y_cm;
    /* Pivot targets are the fixed ring headings (planned base h0); the measured
     * yaw starts at yaw_off, so the first pivot also has to remove that residual. */
    float h=yaw_off;
    for(int k=0;k<7;++k) {
        float target=h0+(float)sign*cum[k];
        int guard=0;
        while(p->hexagon.turning && ++guard<200) {
            h=(fabsf(target-h)<0.05f)?target:h+(target-h)*0.5f;
            feed_pose(p,0x18,h,ax,ay,0.0f);
        }
        CHECK(!p->hexagon.turning);
        if(k==6) break;
        /* 沿边走线：夹具朝下一顶点收敛（相当于灰度把轴心拉回边线），
         * 固件的枢轴在“位姿到顶点间隙 ≤ lead”时触发，先于到达顶点。 */
        vertex(sign,k+1,&vx,&vy);
        guard=0;
        while(!p->hexagon.turning && hypotf(vx-ax,vy-ay)>0.6f && ++guard<200) {
            float dx=vx-ax,dy=vy-ay;
            float len=hypotf(dx,dy);
            ax+=dx/len*0.8f;ay+=dy/len*0.8f;
            feed_pose(p,0x18,h,ax,ay,0.8f);
        }
        CHECK(p->hexagon.turning);
        CHECK(p->failure==ROUTE_FAILURE_NONE);
    }
    /* 出环不再由位姿直接交棒，停在 EXITING 等真实出口线确认。 */
    CHECK(p->hexagon.state==HEXAGON_EXITING);
    CHECK(p->state==ROUTE_EXECUTING);
    /* 真实航向是连续的：±360° 环岛结束后车头停在“入口航向 + 6 段枢轴”，
     * 出口确认帧必须继续给这个航向。若这里回填 h0，通用反向保护会把
     * (h0 - entry_heading) 当成净转角而误判 WRONG_WAY（测试夹具伪故障）。 */
    return h;
}

static void test_ring_completion(void)
{
    static const float offsets[2][2]={{0.0f,0.0f},{-25.0f,18.0f}};
    for(int side=0;side<2;++side) {
        for(int o=0;o<2;++o) {
          /* yaw = 入口实测车头相对计划航向的残差：0、与环岛转向同向、
           * 与环岛转向反向。反向残差是净转角保护最容易误判 WRONG_WAY 的
           * 情形（顺时针环岛、车头偏左 0.4 rad），必须一并覆盖。 */
          for(int y=-1;y<=1;++y) {
            int sign=side?1:-1;
            float yaw=(float)y*(float)sign*0.4f;
            RoutePlanner p;float h0;setup(&p,sign,offsets[o][0],offsets[o][1],yaw,&h0);
            enter_ring(&p,h0);
            float h_exit=drive_ring(&p,sign,h0);
            /* 出口线居中确认（连续帧 / 100 ms / 0.5 cm）后才交棒。 */
            float vx,vy;vertex(sign,0,&vx,&vy);
            for(int i=0;i<40 && p.hexagon.state==HEXAGON_EXITING;++i)
                feed_pose(&p,0x18,h_exit,vx,vy,0.5f);
            CHECK(p.hexagon.state==HEXAGON_DONE);
            CHECK(p.state==ROUTE_CLEARING);
            CHECK(p.line_exit_confirmed);
            /* Pose clearance hands the next row over after 2 cm. */
            for(int i=0;i<8;i++) feed_pose(&p,0x18,h_exit,vx,vy,0.5f);
            CHECK(p.index==1 && p.hexagon.state==HEXAGON_OFF);
          }
        }
    }
}

static void test_guards(void)
{
    /* Wrong way: net turn opposite to the configured direction. */
    RoutePlanner p;float h0;setup(&p,1,0.0f,0.0f,0.0f,&h0);enter_ring(&p,h0);
    feed_pose(&p,0x18,h0-0.5f,345,165,0.0f);
    CHECK(p.failure==ROUTE_FAILURE_WRONG_WAY);
    /* Over-rotation beyond the configured minimum angle + 120 deg. */
    setup(&p,1,0.0f,0.0f,0.0f,&h0);enter_ring(&p,h0);
    feed_pose(&p,0x18,h0+6.283f+HEXAGON_OVERANGLE_RAD+0.2f,345,165,0.0f);
    CHECK(p.failure==ROUTE_FAILURE_TURN_LIMIT);
    /* Action deadline and distance bound. */
    setup(&p,1,0.0f,0.0f,0.0f,&h0);enter_ring(&p,h0);
    now_ms=p.hexagon.action_ms+HEXAGON_ACTION_TIMEOUT_MS;
    feed_pose(&p,0x18,h0,345,165,0.0f);
    CHECK(p.failure==ROUTE_FAILURE_ACTION_TIMEOUT);
    setup(&p,1,0.0f,0.0f,0.0f,&h0);enter_ring(&p,h0);
    dist_cm=p.entry_cm+HEXAGON_ACTION_MAX_CM;
    feed_pose(&p,0x18,h0,345,165,0.0f);
    CHECK(p.failure==ROUTE_FAILURE_ACTION_TIMEOUT);
    /* Blind ring loss is bounded by the pose cross-track, not the grey timer. */
    setup(&p,1,0.0f,0.0f,0.0f,&h0);enter_ring(&p,h0);
    float vx,vy;vertex(1,0,&vx,&vy);
    float nx,ny;vertex(1,1,&nx,&ny);
    float ex=nx-vx,ey=ny-vy,el=hypotf(ex,ey);
    float hturn=h0+HEXAGON_ENTRY_TURN_RAD;
    for(int i=0;i<20 && p.hexagon.turning;i++) feed_pose(&p,0x18,hturn,vx,vy,0.0f);
    CHECK(!p.hexagon.turning);
    /* 15 cm along the leg, then 13 cm to the side. */
    float px=vx+ex/el*15.0f-ey/el*13.0f;
    float py=vy+ey/el*15.0f+ex/el*13.0f;
    for(int i=0;i<80 && p.failure==ROUTE_FAILURE_NONE;i++)
        feed_pose(&p,0,hturn,px,py,0.2f);
    CHECK(p.failure==ROUTE_FAILURE_EXIT_LOST);
}

static void test_entry_deadline(void)
{
    /* 段距为 0（仅计数授权）的旧表没有“剩余段距”可数，仍按固定 V0 的位姿
     * 距离入环；位姿始终够不到 V0 时必须命中 35 cm 的入口边界。 */
    RoutePlanner p;float h0;setup_seg(&p,1,0.0f,0.0f,0.0f,0.0f,&h0);
    float vx,vy;vertex(1,0,&vx,&vy);
    for(int i=0;i<45;i++) feed_line(&p,0x18,h0,0.5f);
    for(int i=0;i<8;i++) feed_line(&p,0x19,h0,0.05f);
    CHECK(p.state==ROUTE_EXECUTING);
    /* Never reaching V0 must hit the bounded entry approach: hold the pose far
     * from V0 (feet planted at the gate) while distance advances. */
    for(int i=0;i<120 && p.failure==ROUTE_FAILURE_NONE;i++)
        feed_pose(&p,0x18,h0,vx,vy-30.0f,0.4f);
    CHECK(p.failure==ROUTE_FAILURE_ENTRY_SPEED);
}

int main(void)
{
    test_ring_completion();
    test_guards();
    test_entry_deadline();
    printf("PASS: pose hexagon ring polygon, anchored geometry, guards (%u checks)\n",checks);
    return 0;
}
