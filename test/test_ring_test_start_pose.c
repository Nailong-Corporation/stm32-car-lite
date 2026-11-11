/* 2026-11-11 方案 8（环岛单独测试）起跑位姿锚点回归。
 *
 * 现场（只读 DAP）：第 0 行 HEXAGON 在 d≈24 已确认环岛入口，但随后 hexagon
 * 一直停在 ENTERING；d=84.7 的底部 T 口被当成入环口再次动作，d≈119.7 报
 * ENTRY_SPEED，恢复 12 cm 后 EXIT_LOST 停车。根因是起跑位姿仍锚在生产点
 * P(0,110) 朝北，而 HEXAGON 的环岛几何固定为右顶点 (345,165)/中心 (310,165)，
 * 车与右顶点相距约 380 cm；入环阶段只允许直行 35 cm，必然超限。
 *
 * 本回归用真实方案 8 路线表驱动 route.c：
 *   1) 路线表必须把位姿锚在 (345,110) 朝南；
 *   2) 该锚点下，环岛入口节点确认后 HEXAGON 能从 ENTERING 走到 V0 前的 30° 枢轴；
 *   3) 旧锚点（P 朝北）在同一组灰度输入下必然 ENTRY_SPEED（复现现场）。
 */
#include "route.h"
#include "motion_config.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>

/* 路线表默认值可能被用户改成别的方案；本夹具必须和 route_table.c 同方案编译。 */
#ifndef ROUTE_SCHEME_SELECT
#error "compile with -DROUTE_SCHEME_SELECT=8 (ring test) or another scheme"
#endif

static unsigned checks;
#define CHECK(x) do{++checks;assert(x);}while(0)

#if (ROUTE_SCHEME_SELECT == 8)
static uint32_t now_ms;
static float dist_cm;

static void feed_at(RoutePlanner *p,uint8_t mask,float start_x,float start_y,float dir_y,float ds)
{
    dist_cm+=ds;now_ms+=5;
    route_update_pose(p,gray_classify(mask,true,0),dist_cm,0.0f,now_ms,
                      start_x,start_y+dir_y*dist_cm);
}

/* dir_y=+1：正确锚点，从 (345,110) 朝南；dir_y=-1：旧锚点，从 (0,110) 朝北。 */
static void run_ring(RoutePlanner *p,float start_x,float start_y,float dir_y,bool legacy)
{
    route_init(p,route,route_count,NULL,NULL);
    CHECK(p->valid);
    CHECK(route_count==2);
    if(legacy) {
        p->start_x_cm=ROUTE_START_X_CM;
        p->start_y_cm=ROUTE_START_Y_CM;
        p->start_heading_rad=ROUTE_START_HEADING_RAD;
    }
    p->repeat_count=1;
    route_start(p,0,0);
    route_set_speed(p,12.0f,12.0f);
    dist_cm=0.0f;now_ms=0;
    /* 直线接近：24 cm 内只有居中窄线。 */
    for(int i=0;i<24;i++) feed_at(p,0x18,start_x,start_y,dir_y,1.0f);
    CHECK(p->state==ROUTE_FOLLOW);
    CHECK(p->junctions_seen==0);
    /* 环岛右顶点处环岛斜边进入杆的最外通道：居中主线 + 左侧分离支路。 */
    for(int i=0;i<8;i++) feed_at(p,0x19,start_x,start_y,dir_y,0.05f);
    CHECK(p->junctions_seen==1);
    if(legacy) {
        /* 旧锚点：节点同样是环岛入口，但位姿里的右顶点在 380 cm 外，
         * 入环直行 35 cm 后必定 ENTRY_SPEED，HEXAGON 永远到不了 FOLLOWING。 */
        for(int i=0;i<120 && p->failure==ROUTE_FAILURE_NONE;i++)
            feed_at(p,0x18,start_x,start_y,dir_y,0.5f);
        CHECK(p->state==ROUTE_FAILED);
        CHECK(p->failure==ROUTE_FAILURE_ENTRY_SPEED);
        CHECK(p->hexagon.state==HEXAGON_ENTERING);
        return;
    }
    CHECK(p->state==ROUTE_EXECUTING);
    CHECK(p->hexagon.state==HEXAGON_ENTERING);
    CHECK(p->failure==ROUTE_FAILURE_NONE);
    /* 正确锚点：位姿里的右顶点在正前方 31 cm，直行到还差一个枢轴提前量时
     * 进入 FOLLOWING 并开始 30° 入环枢轴。 */
    for(int i=0;i<120 && p->failure==ROUTE_FAILURE_NONE;i++) {
        feed_at(p,0x18,start_x,start_y,dir_y,0.5f);
        if(p->hexagon.state==HEXAGON_FOLLOWING) break;
    }
    CHECK(p->failure==ROUTE_FAILURE_NONE);
    CHECK(p->state==ROUTE_EXECUTING);
    CHECK(p->hexagon.state==HEXAGON_FOLLOWING);
    CHECK(p->hexagon.turning);
    CHECK(p->hexagon.turn_index==0);
    CHECK(fabsf(p->hexagon.target_heading-(HEXAGON_ENTRY_TURN_RAD))<1e-3f);
    CHECK(fabsf(p->hexagon.vertex_x_cm-327.5f)<0.05f);
    CHECK(fabsf(p->hexagon.vertex_y_cm-195.3f)<0.05f);
}
#endif

int main(void)
{
    const RouteStartPose *pose=route_scenario_start_pose();
    CHECK(pose!=NULL);
#if (ROUTE_SCHEME_SELECT == 8)
    CHECK(fabsf(pose->x_cm-345.0f)<0.01f);
    CHECK(fabsf(pose->y_cm-110.0f)<0.01f);
    CHECK(fabsf(pose->heading_rad-(float)M_PI*0.5f)<1e-4f);
    CHECK(route[0].action==HEXAGON);
    CHECK(fabsf(route[0].angle_deg-360.0f)<0.01f);

    RoutePlanner ring;
    run_ring(&ring,345.0f,110.0f,1.0f,false);
    CHECK(fabsf(ring.start_x_cm-345.0f)<0.01f);
    CHECK(fabsf(ring.start_y_cm-110.0f)<0.01f);

    RoutePlanner legacy;
    run_ring(&legacy,0.0f,110.0f,-1.0f,true);
#else
    /* 其它方案仍锚在生产起点 P(0,110) 朝北。 */
    CHECK(fabsf(pose->x_cm-ROUTE_START_X_CM)<0.01f);
    CHECK(fabsf(pose->y_cm-ROUTE_START_Y_CM)<0.01f);
    CHECK(fabsf(pose->heading_rad-ROUTE_START_HEADING_RAD)<1e-4f);
    RoutePlanner p;
    route_init(&p,route,route_count,NULL,NULL);
    CHECK(p.valid);
    CHECK(fabsf(p.start_x_cm-ROUTE_START_X_CM)<0.01f);
    CHECK(fabsf(p.start_y_cm-ROUTE_START_Y_CM)<0.01f);
    CHECK(fabsf(p.start_heading_rad-ROUTE_START_HEADING_RAD)<1e-4f);
#endif
    printf("PASS: ring-test start anchor and HEXAGON entry (scheme %d, %u checks)\n",
           ROUTE_SCHEME_SELECT,checks);
    return 0;
}
