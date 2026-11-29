/* 换赛道移植边界：路线表的行数上限必须显式生效。
 *
 * 旧实现只在 pose_valid 里比较 ROUTE_MAX_STEPS（`count<=ROUTE_MAX_STEPS`），
 * 于是表内行数一旦超过上限，route_init 仍然判定合法，但位姿导航被**静默**关掉：
 * 滚动圆弧、弯前减速包络、环岛顶点校验、位姿横偏回线全部不生效，车退化成
 * “只靠灰度 + 无接近段枢轴”，换一条更长的赛道就会在第一个弯切角/冲出，
 * 而且没有任何错误提示。现在超限直接判非法（START 后 ROUTE_FAILED/INVALID）。
 */
#include "route.h"
#include <assert.h>
#include <stdio.h>

static unsigned checks;
#define CHECK(x) do { ++checks; assert(x); } while (0)
static RouteStep steps[65];

static void fill(size_t rows)
{
    for(size_t i=0;i+1<rows;++i)
        steps[i]=(RouteStep){ 300.0f, 1, CUSTOM_TURN, 60, 20.0f, 90.0f, false, 0.0f };
    steps[rows-1]=(RouteStep){ 100.0f, 1, STOP, 60, 20.0f, 0.0f, false, 0.0f };
}
static bool pose_nav_alive(size_t rows)
{
    fill(rows);
    RoutePlanner p;route_init(&p,steps,rows,NULL,NULL);
    CHECK(p.valid);
    route_start(&p,0,0);
    CHECK(p.state==ROUTE_FOLLOW);
    route_set_speed(&p,5,5);
    route_update_pose(&p,gray_classify(0x18,true,0),1.0f,0,5,0,110);
    return p.pose_valid && p.pose_mode;
}
int main(void)
{
    /* The production table already needs 30 rows; 33 used to lose pose nav. */
    CHECK(pose_nav_alive(33));
    CHECK(pose_nav_alive(ROUTE_MAX_STEPS));
    /* Above the cap the table must be rejected, not silently downgraded. */
    fill(ROUTE_MAX_STEPS+1U);
    RoutePlanner p;route_init(&p,steps,ROUTE_MAX_STEPS+1U,NULL,NULL);
    CHECK(!p.valid);
    CHECK(p.state==ROUTE_FAILED && p.failure==ROUTE_FAILURE_INVALID);
    printf("PASS: rows<=%u keep pose navigation, over-cap tables fail loudly (%u checks)\n",
           (unsigned)ROUTE_MAX_STEPS,checks);
    return 0;
}
