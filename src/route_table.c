#include "route.h"

/* 通用路径表占位模板（决赛新赛道地图与规则待定，PRESET_ROUTE_ENABLED 默认为 0）。
 *
 * 字段顺序：
 *   {junction_count, turn_speed, action, cruise_speed, angle_deg,
 *    corner_arc_enabled, segment_length_cm, short_link_cm(保留填0), turn_approach_cm}
 *
 * 说明：
 *   - 启用 PRESET_ROUTE_ENABLED=1 时按本表执行：正段距门禁 -> 灰度节点确认 -> 入口轮速门禁 -> 动作；
 *   - corner_arc_enabled=true 使用局部 INS 滚动圆弧（R = CORNER_ARC_RADIUS_CM）；
 *   - corner_arc_enabled=false 使用紧凑切点枢轴（先直走 turn_approach_cm，再陀螺仪闭环转到设定角）；
 *   - HEXAGON 使用动态锚定的局部 INS 圆弧绕环（R = HEXAGON_ARC_RADIUS_CM）；
 *   - 末项必须为 STOP，中途不得出现 STOP，turn_speed <= cruise_speed <= WHEEL_TARGET_MAX_CM_S。
 */
#define TURN_RIGHT_ANGLE_STRAIGHT_CM  5.5f

const RouteStep route[] = {
    { 1, 50.0f, STOP, 80, 0.0f, false, 100.0f, 0.0f, 0.0f },
};

const size_t route_count = sizeof(route) / sizeof(route[0]);
