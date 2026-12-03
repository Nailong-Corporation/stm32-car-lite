#include "route.h"

/* 通用路径表模板（支持弯道连续高速巡线、斜向分叉选边与大角度急弯，PRESET_ROUTE_ENABLED 默认为 0）。
 *
 * 字段顺序：
 *   { segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 *     angle_deg, corner_arc_enabled, turn_approach_cm }
 *
 * 规则说明：
 *   - 低角度缓弯无需单独建项，直接将弧长并入本段 segment_length_cm，由高速巡线自然通过；
 *   - 分叉路口使用 FORK_LEFT / FORK_RIGHT（或 ROUTE_FORK_LEFT / ROUTE_FORK_RIGHT 宏），
 *     到达段距门禁后自动靠左/靠右选边高速巡线，不做陀螺仪定点转向；
 *   - 90° 或大角度急弯使用 LEFT / RIGHT / CUSTOM_TURN（corner_arc_enabled=true 走局部 INS 滚动圆弧，
 *     false 走切点枢轴）；
 *   - 末项必须为 STOP，中途不得出现 STOP，turn_speed <= cruise_speed <= VEHICLE_MAX_SPEED_CM_S；
 *   - STOP 语义随 ROUTE_REPEAT_COUNT 变化：默认 ROUTE_REPEAT_COUNT=1U 表示单圈终点停车（ROUTE_FINISHED）；
 *     设为 0U（无限循环）或 >1U（多圈）时，非末轮 STOP 按 ROUTE_REPEAT_ACTION 闭合转向回第 0 项，
 *     且 1 行 STOP + ROUTE_REPEAT_COUNT=0U 会被 route_init() 判定为非法表。
 */
#define TURN_RIGHT_ANGLE_STRAIGHT_CM  5.5f

const RouteStep route[] = {
    ROUTE_STOP(100.0f, 80, 50.0f),
};

const size_t route_count = sizeof(route) / sizeof(route[0]);
