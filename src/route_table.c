#include "route.h"

/* 2026 决赛正式赛道预设路径表（840 × 280 cm 场地，上下对称 A/B 双赛道 × 138/349/248/468 四种 45° 九宫格走法）
 *
 * 字段顺序（9 列，与 include/route.h 完全一致）：
 *   { segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 *     angle_deg, corner_arc_enabled, turn_approach_cm, arc_radius_cm }
 *
 * 编译期选择（include/motion_config.h 或 -D 编译参数覆盖）：
 *   ROUTE_TRACK_SIDE = ROUTE_TRACK_A (0, 默认) | ROUTE_TRACK_B (1, 上下对称镜像)
 *   ROUTE_GRID_MODE  = 138 (默认) | 349 | 248 | 468
 *   或直接指定 -DROUTE_SCHEME_SELECT=0..8：
 *     0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0 占位表)
 *     1: 赛道A · 九宫格138 (默认)
 *     2: 赛道A · 九宫格349
 *     3: 赛道A · 九宫格248
 *     4: 赛道B · 九宫格138 (上下对称)
 *     5: 赛道B · 九宫格349 (上下对称)
 *     6: 赛道B · 九宫格248 (上下对称)
 *     7: 赛道A · 九宫格468
 *     8: 赛道B · 九宫格468 (上下对称)
 *
 * 几何与调参说明（启用负压 ESC_ENABLED=1，全局上限 0.80；预增压 0.20，直道巡航 0.30，弯道/临近角点 0.40，末段冲刺关闭负压）：
 *   - 起点倒角 50->15->30 cm：紧凑切点枢轴 +45°/+45°（赛道B -45°/-45°），cruise=240/200、首弯关扇 65、启扇 75，第二弯 100 cm/s；
 *     首弯先降速，减少内轮减速与车身偏航响应期间的前冲，保留第二弯速度与灰度授权。
 *   - U 型阶梯缺口直冲（60×60×60 cm U 型槽顶边 60 cm 无白线区，规则允许不转弯直接冲过）：
 *     第2步采用 ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f)，在 step_L_top 即锁定 20 ms 历史航向与局部 2D 锚点，
 *     以 500 Hz 航向+横偏闭环高速直冲跨过 60 cm 无白线区（丢线不减速），越过 step_R_top 折角后连续 3 帧捕回窄线即归零重锚下一段；
 *   - U 出口捕线后计距，50 cm 后确认直线并锁航向。X 只校正切点里程，漏检也能过弯。
 *     预计探头扫到 X 后行驶 41 cm 起弧，首弧半径 15.4 cm，末弧 14.43 cm。理想内切圆两切点相距
 *     27.4/sin(60°) ≈ 31.64 cm，扣除两弧收尾和轮速响应占用的距离，弧间直行指令见 TRIANGLE_LINK_CM。
 *     末弧后保持航向至少 18 cm，捕线后重算九宫格门禁。
 *   - 45° 3×3 菱形九宫格（40 cm/格）：单处直穿合并为 80 cm 直段（门禁 58 cm, c=185, t=55），
 *     格内 7~22 行统一采用局部 INS 小半径滚动圆弧（R=CORNER_ARC_GRID_RADIUS_CM，单格 28 cm / c=55 / t=55）；
 *   - 非九宫格直角弯（24~27 行）：24 行 D_R->jog_L_top 保持 R=11.5，关扇 80、启扇 90 cm/s；
 *     25~27 行采用 ROUTE_INS_*_KEEP_R 单步 R=14.0 cm，巡航 195，弯速关扇 73/80/80、启扇 105/110/105 cm/s；
 *   - 右侧八字从 U0 授权到长直线全程局部惯导，A/B 路径镜像。
 *     ±150° 入环枢轴 → ∓120° 首弧 → 直穿 X → ±90° 次弧 → ±60° 末弧。
 *     次弧外扩量修正末弧起点，回正后沿长直线保持至少 EIGHT_ALIGN_CM。
 *     720.29 cm 长直线出弯回正后关闭负压减阻全速 240 cm/s 冲过终点, 丢线后停车。
 */

#if (ROUTE_SCHEME_SELECT == 0) /* 方案 0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0) */
const RouteStep route[] = {
    ROUTE_STOP(100.0f, 80, 50.0f),
};

#elif (ROUTE_SCHEME_SELECT == 1) /* 方案 1: 赛道A · 九宫格138 (默认) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,   45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S, -240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S, -120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,  -45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格138 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 1 -> 3 -> 8 (格内90°局部INS小半径滚动圆弧 R=9.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(0,1) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(1,0) -> G(0,0) 重访D_L (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(0,0) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(0,1) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(1,2) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(0,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(0,3) -> G(1,3) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,3) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(1,2) -> G(2,2)直穿 -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(3,2) -> G(3,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(2,1) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(3,2) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,   45.0f, true,   0.0f), /* 26: G(3,2) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_INS_LEFT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, 1, 14.0f), /* 25: 靠右守实线 */
    ROUTE_INS_LEFT_KEEP_R(   76.00f, 195, DASH_CORNER_SPEED_CM_S, -1, 14.0f), /* 26: 靠左守实线 */
    ROUTE_INS_RIGHT_KEEP_R( 130.00f, 195, DASH_EXIT_SPEED_CM_S, -1, 14.0f), /* 27: 靠左守实线 */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S,  150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S, -120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 2) /* 方案 2: 赛道A · 九宫格349 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,   45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S, -240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S, -120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,   45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格349 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 3 -> 9 (格内90°局部INS小半径滚动圆弧 R=9.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1)直穿 -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,2) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,2) -> G(0,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,3) -> G(1,3) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,3) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,2) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,2) -> G(2,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,3) -> G(3,3) 首访D_R (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,3) -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,2) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(2,3) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,  -45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_INS_LEFT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, 1, 14.0f), /* 25: 靠右守实线 */
    ROUTE_INS_LEFT_KEEP_R(   76.00f, 195, DASH_CORNER_SPEED_CM_S, -1, 14.0f), /* 26: 靠左守实线 */
    ROUTE_INS_RIGHT_KEEP_R( 130.00f, 195, DASH_EXIT_SPEED_CM_S, -1, 14.0f), /* 27: 靠左守实线 */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S,  150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S, -120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 3) /* 方案 3: 赛道A · 九宫格248 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,   45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S, -240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S, -120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,   45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格248 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 2 -> 8 (格内90°局部INS小半径滚动圆弧 R=9.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,1) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,2) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,2) -> G(3,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,1) -> G(2,2)直穿 -> G(2,3) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,  -45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_INS_LEFT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, 1, 14.0f), /* 25: 靠右守实线 */
    ROUTE_INS_LEFT_KEEP_R(   76.00f, 195, DASH_CORNER_SPEED_CM_S, -1, 14.0f), /* 26: 靠左守实线 */
    ROUTE_INS_RIGHT_KEEP_R( 130.00f, 195, DASH_EXIT_SPEED_CM_S, -1, 14.0f), /* 27: 靠左守实线 */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S,  150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S, -120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 4) /* 方案 4: 赛道B · 九宫格138 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,  -45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S,  240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S,  120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,   45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格138 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 1 -> 3 -> 8 (镜像, 格内90°局部INS小半径滚动圆弧 R=9.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(0,1) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(1,0) -> G(0,0) 重访D_L (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(0,0) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(0,1) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(1,2) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(0,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(0,3) -> G(1,3) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,3) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(1,2) -> G(2,2)直穿 -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(3,2) -> G(3,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(2,1) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(3,2) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,  -45.0f, true,   0.0f), /* 26: G(3,2) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_INS_RIGHT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90 R=14) */
    ROUTE_INS_RIGHT_KEEP_R(  76.00f, 195, DASH_CORNER_SPEED_CM_S,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90 R=14) */
    ROUTE_INS_LEFT_KEEP_R(  130.00f, 195, DASH_EXIT_SPEED_CM_S,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90 R=14) */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S, -150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 5) /* 方案 5: 赛道B · 九宫格349 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,  -45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S,  240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S,  120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,  -45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格349 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 3 -> 9 (镜像, 格内90°局部INS小半径滚动圆弧 R=9.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1)直穿 -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,2) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,2) -> G(0,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,3) -> G(1,3) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,3) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,2) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,2) -> G(2,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,3) -> G(3,3) 首访D_R (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,3) -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,2) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(2,3) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,   45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_INS_RIGHT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90 R=14) */
    ROUTE_INS_RIGHT_KEEP_R(  76.00f, 195, DASH_CORNER_SPEED_CM_S,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90 R=14) */
    ROUTE_INS_LEFT_KEEP_R(  130.00f, 195, DASH_EXIT_SPEED_CM_S,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90 R=14) */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S, -150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 6) /* 方案 6: 赛道B · 九宫格248 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,  -45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S,  240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S,  120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,  -45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格248 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 2 -> 8 (镜像, 格内90°局部INS小半径滚动圆弧 R=9.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,1) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,2) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,2) -> G(3,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,1) -> G(2,2)直穿 -> G(2,3) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,   45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_INS_RIGHT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90 R=14) */
    ROUTE_INS_RIGHT_KEEP_R(  76.00f, 195, DASH_CORNER_SPEED_CM_S,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90 R=14) */
    ROUTE_INS_LEFT_KEEP_R(  130.00f, 195, DASH_EXIT_SPEED_CM_S,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90 R=14) */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S, -150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 7) /* 方案 7: 赛道A · 九宫格468 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,   45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S, -240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S, -120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,  -45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格468 (L45圆弧) */
    /* === 468 图示左线，箭头 2、3 直穿 G(1,1)，其余每段一格 === */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /*  7: G(0,0) -> G(0,1) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /*  8: G(0,1) -> G(1,1)直穿 -> G(2,1) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /*  9: G(2,1) -> G(2,0) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(2,0) -> G(1,0) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,2) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,2) -> G(1,2) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,2) -> G(1,3) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,3) -> G(2,3) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(2,3) -> G(2,2) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(2,2) -> G(3,2) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(3,2) -> G(3,1) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(3,1) -> G(2,1) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,   45.0f, true,   0.0f), /* 23: G(3,2) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_INS_LEFT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, 1, 14.0f), /* 25: 靠右守实线 */
    ROUTE_INS_LEFT_KEEP_R(   76.00f, 195, DASH_CORNER_SPEED_CM_S, -1, 14.0f), /* 26: 靠左守实线 */
    ROUTE_INS_RIGHT_KEEP_R( 130.00f, 195, DASH_EXIT_SPEED_CM_S, -1, 14.0f), /* 27: 靠左守实线 */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S,  150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S, -120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,   60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 8) /* 方案 8: 赛道B · 九宫格468 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240, START_CHAMFER_SPEED_CM_S,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 200, 100.0f,  -45.0f, false, CHAMFER_EXIT_APPROACH_CM), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.0f, GAP_CROSS_SPEED_CM_S, GAP_CROSS_SPEED_CM_S, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_LINE_ARC(73.0f, 240, TRIANGLE_SPEED_CM_S,  240.0f, 41.0f, 15.4f), /* 3: X -> R -> Apex */
    ROUTE_HEXAGON_R(TRIANGLE_LINK_CM, TRIANGLE_SPEED_CM_S, TRIANGLE_SPEED_CM_S,  120.0f,  0.0f, 14.43f), /* 4: 穿 X -> B */
    ROUTE_INS_EXIT(18.0f, TRIANGLE_SPEED_CM_S),                                 /* 5: 直线捕线 */
    ROUTE_CUSTOM_TURN(100.00f, 240, GRID_ENTRY_SPEED_CM_S,   45.0f, true,   0.0f), /*  6: 捕线点 -> D_L 入九宫格468 (R45圆弧) */
    /* === 468 图示右线，箭头 2、3 直穿 G(1,1)，其余每段一格 === */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /*  7: G(0,0) -> G(0,1) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /*  8: G(0,1) -> G(1,1)直穿 -> G(2,1) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /*  9: G(2,1) -> G(2,0) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(2,0) -> G(1,0) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,2) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,2) -> G(1,2) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,2) -> G(1,3) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,3) -> G(2,3) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(2,3) -> G(2,2) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(2,2) -> G(3,2) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(3,2) -> G(3,1) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(3,1) -> G(2,1) */
    ROUTE_ARC_LEFT_R(  28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) */
    ROUTE_ARC_RIGHT_R( 28.00f, GRID_SPEED_CM_S, GRID_SPEED_CM_S, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) */
    ROUTE_CUSTOM_TURN( 26.00f, 80, 80.0f,  -45.0f, true,   0.0f), /* 23: G(3,2) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f, JOG_ENTRY_SPEED_CM_S, JOG_ENTRY_SPEED_CM_S),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_INS_RIGHT_KEEP_R(63.00f, 195, DASH_FIRST_SPEED_CM_S, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90 R=14) */
    ROUTE_INS_RIGHT_KEEP_R(  76.00f, 195, DASH_CORNER_SPEED_CM_S,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90 R=14) */
    ROUTE_INS_LEFT_KEEP_R(  130.00f, 195, DASH_EXIT_SPEED_CM_S,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90 R=14) */
    ROUTE_CUSTOM_TURN(       70.00f, 240,  EIGHT_ENTRY_SPEED_CM_S, -150.0f, false, EIGHT_ENTRY_APPROACH_CM), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  120.0f, 0.0f, EIGHT_UPPER_RADIUS_CM), /* 29: 第一环 */
    ROUTE_HEXAGON_R(         EIGHT_CROSS_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -90.0f, 0.0f, EIGHT_LOWER_RADIUS_CM), /* 30: 直穿 X 后绕第二环 */
    ROUTE_HEXAGON_R(       EIGHT_RETURN_CM, EIGHT_SPEED_CM_S, EIGHT_SPEED_CM_S,  -60.0f, 0.0f, EIGHT_RETURN_RADIUS_CM), /* 31: L5->L4->ret_R 纯惯导回正，忽略短横线 */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 32: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};
#else
#error "Unsupported ROUTE_SCHEME_SELECT value"
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
