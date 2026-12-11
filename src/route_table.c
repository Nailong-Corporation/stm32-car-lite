#include "route.h"

/* 2026 决赛正式赛道预设路径表（840 × 280 cm 场地，上下对称 A/B 双赛道 × 138/349/248 三种 45° 九宫格走法）
 *
 * 字段顺序（9 列，与 include/route.h 完全一致）：
 *   { segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 *     angle_deg, corner_arc_enabled, turn_approach_cm, arc_radius_cm }
 *
 * 编译期选择（include/motion_config.h 或 -D 编译参数覆盖）：
 *   ROUTE_TRACK_SIDE = ROUTE_TRACK_A (0, 默认) | ROUTE_TRACK_B (1, 上下对称镜像)
 *   ROUTE_GRID_MODE  = 138 (默认) | 349 | 248
 *   或直接指定 -DROUTE_SCHEME_SELECT=0..6：
 *     0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0 占位表)
 *     1: 赛道A · 九宫格138 (默认)
 *     2: 赛道A · 九宫格349
 *     3: 赛道A · 九宫格248
 *     4: 赛道B · 九宫格138 (上下对称)
 *     5: 赛道B · 九宫格349 (上下对称)
 *     6: 赛道B · 九宫格248 (上下对称)
 *
 * 几何与调参说明（启用负压 ESC_ENABLED=1，全局上限 0.80；非九宫格弯道/制动增压至 0.80，九宫格内恒定 0.60 不升压，末段冲刺关闭负压；九宫格冻结零改动）：
 *   - 起点倒角 50->15->30 cm：紧凑切点枢轴 +45°/+45°（赛道B -45°/-45°），cruise=240/200、turn=85 cm/s；
 *   - U 型阶梯缺口直冲（60×60×60 cm U 型槽顶边 60 cm 无白线区，规则允许不转弯直接冲过）：
 *     第2步采用 ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f)，在 step_L_top 即锁定 20 ms 历史航向与局部 2D 锚点，
 *     以 500 Hz 航向+横偏闭环高速直冲跨过 60 cm 无白线区（丢线不减速），越过 step_R_top 折角后连续 3 帧捕回窄线即归零重锚下一段；
 *   - 60° 等边三角形三处 120° 锐角折弯：仿真证实反绕 +240° 优弧多绕 ~250 cm 且侧滑更慢，故采用负压高速紧凑切点枢轴（turn=105 cm/s, ap=5.5f）；
 *   - 45° 3×3 菱形九宫格（40 cm/格）：完全冻结零改动，单处直穿合并为 80 cm 直段（门禁 58 cm, c=185, t=50），
 *     格内 7~22 行统一采用局部 INS 小半径滚动圆弧（R=CORNER_ARC_GRID_RADIUS_CM，单格 28 cm / c=50 / t=50）；
 *   - 非九宫格直角弯（24~27 行）：采用 cruise==turn 零弯前降速（24 行 D_R->jog_L_top 保持 R=11.5 / 75 cm/s 兼顾 248 反弯切入；
 *     25~27 行采用 ROUTE_ARC_*_KEEP_R 单步 R=14.0 cm / 130 cm/s 弯前不降速连续过弯）；
 *   - 右侧 8 字双复合多边形（结合局部惯导）：采用“上环逆时针→下环顺时针”路径 B：
 *     v140_top -> U0(±150°紧凑枢轴 c=240, t=95, ap=10 入上环左侧) ->
 *     U0->U1->U2->U3(ROUTE_HEXAGON_R 局部 INS 优弧画圆 R=28.5 cm / 150 cm/s / ∓120° 直接高速绕过两处 60° 尖角直达 U2->U3) ->
 *     U3(八字中心 24 cm 门禁 1 cm, c=130 / t=115 / ±6° 紧凑枢轴 ap=5 对齐 U3->L5) ->
 *     L5(右下折角 50 cm 门禁 27 cm, 紧凑切点枢轴 c=160 / t=90 / ±78° / ap=5, 匹配实赛内收斜边) ->
 *     L4/ret_R(纯惯导直冲 54 cm 门禁 31 cm 避开底边横线, 见底边长直道即 c=160 / t=80 / ±60° 枢轴) ->
 *     720.29 cm 长直线出弯回正后关闭负压减阻全速 240 cm/s 冲过终点, 丢线后停车。
 */

#if (ROUTE_SCHEME_SELECT == 0) /* 方案 0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0) */
const RouteStep route[] = {
    ROUTE_STOP(100.0f, 80, 50.0f),
};

#elif (ROUTE_SCHEME_SELECT == 1) /* 方案 1: 赛道A · 九宫格138 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240,  85.0f,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 18.00f, 200,  85.0f,   45.0f, false,  0.5f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 105.0f, -120.0f, false,  5.5f), /*  3: step_R_top -> R (过60°交叉X, L120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 200, 105.0f, -120.0f, false,  5.5f), /*  4: R -> Apex (L120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 240, 105.0f, -120.0f, false,  5.5f), /*  5: Apex -> B (过60°交叉X, L120负压快枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,  -45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格138 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 1 -> 3 -> 8 (格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(0,1) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(1,0) -> G(0,0) 重访D_L (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(0,0) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(0,1) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(1,2) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(0,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(0,3) -> G(1,3) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,3) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(1,2) -> G(2,2)直穿 -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(3,2) -> G(3,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(2,1) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(3,2) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,   45.0f, true,   0.0f), /* 26: G(3,2) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f,  75,  75.0f),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_ARC_LEFT_KEEP_R(   48.00f, 130, 130.0f, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (L90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_ARC_LEFT_KEEP_R(   76.00f, 130, 130.0f, -1, 14.0f),             /* 26: jog_L_bot -> v140_bot (L90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_ARC_RIGHT_KEEP_R( 130.00f, 130, 130.0f, -1, 14.0f),             /* 27: v140_bot -> v140_top (R90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_CUSTOM_TURN(       81.00f, 240,  95.0f,  150.0f, false, 10.0f), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, 150, 150.0f, -120.0f, 0.0f, 28.5f),  /* 29: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN(       24.00f, 130, 115.0f,    6.0f, false,  5.0f), /* 30: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN(       50.00f, 160,  90.0f,   78.0f, false,  5.0f), /* 31: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过78°尖角对齐实赛内收斜边) */
    ROUTE_CUSTOM_TURN(       54.00f, 160,  80.0f,   60.0f, false, 24.0f), /* 32: L5->L4->ret_R (纯惯导直冲门禁31cm跨过八字底边横线, 见底边长直道即R60上240巡线) */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 33: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 2) /* 方案 2: 赛道A · 九宫格349 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240,  85.0f,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 18.00f, 200,  85.0f,   45.0f, false,  0.5f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 105.0f, -120.0f, false,  5.5f), /*  3: step_R_top -> R (过60°交叉X, L120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 200, 105.0f, -120.0f, false,  5.5f), /*  4: R -> Apex (L120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 240, 105.0f, -120.0f, false,  5.5f), /*  5: Apex -> B (过60°交叉X, L120负压快枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,   45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格349 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 3 -> 9 (格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1)直穿 -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,2) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,2) -> G(0,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,3) -> G(1,3) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,3) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,2) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,2) -> G(2,3) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,3) -> G(3,3) 首访D_R (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,3) -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,2) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(2,3) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,  -45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f,  75,  75.0f),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_ARC_LEFT_KEEP_R(   48.00f, 130, 130.0f, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (L90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_ARC_LEFT_KEEP_R(   76.00f, 130, 130.0f, -1, 14.0f),             /* 26: jog_L_bot -> v140_bot (L90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_ARC_RIGHT_KEEP_R( 130.00f, 130, 130.0f, -1, 14.0f),             /* 27: v140_bot -> v140_top (R90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_CUSTOM_TURN(       81.00f, 240,  95.0f,  150.0f, false, 10.0f), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, 150, 150.0f, -120.0f, 0.0f, 28.5f),  /* 29: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN(       24.00f, 130, 115.0f,    6.0f, false,  5.0f), /* 30: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN(       50.00f, 160,  90.0f,   78.0f, false,  5.0f), /* 31: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过78°尖角对齐实赛内收斜边) */
    ROUTE_CUSTOM_TURN(       54.00f, 160,  80.0f,   60.0f, false, 24.0f), /* 32: L5->L4->ret_R (纯惯导直冲门禁31cm跨过八字底边横线, 见底边长直道即R60上240巡线) */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 33: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 3) /* 方案 3: 赛道A · 九宫格248 */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 240,  85.0f,   45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 18.00f, 200,  85.0f,   45.0f, false,  0.5f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 105.0f, -120.0f, false,  5.5f), /*  3: step_R_top -> R (过60°交叉X, L120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 200, 105.0f, -120.0f, false,  5.5f), /*  4: R -> Apex (L120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 240, 105.0f, -120.0f, false,  5.5f), /*  5: Apex -> B (过60°交叉X, L120负压快枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,   45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格248 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 2 -> 8 (格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(0,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,1) -> G(0,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,2) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,2) -> G(3,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,1) -> G(2,2)直穿 -> G(2,3) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,  -45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与底边终点 === */
    ROUTE_ARC_RIGHT(         24.00f,  75,  75.0f),                        /* 24: D_R -> jog_L_top (R90不降速, R=11.5保248切入) */
    ROUTE_ARC_LEFT_KEEP_R(   48.00f, 130, 130.0f, -1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (L90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_ARC_LEFT_KEEP_R(   76.00f, 130, 130.0f, -1, 14.0f),             /* 26: jog_L_bot -> v140_bot (L90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_ARC_RIGHT_KEEP_R( 130.00f, 130, 130.0f, -1, 14.0f),             /* 27: v140_bot -> v140_top (R90不降速R=14, 右侧虚线靠左守实线) */
    ROUTE_CUSTOM_TURN(       81.00f, 240,  95.0f,  150.0f, false, 10.0f), /* 28: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, 150, 150.0f, -120.0f, 0.0f, 28.5f),  /* 29: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN(       24.00f, 130, 115.0f,    6.0f, false,  5.0f), /* 30: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN(       50.00f, 160,  90.0f,   78.0f, false,  5.0f), /* 31: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过78°尖角对齐实赛内收斜边) */
    ROUTE_CUSTOM_TURN(       54.00f, 160,  80.0f,   60.0f, false, 24.0f), /* 32: L5->L4->ret_R (纯惯导直冲门禁31cm跨过八字底边横线, 见底边长直道即R60上240巡线) */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 33: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 4) /* 方案 4: 赛道B · 九宫格138 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240,  85.0f,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 18.00f, 200,  85.0f,  -45.0f, false,  0.5f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 105.0f,  120.0f, false,  5.5f), /*  3: step_R_top -> R (过60°交叉X, R120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 200, 105.0f,  120.0f, false,  5.5f), /*  4: R -> Apex (R120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 240, 105.0f,  120.0f, false,  5.5f), /*  5: Apex -> B (过60°交叉X, R120负压快枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,   45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格138 (R45圆弧) */
    /* === 45° 3×3 菱形九宫格: 1 -> 3 -> 8 (镜像, 格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(0,1) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(1,0) -> G(0,0) 重访D_L (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(0,0) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(0,1) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(1,2) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(0,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(0,3) -> G(1,3) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,3) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(1,2) -> G(2,2)直穿 -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(3,2) -> G(3,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(2,1) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(3,2) (R90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,  -45.0f, true,   0.0f), /* 26: G(3,2) -> D_R 出九宫格 (L45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f,  75,  75.0f),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_ARC_RIGHT_KEEP_R(  48.00f, 130, 130.0f,  1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_ARC_RIGHT_KEEP_R(  76.00f, 130, 130.0f,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_ARC_LEFT_KEEP_R(  130.00f, 130, 130.0f,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_CUSTOM_TURN(       81.00f, 240,  95.0f, -150.0f, false, 10.0f), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, 150, 150.0f,  120.0f, 0.0f, 28.5f),  /* 29: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN(       24.00f, 130, 115.0f,   -6.0f, false,  5.0f), /* 30: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN(       50.00f, 160,  90.0f,  -78.0f, false,  5.0f), /* 31: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过-78°尖角对齐实赛内收斜边) */
    ROUTE_CUSTOM_TURN(       54.00f, 160,  80.0f,  -60.0f, false, 24.0f), /* 32: L5->L4->ret_R (纯惯导直冲门禁31cm跨过八字顶边横线, 见顶边长直道即L60上240巡线) */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 33: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 5) /* 方案 5: 赛道B · 九宫格349 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240,  85.0f,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 18.00f, 200,  85.0f,  -45.0f, false,  0.5f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 105.0f,  120.0f, false,  5.5f), /*  3: step_R_top -> R (过60°交叉X, R120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 200, 105.0f,  120.0f, false,  5.5f), /*  4: R -> Apex (R120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 240, 105.0f,  120.0f, false,  5.5f), /*  5: Apex -> B (过60°交叉X, R120负压快枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,  -45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格349 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 3 -> 9 (镜像, 格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1)直穿 -> G(1,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,2) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,2) -> G(0,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,3) -> G(1,3) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,3) -> G(1,2) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,2) -> G(2,2) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,2) -> G(2,3) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,3) -> G(3,3) 首访D_R (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,3) -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,2) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,2) -> G(2,3) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,   45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f,  75,  75.0f),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_ARC_RIGHT_KEEP_R(  48.00f, 130, 130.0f,  1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_ARC_RIGHT_KEEP_R(  76.00f, 130, 130.0f,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_ARC_LEFT_KEEP_R(  130.00f, 130, 130.0f,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_CUSTOM_TURN(       81.00f, 240,  95.0f, -150.0f, false, 10.0f), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, 150, 150.0f,  120.0f, 0.0f, 28.5f),  /* 29: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN(       24.00f, 130, 115.0f,   -6.0f, false,  5.0f), /* 30: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN(       50.00f, 160,  90.0f,  -78.0f, false,  5.0f), /* 31: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过-78°尖角对齐实赛内收斜边) */
    ROUTE_CUSTOM_TURN(       54.00f, 160,  80.0f,  -60.0f, false, 24.0f), /* 32: L5->L4->ret_R (纯惯导直冲门禁31cm跨过八字顶边横线, 见顶边长直道即L60上240巡线) */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 33: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};

#elif (ROUTE_SCHEME_SELECT == 6) /* 方案 6: 赛道B · 九宫格248 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型缺口直冲与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 240,  85.0f,  -45.0f, false,  0.5f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 18.00f, 200,  85.0f,  -45.0f, false,  0.5f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f),                 /*  2: chamf_top -> step_L_top -> step_R_top (直冲跨过60cm U型缺口, 保持位姿丢线不减速) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 105.0f,  120.0f, false,  5.5f), /*  3: step_R_top -> R (过60°交叉X, R120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 200, 105.0f,  120.0f, false,  5.5f), /*  4: R -> Apex (R120负压快枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 240, 105.0f,  120.0f, false,  5.5f), /*  5: Apex -> B (过60°交叉X, R120负压快枢轴) */
    ROUTE_CUSTOM_TURN(130.00f, 240, 85.0f,  -45.0f, true,   0.0f), /*  9: B -> D_L 入九宫格248 (L45圆弧) */
    /* === 45° 3×3 菱形九宫格: 4 -> 2 -> 8 (镜像, 格内90°局部INS小半径滚动圆弧 R=11.5, 单格28/55/55, 直穿58/185/55) === */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 10: G(0,0) -> G(1,0) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 11: G(1,0) -> G(1,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 12: G(1,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 13: G(2,1) -> G(2,0) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 14: G(2,0) -> G(1,0) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 15: G(1,0) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 16: G(1,1) -> G(0,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 17: G(0,1) -> G(0,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 18: G(0,2) -> G(1,2) (L90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 19: G(1,2) -> G(1,1) (R90圆弧) */
    ROUTE_ARC_RIGHT_R( 28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 20: G(1,1) -> G(2,1) (R90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 21: G(2,1) -> G(2,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 22: G(2,2) -> G(3,2) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 23: G(3,2) -> G(3,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  28.00f,  50, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 24: G(3,1) -> G(2,1) (L90圆弧) */
    ROUTE_ARC_LEFT_R(  58.00f, 185, 50.0f, CORNER_ARC_GRID_RADIUS_CM), /* 25: G(2,1) -> G(2,2)直穿 -> G(2,3) (L90圆弧) */
    ROUTE_CUSTOM_TURN( 26.00f,  90, 75.0f,   45.0f, true,   0.0f), /* 26: G(2,3) -> D_R 出九宫格 (R45圆弧) */
    /* === 中段阶梯、140cm竖直段、8字双复合多边形与顶边终点 (镜像) === */
    ROUTE_ARC_LEFT(          24.00f,  75,  75.0f),                        /* 24: D_R -> jog_L_top (L90不降速, R=11.5保248切入) */
    ROUTE_ARC_RIGHT_KEEP_R(  48.00f, 130, 130.0f,  1, 14.0f),             /* 25: jog_L_top -> jog_L_bot (R90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_ARC_RIGHT_KEEP_R(  76.00f, 130, 130.0f,  1, 14.0f),             /* 26: jog_L_bot -> v140_bot (R90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_ARC_LEFT_KEEP_R(  130.00f, 130, 130.0f,  1, 14.0f),             /* 27: v140_bot -> v140_top (L90不降速R=14, 左侧虚线靠右守实线) */
    ROUTE_CUSTOM_TURN(       81.00f, 240,  95.0f, -150.0f, false, 10.0f), /* 28: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(          1.00f, 150, 150.0f,  120.0f, 0.0f, 28.5f),  /* 29: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN(       24.00f, 130, 115.0f,   -6.0f, false,  5.0f), /* 30: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN(       50.00f, 160,  90.0f,  -78.0f, false,  5.0f), /* 31: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, 紧凑枢轴ap=5过-78°尖角对齐实赛内收斜边) */
    ROUTE_CUSTOM_TURN(       54.00f, 160,  80.0f,  -60.0f, false, 24.0f), /* 32: L5->L4->ret_R (纯惯导直冲门禁31cm跨过八字顶边横线, 见顶边长直道即L60上240巡线) */
    ROUTE_STOP_SPRINT(      680.00f, 240),                                /* 33: ret_R -> ret_L (720.29cm直道回正后关负压全速冲线不减速, 越过终点丢线后停车) */
};
#else
#error "Unsupported ROUTE_SCHEME_SELECT value"
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
