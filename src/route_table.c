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
 * 几何与调参说明（已通过全赛道闭环仿真验证：A/B × 138/349/248 × 零负压弱摩擦 × 线宽 2.0/2.5/3.0 cm × 虚线密度/相位扰动）：
 *   - 起点倒角 50->15->30 cm：使用紧凑切点枢轴 +45°/+45°（赛道B -45°/-45°），段2取 20 cm 紧贴倒角转点；
 *   - U 型阶梯中间密集虚线抄近道（60×60×60 cm 中腰 30 cm 处新增同宽密集虚线）：
 *     第2步于 step_L_top 做 R=11.5 滚动圆弧，第3步采用 ROUTE_HEXAGON_R（7.5 cm / R=11.5 / ∓90°）局部 INS 圆弧紧贴切入虚线抄近道，
 *     第4步沿 60 cm 密集虚线高速巡线（44 cm 门禁）并在 step_R_mid T 口做 R=11.5 滚动圆弧，第5步采用 ROUTE_HEXAGON_R（8.5 cm / R=11.5 / ±90°）平滑汇入上/下直道；
 *   - 60° 等边三角形三处 120° 锐角折弯：使用紧凑切点枢轴（corner_arc_enabled=false, turn_approach_cm=8.0f）；
 *   - 45° 3×3 菱形九宫格（40 cm/格）：单处直穿交叉合并为 80 cm 直段（门禁 58 cm, c=185, t=50），
 *     格内 10~25 行统一采用局部 INS 小半径滚动圆弧（R=CORNER_ARC_GRID_RADIUS_CM=9.5 cm，单格 28 cm / c=50 / t=50，无负压全程内轮正转）；
 *   - 右侧 8 字双复合多边形（共 37 行，结合局部惯导）：采用“上环逆时针→下环顺时针”路径 B：
 *     v140_top -> U0(±150°紧凑枢轴 ap=10 入上环左侧) ->
 *     U0->U1->U2->U3(ROUTE_HEXAGON_R 局部 INS 圆弧 R=28.5 cm / 95 cm/s / ∓120° 直接高速绕过两处 60° 尖角直达 U2->U3) ->
 *     U3(八字中心 24 cm 门禁 1 cm, ±6° 紧凑枢轴 ap=5 对齐 U3->L5) ->
 *     L5(右下折角 50 cm 门禁 27 cm, ROUTE_CUSTOM_TURN_R R=14.0 cm 滚动圆弧 80 cm/s / ±72°) ->
 *     L4/ret_R(纯惯导直冲 25 cm 跨过底边横线至长直道再做 ±72° 枢轴) -> 10 cm 终点 T 杠停车。
 */

#if (ROUTE_SCHEME_SELECT == 0) /* 方案 0: 纯高速巡线 (PRESET_ROUTE_ENABLED=0) */
const RouteStep route[] = {
    ROUTE_STOP(100.0f, 80, 50.0f),
};

#elif (ROUTE_SCHEME_SELECT == 1) /* 方案 1: 赛道A · 九宫格138 */
const RouteStep route[] = {
    /* === 起点段、U型阶梯虚线抄近道与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,   45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,   45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_ARC_RIGHT(   22.00f, 105, 55.0f),                        /*  2: chamf_top -> step_L_top (R90圆弧) */
    ROUTE_HEXAGON_R(    7.50f,  65, 60.0f,  -90.0f, 0.0f, 11.5f),  /*  3: step_L_top -> step_L_mid (局部INS L90圆弧 R=11.5 切入中间密集虚线抄近道) */
    ROUTE_ARC_LEFT(    44.00f, 165, 60.0f),                        /*  4: step_L_mid -> step_R_mid (60cm密集虚线抄近道, T口L90圆弧) */
    ROUTE_HEXAGON_R(    8.50f,  65, 60.0f,   90.0f, 0.0f, 11.5f),  /*  5: step_R_mid -> step_R_top (局部INS R90圆弧 R=11.5 汇入上侧直道) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f, -120.0f, false,  8.0f), /*  6: step_R_top -> R (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f, -120.0f, false,  8.0f), /*  7: R -> Apex (L120枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 165, 60.0f, -120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, L120枢轴) */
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
    ROUTE_ARC_RIGHT(   24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (R90) */
    ROUTE_ARC_LEFT(    48.00f, 205, 65.0f),                        /* 28: jog_L_top -> jog_L_bot (L90) */
    ROUTE_ARC_LEFT(    82.00f, 235, 65.0f),                        /* 29: jog_L_bot -> v140_bot (L90) */
    ROUTE_ARC_RIGHT(  145.00f, 240, 65.0f),                        /* 30: v140_bot -> v140_top (R90) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f,  150.0f, false, 10.0f), /* 31: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f, -120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,    6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN_R(50.00f, 145, 80.0f,  72.0f, true,   0.0f, 14.0f), /* 34: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, R=14.0滚动圆弧过72°尖角) */
    ROUTE_CUSTOM_TURN( 48.00f, 130, 75.0f,   72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字底边横线, 见底边长直道即R72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 2) /* 方案 2: 赛道A · 九宫格349 */
const RouteStep route[] = {
    /* === 起点段、U型阶梯虚线抄近道与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,   45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,   45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_ARC_RIGHT(   22.00f, 105, 55.0f),                        /*  2: chamf_top -> step_L_top (R90圆弧) */
    ROUTE_HEXAGON_R(    7.50f,  65, 60.0f,  -90.0f, 0.0f, 11.5f),  /*  3: step_L_top -> step_L_mid (局部INS L90圆弧 R=11.5 切入中间密集虚线抄近道) */
    ROUTE_ARC_LEFT(    44.00f, 165, 60.0f),                        /*  4: step_L_mid -> step_R_mid (60cm密集虚线抄近道, T口L90圆弧) */
    ROUTE_HEXAGON_R(    8.50f,  65, 60.0f,   90.0f, 0.0f, 11.5f),  /*  5: step_R_mid -> step_R_top (局部INS R90圆弧 R=11.5 汇入上侧直道) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f, -120.0f, false,  8.0f), /*  6: step_R_top -> R (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f, -120.0f, false,  8.0f), /*  7: R -> Apex (L120枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 165, 60.0f, -120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, L120枢轴) */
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
    ROUTE_ARC_RIGHT(   24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (R90) */
    ROUTE_ARC_LEFT(    48.00f, 205, 65.0f),                        /* 28: jog_L_top -> jog_L_bot (L90) */
    ROUTE_ARC_LEFT(    82.00f, 235, 65.0f),                        /* 29: jog_L_bot -> v140_bot (L90) */
    ROUTE_ARC_RIGHT(  145.00f, 240, 65.0f),                        /* 30: v140_bot -> v140_top (R90) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f,  150.0f, false, 10.0f), /* 31: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f, -120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,    6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN_R(50.00f, 145, 80.0f,  72.0f, true,   0.0f, 14.0f), /* 34: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, R=14.0滚动圆弧过72°尖角) */
    ROUTE_CUSTOM_TURN( 48.00f, 130, 75.0f,   72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字底边横线, 见底边长直道即R72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 3) /* 方案 3: 赛道A · 九宫格248 */
const RouteStep route[] = {
    /* === 起点段、U型阶梯虚线抄近道与60°等边三角形 === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,   45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (+45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,   45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (+45°枢轴) */
    ROUTE_ARC_RIGHT(   22.00f, 105, 55.0f),                        /*  2: chamf_top -> step_L_top (R90圆弧) */
    ROUTE_HEXAGON_R(    7.50f,  65, 60.0f,  -90.0f, 0.0f, 11.5f),  /*  3: step_L_top -> step_L_mid (局部INS L90圆弧 R=11.5 切入中间密集虚线抄近道) */
    ROUTE_ARC_LEFT(    44.00f, 165, 60.0f),                        /*  4: step_L_mid -> step_R_mid (60cm密集虚线抄近道, T口L90圆弧) */
    ROUTE_HEXAGON_R(    8.50f,  65, 60.0f,   90.0f, 0.0f, 11.5f),  /*  5: step_R_mid -> step_R_top (局部INS R90圆弧 R=11.5 汇入上侧直道) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f, -120.0f, false,  8.0f), /*  6: step_R_top -> R (过60°交叉X, L120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f, -120.0f, false,  8.0f), /*  7: R -> Apex (L120枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 165, 60.0f, -120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, L120枢轴) */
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
    ROUTE_ARC_RIGHT(   24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (R90) */
    ROUTE_ARC_LEFT(    48.00f, 205, 65.0f),                        /* 28: jog_L_top -> jog_L_bot (L90) */
    ROUTE_ARC_LEFT(    82.00f, 235, 65.0f),                        /* 29: jog_L_bot -> v140_bot (L90) */
    ROUTE_ARC_RIGHT(  145.00f, 240, 65.0f),                        /* 30: v140_bot -> v140_top (R90) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f,  150.0f, false, 10.0f), /* 31: v140_top -> U0 (R150紧凑枢轴入上环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f, -120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕上环 (R=28.5, L120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,    6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调+6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN_R(50.00f, 145, 80.0f,  72.0f, true,   0.0f, 14.0f), /* 34: U3->L5 环岛右下折角 (门禁27cm/脱线33cm, R=14.0滚动圆弧过72°尖角) */
    ROUTE_CUSTOM_TURN( 48.00f, 130, 75.0f,   72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字底边横线, 见底边长直道即R72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 4) /* 方案 4: 赛道B · 九宫格138 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型阶梯虚线抄近道与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,  -45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,  -45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_ARC_LEFT(    22.00f, 105, 55.0f),                        /*  2: chamf_top -> step_L_top (L90圆弧) */
    ROUTE_HEXAGON_R(    7.50f,  65, 60.0f,   90.0f, 0.0f, 11.5f),  /*  3: step_L_top -> step_L_mid (局部INS R90圆弧 R=11.5 切入中间密集虚线抄近道) */
    ROUTE_ARC_RIGHT(   44.00f, 165, 60.0f),                        /*  4: step_L_mid -> step_R_mid (60cm密集虚线抄近道, T口R90圆弧) */
    ROUTE_HEXAGON_R(    8.50f,  65, 60.0f,  -90.0f, 0.0f, 11.5f),  /*  5: step_R_mid -> step_R_top (局部INS L90圆弧 R=11.5 汇入下侧直道) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f,  120.0f, false,  8.0f), /*  6: step_R_top -> R (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f,  120.0f, false,  8.0f), /*  7: R -> Apex (R120枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 165, 60.0f,  120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, R120枢轴) */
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
    ROUTE_ARC_LEFT(    24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (L90) */
    ROUTE_ARC_RIGHT(   48.00f, 205, 65.0f),                        /* 28: jog_L_top -> jog_L_bot (R90) */
    ROUTE_ARC_RIGHT(   82.00f, 235, 65.0f),                        /* 29: jog_L_bot -> v140_bot (R90) */
    ROUTE_ARC_LEFT(   145.00f, 240, 65.0f),                        /* 30: v140_bot -> v140_top (L90) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f, -150.0f, false, 10.0f), /* 31: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f,  120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,   -6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN_R(50.00f, 145, 80.0f, -72.0f, true,   0.0f, 14.0f), /* 34: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, R=14.0滚动圆弧过-72°尖角) */
    ROUTE_CUSTOM_TURN( 48.00f, 130, 75.0f,  -72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字顶边横线, 见顶边长直道即L72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 5) /* 方案 5: 赛道B · 九宫格349 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型阶梯虚线抄近道与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,  -45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,  -45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_ARC_LEFT(    22.00f, 105, 55.0f),                        /*  2: chamf_top -> step_L_top (L90圆弧) */
    ROUTE_HEXAGON_R(    7.50f,  65, 60.0f,   90.0f, 0.0f, 11.5f),  /*  3: step_L_top -> step_L_mid (局部INS R90圆弧 R=11.5 切入中间密集虚线抄近道) */
    ROUTE_ARC_RIGHT(   44.00f, 165, 60.0f),                        /*  4: step_L_mid -> step_R_mid (60cm密集虚线抄近道, T口R90圆弧) */
    ROUTE_HEXAGON_R(    8.50f,  65, 60.0f,  -90.0f, 0.0f, 11.5f),  /*  5: step_R_mid -> step_R_top (局部INS L90圆弧 R=11.5 汇入下侧直道) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f,  120.0f, false,  8.0f), /*  6: step_R_top -> R (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f,  120.0f, false,  8.0f), /*  7: R -> Apex (R120枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 165, 60.0f,  120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, R120枢轴) */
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
    ROUTE_ARC_LEFT(    24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (L90) */
    ROUTE_ARC_RIGHT(   48.00f, 205, 65.0f),                        /* 28: jog_L_top -> jog_L_bot (R90) */
    ROUTE_ARC_RIGHT(   82.00f, 235, 65.0f),                        /* 29: jog_L_bot -> v140_bot (R90) */
    ROUTE_ARC_LEFT(   145.00f, 240, 65.0f),                        /* 30: v140_bot -> v140_top (L90) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f, -150.0f, false, 10.0f), /* 31: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f,  120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,   -6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN_R(50.00f, 145, 80.0f, -72.0f, true,   0.0f, 14.0f), /* 34: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, R=14.0滚动圆弧过-72°尖角) */
    ROUTE_CUSTOM_TURN( 48.00f, 130, 75.0f,  -72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字顶边横线, 见顶边长直道即L72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};

#elif (ROUTE_SCHEME_SELECT == 6) /* 方案 6: 赛道B · 九宫格248 (上下对称) */
const RouteStep route[] = {
    /* === 起点段、U型阶梯虚线抄近道与60°等边三角形 (全镜像 L<->R) === */
    ROUTE_CUSTOM_TURN( 45.00f, 160, 50.0f,  -45.0f, false,  4.0f), /*  0: start_mid -> chamf_bot (-45°枢轴) */
    ROUTE_CUSTOM_TURN( 20.00f, 100, 50.0f,  -45.0f, false,  3.0f), /*  1: chamf_bot -> chamf_top (-45°枢轴) */
    ROUTE_ARC_LEFT(    22.00f, 105, 55.0f),                        /*  2: chamf_top -> step_L_top (L90圆弧) */
    ROUTE_HEXAGON_R(    7.50f,  65, 60.0f,   90.0f, 0.0f, 11.5f),  /*  3: step_L_top -> step_L_mid (局部INS R90圆弧 R=11.5 切入中间密集虚线抄近道) */
    ROUTE_ARC_RIGHT(   44.00f, 165, 60.0f),                        /*  4: step_L_mid -> step_R_mid (60cm密集虚线抄近道, T口R90圆弧) */
    ROUTE_HEXAGON_R(    8.50f,  65, 60.0f,  -90.0f, 0.0f, 11.5f),  /*  5: step_R_mid -> step_R_top (局部INS L90圆弧 R=11.5 汇入下侧直道) */
    ROUTE_CUSTOM_TURN(128.00f, 240, 60.0f,  120.0f, false,  8.0f), /*  6: step_R_top -> R (过60°交叉X, R120枢轴) */
    ROUTE_CUSTOM_TURN( 32.00f, 130, 60.0f,  120.0f, false,  8.0f), /*  7: R -> Apex (R120枢轴) */
    ROUTE_CUSTOM_TURN( 66.00f, 165, 60.0f,  120.0f, false,  8.0f), /*  8: Apex -> B (过60°交叉X, R120枢轴) */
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
    ROUTE_ARC_LEFT(    24.00f,  70, 55.0f),                        /* 27: D_R -> jog_L_top (L90) */
    ROUTE_ARC_RIGHT(   48.00f, 205, 65.0f),                        /* 28: jog_L_top -> jog_L_bot (R90) */
    ROUTE_ARC_RIGHT(   82.00f, 235, 65.0f),                        /* 29: jog_L_bot -> v140_bot (R90) */
    ROUTE_ARC_LEFT(   145.00f, 240, 65.0f),                        /* 30: v140_bot -> v140_top (L90) */
    ROUTE_CUSTOM_TURN( 81.00f, 195, 65.0f, -150.0f, false, 10.0f), /* 31: v140_top -> U0 (L150紧凑枢轴入下环左侧U0->U1) */
    ROUTE_HEXAGON_R(    1.00f, 115,  95.0f,  120.0f, 0.0f, 28.5f), /* 32: U0->U1->U2->U3 局部INS圆弧高速绕下环 (R=28.5, R120直达U2->U3) */
    ROUTE_CUSTOM_TURN( 24.00f, 120,  85.0f,   -6.0f, false,  5.0f), /* 33: U2->U3 八字中心 (门禁1cm防漏U3, 见斜交叉锁航向ap=5微调-6°对齐U3->L5) */
    ROUTE_CUSTOM_TURN_R(50.00f, 145, 80.0f, -72.0f, true,   0.0f, 14.0f), /* 34: U3->L5 环岛右上折角 (门禁27cm/脱线33cm, R=14.0滚动圆弧过-72°尖角) */
    ROUTE_CUSTOM_TURN( 48.00f, 130, 75.0f,  -72.0f, false, 24.0f), /* 35: L5->L4->ret_R (纯惯导直冲25cm跨过八字顶边横线, 见顶边长直道即L72上240巡线) */
    ROUTE_STOP(       700.00f, 240, 50.0f),                        /* 36: ret_R -> ret_L (720.29cm直道终点T杠停车) */
};
#else
#error "Unsupported ROUTE_SCHEME_SELECT value"
#endif

const size_t route_count = sizeof(route) / sizeof(route[0]);
