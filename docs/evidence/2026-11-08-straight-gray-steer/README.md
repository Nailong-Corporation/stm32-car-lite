# 2026-11-08 直行不纠偏：灰度 PID 被位姿航向顶替（现场修复）

## 用户报告

“读取 CMSIS-DAP，现在的问题是直行时线偏离了也不纠偏，前面设置过利用陀螺仪保持行驶方向
只是用于防止抖动，不代表不再用灰度 PID，要修复。”

## 现场（CMSIS-DAP 只读，未复位/未烧录/未操作电机）

- 探针与目标：CMSIS-DAPv2 `CH570RF0002`（0x0d28:0x0204），SWD 1 MHz，Cortex-M3 r1p1。
- 固件一致性：板上 flash 前 51332 B 与读取时刻本地 `firmware.bin` 逐字节相同
  （sha256 `de3b90b2…`，详见 `flash-fingerprint.txt`），因此用本地 ELF 读 RAM 可信。
- `g_diagnostics`（读取时 277336 ms）：
  `state=LINE_STOPPED`、`stop_reason=LINE_STOP_LOST`、`start_result=ACCEPTED`、
  `route_state=ROUTE_FOLLOW`、`route_index=0`、`heading=-0.0964 rad`、`distance=162.88 cm`。
- `follow`（控制对象）：`route.pose_mode=1`、`pose_cross_valid=1`、
  **`pose_cross_cm=-16.52`**、`pose_cross_bar_cm=-32.79`、`pose_gap_bar_cm=60.14`。
- `stop_snapshot`（停车前锁存）：`sample_ms=8091`、`state_before_stop=LINE_GAP_HOLD`、
  `route_state=ROUTE_FOLLOW`、`route_index=0`、`junctions_seen=2`、
  `observation=GRAY_VALID mask=0x04 position=-3`、`reliable_age_ms=2000`、
  `base=10`、`left_target=20 / right_target=0`、`left_speed=19.34 / right≈0`、
  `turn_rad=-0.2556`、`braking_accel=-5.77`、`heading_source=HEADING_IMU`。
- `navigation_trace`（128×5 ms = 停车前 640 ms，已归档）：
  全程 `raw_mask=line_mask=0x04`、`observation=GRAY_VALID`、`route_index=0`、
  左轮 ≈21 cm/s / 右轮 ≈0、距离 156.7 → 162.85 cm、航向在 -0.745…-0.749 rad 间抖动。

## 根因（代码可复现）

位姿导航的直行分支（`src/line_follow.c` `ROUTE_FOLLOW && pose_mode`）把“位姿线段”当作
控制对象：

- `cross = 0.75*pose_cross + 0.25*(-position*0.55)`
- `desired = pose_seg_heading + atan2(-cross, 30 cm)`
- `corrtion = HEADING_KP(12) * (desired - heading)`

于是 position=3（≈2.2 cm 偏线）只产生 0.0137 rad 的期望航向偏差 ⇒ **±0.16 cm/s 轮速半差**
（相对 160 cm/s 巡航 ≈0.1%），等于不纠偏；转向实际上完全由 IMU 航向决定。
同时 `gray_plausible()` 用位姿横偏去否决灰度：当 `pose_cross=-16.5 cm` 时，
期望 position 约 +30 权重，任何真实读数都会超差被判“不可信”，车便按航向直行直到丢线。

现场状态正是这个组合：丢线后进入 `GAP_HOLD`，此时灰度的 `mask=0x04`（真实线）已不参与
转向，只剩位姿横偏项 `-JUNCTION_CROSS_KP*pose_cross`，饱和成 `left=20 / right=0`
原地打转，2000 ms 有界丢线窗口到期停车。

## 修复

1. `src/line_follow.c` 位姿直行分支拆成两条：
   - 灰度可见（单条窄线、`gray_plausible` 通过）→ **普通位置 PID**
     （`pid_update(position, dt, 0.5*next_outer)`）产生差速，与“仅巡线”分支同一套
     `POSITION_KP/KI/KD`；位姿不再生成转向指令。
   - 灰度不可用（丢线、宽线/多区域、印刷图形）→ 保留原位姿线段保持 + 横偏回线。
   - 两条分支都只把实测横摆角速度当阻尼：滚动转弯出弯/离口用 `CORNER_ARC_EXIT_DAMPING`，
     其它直行用新增 `STRAIGHT_YAW_DAMPING=1.2 (cm/s)/(rad/s)`，即“陀螺仪只防抖”。
   - 从异常恢复时复位位置 PID 与速度控制器（与“仅巡线”分支一致），避免旧积分/D 项残留。
2. `gray_plausible()` 收紧位姿否决权（第一次改成“窄线一律可信”后被仿真证伪，见下）：
   非窄线 → 不可信；居中窄线 → 可信；`|pose_cross_cm| > ROUTE_WAYPOINT_GATE_CM`（12 cm）→ 可信
   （现场故障正是位姿漂到 -16.5 cm 还在否决真实线）；只有“位姿仍在线段上、窄线与位姿对不上”时
   不可信，交回位姿保持。
3. `include/motion_config.h`：新增 `STRAIGHT_YAW_DAMPING`；`POSE_GRAY_TRIM`、
   `JUNCTION_POSE_GRAY_SPREAD` 标注为遗留常量（不再参与转向）。

## 回归

新增 `test/test_straight_gray_steer.c` + `test/run_straight_gray_steer_tests.sh`
（已接入 `test/run_host_tests.sh`，43 项断言，ASan/UBSan，生产 `POSE_NAV_ENABLED=1`、
`MPU6050_ENABLED=1`）：

1. 直行段 position=±3 → 轮速半差 |left-right| ≥ 3 cm/s 且符号随 position（旧实现 0.33 cm/s）；
   回到居中后差速收敛（≤2 cm/s，不留陈旧值）。
2. 位姿横偏累积到 >12 cm 后，可见 `mask=0x20` 的窄线仍进入 `LINE_TRACKING` 并按灰度纠偏
   （旧实现在此进入 `GAP_HOLD`，按位姿反向打舵）。
3. 完全丢线才回到位姿/航向保持。

- 旧实现（`git show HEAD:src/line_follow.c`）跑该测试：**第 1 组断言即失败**（diff=0.33 < 3）。
- 新实现：PASS（43 checks）。
- 主机套件：`sh test/run_host_tests.sh` 跑到既有红测 `test_motor_hal`
  （AGENTS 已记录：`MOTOR_LEFT_IN1` 夹具未随 2026-11-09 极性反转更新）为止，本次新增套件
  在日志第 2 行 PASS；其余 line_follow/route/pose 相关用例全 PASS。
- `pio run`：SUCCESS，Flash 51080 B / RAM 10888 B。

## 边界

- **未烧录、未操作电机**（用户本次只要求读取）。上板后若直行仍偏，先读
  `follow.state`（应为 `LINE_TRACKING` 而不是 `GAP_HOLD`）、`follow.observation.position`、
  `follow.left/right_target_cm_s` 的差值：position=±3 时差值应在 8–12 cm/s 量级。
- 位姿不再否决窄线：若某个印刷元件恰好只遮出一条 1–3 路窄笔画，PID 可能短暂跟笔画走。
  既有 `component_cross_latched` 窗口与窄线判据仍在；若实车出现“过图形被带偏”，
  优先给元件窗口加“窄线笔画”而不要再让位姿否决灰度。
- `STRAIGHT_YAW_DAMPING=1.2` 为未实车标定初值；抖动未消再试 1.5–2.5（上限勿超
  `JUNCTION_YAW_DAMPING=2.5`），若出现低频摆振则降到 0.8。
## 仿真器验证（`/Users/zhendong/Documents/stm32car_simulator`，sim-parity 执行）

- `src/sim/line_follow.ts` 1:1 镜像直行分支 + 新增 `STRAIGHT_YAW_DAMPING=1.2`；`grayPlausible()` 同规则。
  `npx tsc --noEmit` 通过；`node tests/run.mjs` **52 PASS 全绿**（`full_lap`：方案 1 在 P(-2.4,136.3)
  完赛 76.7 s、27/27 元件；`hexagon_entry` PASS）。
- 中间教训：把“位姿一律不得否决窄线”直接放开时，x=345 南下的 24 cm 前视探头会先压到环岛斜边，
  仿真方案 1/5 在环岛入口被带偏 4 cm，方案 6 在 idx 21 丢线。恢复“位姿仍在线段上可否决”的闸门后，
  环岛恢复，方案 1 完赛。
- `node tests/firmware_parity.mjs` 的 C/TS 锁步数值完全一致（FSM 事件序列相同、每帧 |Δ目标| 均值
  ≤1.6e-3 cm/s、无 ≥6 cm/s 帧），但“七组都要跑完”的合同对**快速版 5/6 失败**：5 在 Q13 出弯
  `ROUTE_FAILED/11`（220 cm/s，40.6 s），6 在 idx 21/27 `LINE_STOP_LOST`（54.8 s）。方案 1–4、7 完赛。
  原因：5/6 的 220 cm/s 巡航原本依赖位姿追线，`POSITION_KP=1.8` 的灰度控向权限在 160 cm/s 以内够用；
  恢复灰度控向后方案 1 由 66.4 s 变 76.7 s。**未调参**——救快速组应做“灰度增益随速度缩放”或重标 5/6
  速度，不要退回位姿控向。**用户决定先保留现状**：5/6 暂不修，等实车把 1–4 跑通再处理；
  `dist/` 已随 `npm run build` 重建。
- 另一副作用：直行居中变好后，方案 1 的印刷 R3 笔画被判成节点（(55.6,37.3) CANDIDATE → 计数 1→2），
  每圈多一次计数与 ~2.5 s；待给元件窗口加“窄笔画”判据。
