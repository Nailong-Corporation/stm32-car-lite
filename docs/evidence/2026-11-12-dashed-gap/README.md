# 2026-11-12 虚线行（x=55 5/5 cm 虚线）：空白不按丢线停车

## 现场（只读 DAP）

- `LINE_STOPPED / LINE_STOP_LOST`，`state_before_stop=LINE_GAP_HOLD`，`route_state=ROUTE_FOLLOW`，
  `route_index=14`（方案 9 的 `x55 虚线南下至 (55,220)` 行），`route_progress=30.02 cm`
  （正好是 2000 ms/30 cm 有界丢线），`distance=1300.10`、`origin=1268.16`、`entry=1255.68`。
- `pose_cross_cm=-4.99`（车轴离 x=55 线约 5 cm，偏东）、`reliable_age=1605 ms`、出口搜索未激活。
  即：转弯进入虚线后，24 cm 前伸杆正好落在两段短划之间，杆下无目标线；位姿直行窗口
  2000 ms/30 cm 用完 → 停车。用户照片（21:36 截图）确认该段是短划+空白，且有一段
  电阻横在虚线上。

## 改法（固件）

- `include/motion_config.h`：新增 `DASHED_HOLD_LOSS_MS=3200U`、`DASHED_HOLD_LOSS_CM=50.0f`。
- `src/route_table.c`：`route_scenario_dashed_row()` 按表内容识别虚线行（75 cm、+90°、
  前一行是 35 cm + 40 cm 短连接），不绑定索引；方案 1/4/5/8/9 生效。
- `src/route.c`：`route_dashed_hold()` = 当前行或下一行是虚线行（进入它的那一弯也放宽）。
- `src/line_follow.c`：`dashed_hold` 时 `lost_ms/lost_cm` 用 `DASHED_HOLD_LOSS_*`，
  并把“杆边短划”按可信窄线处理（`usable=(trusted||dashed_hold)&&narrow&&!branch`），
  这样位置 PID 不会被冻结、能沿虚线继续；**持续空白仍按放宽后的窗口停车**。

## 验证

- `pio run` SUCCESS（Flash 56424 B / RAM 11260 B）。
- 新增 `test/test_dashed_hold.c` + `test/run_dashed_hold_tests.sh`（已入 `run_host_tests.sh`）：
  真实表 + 真实巡线/位姿/丢线逻辑，5 cm 短划 / 5 cm 空白交替 50 cm 内不停车且出现
  TRACKING；随后持续空白仍 `LINE_STOPPED / LINE_STOP_LOST`。PASS（259 checks）。
- 回归 PASS：`run_straight_gray_steer_tests`(11486)、`run_transverse_bar_hold_tests`(44)、
  `run_q16_pivot_center_tests`(10)、`run_transistor_corner_origin_tests`(6)、
  `run_r17_turn_origin_tests`(6)、`run_close_resistor_corner_tests`(384)、
  `run_scheme9_start_tests`(20，含方案 9 的 Q4 行 `+5` 允许项)。
- 仍非全绿：`run_q22_turn_origin_tests` 4/6（合成出口通道按旧枢轴点标定的夹具问题）。

## 边界

未烧录、未实车复测。放宽只针对虚线行与其入口弯；其它行的 2000 ms/30 cm 不变。
虚线行按“杆边短划也采信”处理，若该段有同形装饰件可能被短暂跟随；现场若发现
被带偏，应改用“短划位置连续性”而不是恢复丢线停车。`pose_cross≈-5 cm` 属上一弯
的横向残差（与三极管枢轴/短连接标定同源），本改法只在空白处保持位姿直行，
不主动消除该横偏。

## 追加（同日，用户第二次实车）：虚线内保持位姿直行 + 只认整排实线路口

- 首次修复后仍停：只读 DAP `LINE_STOP_LOST`、`route_index=14`、`junctions_seen=2`、
  `pose_cross=-23.68 cm`、`pose_gap_bar=80 cm`（已越过本行末端约 56 cm）。
  即：短划被当成节点计数（2 次），且虚线行仍试图跟随短划边缘 → 车横向走偏 24 cm 后丢线。
- 用户要求：**在虚线内保持位姿直行**；该段的路口判据改为“一排光电管全检测到”，
  车身有夹角时漏检几路也要算。
- 固件调整：`motion_config.h` 新增 `DASHED_NODE_MIN_WHITE=6U`；`route.c` 在节点分类后
  对虚线行加门槛（`white_count<6` 一律不计数，短划 1~3 路不会被当路口）；
  `line_follow.c` 虚线行 `usable=false`（短划不再驱动位置 PID），改用既有的
  位姿航向保持分支，丢线窗口仍是 `DASHED_HOLD_LOSS_MS/CM`。
- 验证：`pio run` SUCCESS（Flash 56472 B / RAM 11260 B）；`run_dashed_hold_tests`
  扩到 269 checks（50 cm 短划/空白交替不停车且出现 `LINE_GAP_HOLD`；短划不计数、
  6 路横杠计数一次；持续空白仍 `LINE_STOP_LOST`）。回归 PASS（straight_gray_steer
  11486、transverse_bar_hold 44、scheme9_start 20、q16_pivot_center 10、
  close_resistor_corner 384）。
- 边界：未烧录、未实车复测。阈值 6/8 只用于虚线行；若末端实线因大夹角只覆盖 5 路
  仍会漏计，此时应加大 `-DDASHED_NODE_MIN_WHITE=5`，不要恢复“短划计数”。

## 追加 2（同日，用户第三次实车）：虚线内“整行”位姿直行，不因短划/空白切换计时

- 现象：这次碰到了短划，随后进入下一段空白立刻丢线。原因：虚线行 `usable=false`，
  短划帧不会刷新 `last_reliable_ms`，丢线计时从**第一段空白**一路累加，到 50 cm/3200 ms 就停。
- 用户要求：进入虚线后**无论有没有线都保持位姿直行**，直到末端整排实线（≥`DASHED_NODE_MIN_WHITE`
  路）确认路口再按表内距离转弯；中间那个电阻即使占满光电管也只是“通过”。
- 固件：`line_follow.c` 在 `dashed_hold` 时把距离上限抬到
  `本行 segment_length + ROUTE_WAYPOINT_MARGIN_CM + DASHED_HOLD_EXTRA_CM(15)`，
  即整行+余量内不因空白停车；`motion_config.h` 新增 `DASHED_HOLD_EXTRA_CM`。
  路口仍由 `route.c` 的虚线行门槛（`white_count>=6` + 原有段距门禁）判定，行中电阻
  因不满足段距门禁不会授权。
- 验证：`pio run` SUCCESS（Flash 56892 B / RAM 11260 B）；`run_dashed_hold_tests`
  扩到 419 checks（行内 30 cm 连续空白不停车、超过“整行+余量”才 `LINE_STOP_LOST`）。
  回归 PASS：`straight_gray_steer`(11486)、`q16_pivot_center`(10)、`r25_wide_exit`(9)、
  `short_link_edge`(14)、`scheme9_start`(20)。
- 边界：未烧录、未实车复测。虚线行是“已知结构盲行”，上限按本行长度计算；若该行表值
  改了要同步（宏可 `-D` 覆盖）。行中电阻若恰好落进末端 27.85 cm 门禁窗口，仍可能被
  当成路口——现场若出现，需把门禁再收紧而不是放宽。
