# 2026-11-10 方案 1 第 2 行（135 cm、-90°）不转弯：角点节点被判“通过型”丢弃

用户行：`{ 2, 28.0f, CUSTOM_TURN, 80, -90.0f, false, 135.0f, 0.0f, TURN_RIGHT_ANGLE_STRAIGHT_CM }`，
反馈“转弯失败”。按用户要求**只读 DAP、不比较 Flash**。

## 只读现场（最近一次运行停稳后）

- `sh /tmp/read_diag.sh`（脚本已归档为 `read-diag.gdb` + 下方命令）：openocd（CMSIS-DAPv2
  `CH570RF0002`，1 MHz SWD）→ gdb `halt` → 读 `g_diagnostics`/`follow.route`/`follow.odometry`/
  `turn_exit`/`turn_trace`/`navigation_trace` → `resume` → `detach` → 关闭 openocd。
  **未复位、未烧录、未写内存、未请求 START、未操作电机、未读 Flash**。原始输出 `turn-state.txt`。
- `read-time.elf` 是读取时本地 ELF；本次改动只改 `motion_config.h` 的常量，没有改结构体或字段，
  RAM 布局与读取时刻逐字段一致。仍不证明板上二进制与本地源码一致（本轮按要求未比对 Flash）。

## 现场数据（关键字段）

| 字段 | 值 |
| --- | --- |
| `state` / `stop_reason` | `LINE_STOPPED` / `LINE_STOP_LOST` |
| `stop_snapshot.state_before_stop` | `LINE_GAP_HOLD`（有界丢线窗口） |
| `route_state` / `failure` | `ROUTE_FOLLOW` / `ROUTE_FAILURE_NONE` |
| `route_index` / `junctions_seen` | **2** / **3** |
| `route.origin_cm` | 510.646423（第 1 行离口确认点） |
| `route.final_segment_progress_cm` | **141.745**（表内 135 已过 6.7 cm） |
| `distance_cm`（停车） | 652.392 |
| `heading_source` | `HEADING_IMU` |
| `pose_axle_x / y` | 45.31 / 128.57 |
| `pose_cross_cm` | −10.31（相对表内线段 x=35，向东 10 cm） |
| `route.search_pending` | true |
| `route.candidate_*` | `candidate_count=0`、`evidence=NONE`、`reject=JUNCTION_REJECT_HISTORY` |
| `turn_exit[2]` | 未写入（仍是未初始化垃圾值）→ 索引 2 **从未进入 EXECUTING** |
| `turn_exit[1]` | `handoff_turn_rad=1.5952`、`handoff_mask=0x38`（第 1 行枢轴正常完成 91.4°） |

片上 `steps[0..5]` 与当前方案 1 表逐字段一致（第 2 行 `-90`、135、`turn_approach_cm=9`），
所以不是旧构建/表不符。`START` 已接受（`start_request_count=2`）。

### 最后 640 ms（`navigation_trace`，128 帧全覆盖）

`raw_mask=0xFF`、`line_mask=0x00`、`prefilter=0`、`route_before=route_after=FOLLOW`、
`index=2`、`junctions_seen=3`、`stop_reason=0` 到最后一帧；heading 只有 3.600→3.547 的缓慢变化，
即**车轴以约 18–20 cm/s 保持航向盲行**，不是打转。停车快照 `reliable_age_ms=1785`、
`route_phase_age_ms=1765`，命中丢线窗口（2000 ms / 30 cm 先到者）。

### 最后确认的节点（`turn_trace`，`route_state=CLEARING`）

```
ms=25431 distance_cm=620.279 mask=0x1f position=-3
left/right_target=28/28   left/right_speed=27.58/27.11  route_state=CLEARING
```
`mask=0x1f`（S0–S4 连续 5 路）是“轮轴在南下、角点处 y=140 横线向东延伸”的形状；
此帧之后 20 ms 起再无任何线，一直到 30 cm 丢线停车。

## 根因（源码 + 现场数字一致）

1. 段距门禁 `route_target_ready()`（`src/route.c:726`）：
   `d + ROUTE_GATE_LOOKAHEAD_CM - origin_cm >= segment_length_cm`，
   旧值 `ROUTE_GATE_LOOKAHEAD_CM = GRAY_FORWARD_OFFSET_CM = 24`。
   本例：`510.646 + 135 − 24 = 621.65`，即车轴到 **621.65** 才“距离达标”。
2. 角点节点实际在 **d = 620.28** 确认（时间 25431，`turn_trace` 最后一帧），
   比门禁早 **1.37 cm**。
3. 因 `route_target_ready()` 当时为 false，该节点按 `passing_junction` 计数
   （`junctions_seen` 2→3）并进入 2 cm 去重的 CLEARING；1.37 cm 后门禁才打开，
   但角点横线已经在杆后，**再没有任何节点**，索引停在 2，`-90°` 动作从未授权。
4. 车继续南下越过角点进入 `v_55_dashed`（5 cm 画/5 cm 空）区域，因为已与线错开，
   30 cm 全黑 → `LINE_STOP_LOST`。停车时 `ROUTE_FOLLOW`/`FAILURE_NONE`、
   `search_pending=true`，与“距离已到、但没有确认节点”的选择一致。

设计余量本来只有约 1 cm：表长 = 几何 − 5，门禁 = 表长 − 24，
角点最早可由杆的**最外通道**看到（半跨 3.85 cm），加上枢轴蠕行（每 90° 约 10.5 cm，
`turn_trace` 实测 d 从 502.07 走到 512.62）对 `origin_cm` 的偏移，
1.37 cm 的缺口已经在误差量级内。**不能再把“距离先达标”当成“必须精确到 cm”**：
门禁本身允许 5 cm 表长余量，却没有覆盖杆宽。

## 修复

`include/motion_config.h`：

```c
#define GRAY_SENSOR_PITCH_CM         1.1f
#define GRAY_SENSOR_HALF_SPAN_CM     (3.5f * GRAY_SENSOR_PITCH_CM)   /* 3.85 cm */
#define ROUTE_GATE_LOOKAHEAD_CM      (GRAY_FORWARD_OFFSET_CM + GRAY_SENSOR_HALF_SPAN_CM) /* 27.85 cm */
```

- 语义不变：仍是“**距离先达标 + 之后确认的灰度节点才授权**”，计数不提前放行；
  改变的只是“距离”的基准：从“杆中心到角点”改为“杆的最外通道到角点”。
- 本例复算：`510.646 + 135 − 27.85 = 617.80` → 节点 620.28 授权，余量 2.48 cm。
- 枢轴位置不变：`turn_approach_cm` 从**节点确认**起算，与门禁早晚无关
  （第 2 行 9 cm + 枢轴蠕行约 14.6 cm ≈ 24 cm 的探头前置量，正好落在角点）。
- 不动的：任何表值、`turn_approach_cm` 宏、控制律、阈值、速度、`origin_cm` 语义、
  通过型节点计数与 2 cm 去重、`search_pending`/制动包络。

## 验证

- 新增回归（`test/test_pose_turn_distance.c` `test_corner_node_authorizes_before_probe_gate`）：
  用本现场数字（135 cm 行、节点在 109.2 cm 处出现 → 确认 ~109.6 cm）。
  旧常量（`-DROUTE_GATE_LOOKAHEAD_CM=24.0f`）失败：
  `Assertion failed: corner_node_authorizes_at(109.2f,135.0f)`，退出 134
  （`regression-before-lookahead24.log`）；新常量 PASS 3794 项
  （`regression-after.log`，4 配置 × ASan/UBSan）。
  同时保留：节点落在门禁后 1 cm 必须授权；比门禁再早 20 cm、以及段前 40 cm 的节点仍只能计数。
- `sh test/run_pose_turn_distance_tests.sh` 4 配置 3794 PASS；
  `sh test/run_pose_node_authorization_tests.sh` 4×24302 PASS；
  `sh test/run_pose_exit_search_tests.sh` 16/16 PASS；
  `sh test/run_straight_gray_steer_tests.sh` 11486 PASS；
  `sh test/run_route_capacity_tests.sh` 8 PASS；`sh test/run_transverse_bar_hold_tests.sh` 34 PASS。
- `sh test/run_host_tests.sh` 仍停在**既有**红测 `test_hexagon.c:63`（`enter_ring` 旧夹具，
  与本轮无关），不能宣称完整主机套件通过。
- `pio run` SUCCESS：Flash 53552 B / RAM 11180 B（常量改动不增 RAM）。

## 边界

- **未烧录、未实车复测。** 本修复只保证“角点节点不再被门禁判成通过型”，
  不保证整圈成功：出口残余偏差、枢轴蠕行量、`v_55_dashed` 段、以及
  `turn_approach_cm`（普通 9 / 三极管 14/19）与逐行表长仍需实车复核。
- 若烧录后“开始转弯但出弯与线平行偏移”，那是另一个问题（枢轴起点/蠕行），
  不要再把门禁调回 24 cm 以内，也不要改成计数优先。
- 仿真器 `src/sim/config.ts` 的 `ROUTE_GATE_LOOKAHEAD_CM` 仍是 24，
  需要单独同步为 `GRAY_FORWARD_OFFSET_CM + 半跨` 并重建 `dist/`（本轮未改外部工程）。
