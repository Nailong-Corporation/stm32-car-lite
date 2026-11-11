# 2026-11-11 方案 8（环岛单独测试）不进入环岛：起跑位姿锚点错误

## 现场与只读诊断

- 用户行：`{ 1, 28.0f, HEXAGON, 80, 360.0f,false, 20.0f, 0.0f, 0.0f }`（`ROUTE_SCHEME_SELECT == 8`）。
- 只读 DAP：`tools/read_route_state.sh` → `route-state.txt`；`tools/read_hexagon_state.sh` → `hexagon-state.txt`。
  受管 OpenOCD（CMSIS-DAP，1 MHz）→ gdb halt → 读 RAM → resume → detach → 关闭，**未复位、未烧录、未写内存、未请求 START、未操作电机**。
- 读取时本地 `firmware.bin` 与片上 Flash 的 sha256 不一致（本轮工作树有未提交改动），因此不以“同一构建”为前提解释；
  但片上 `steps[0..1]` 解码结果与方案 8 表逐字段一致（HEXAGON/360°/20 cm 与 STOP/50 cm），
  `stop_snapshot`、`navigation_trace` 自洽，下面的现场结论按读取时布局可用处理。

现场关键值：

| 项 | 值 |
|---|---|
| `state` / `stop_reason` | `LINE_STOPPED` / `LINE_STOP_ROUTE` |
| `route_state` / `failure` | `ROUTE_FAILED` / `ROUTE_FAILURE_EXIT_LOST`（11） |
| `navigation_warning` | `ROUTE_FAILURE_ENTRY_SPEED`（10） |
| `navigation_recoveries` | 2 |
| `route_index` / `count` / `junctions_seen` | 0 / 2 / 2 |
| `hexagon.state` | `HEXAGON_OFF`（恢复阶段 `reset_evidence()` 清零） |
| `entry_cm` / `entry_heading` | 84.695 cm / 0.660 rad |
| `distance_cm` | 132.39 cm |
| `stop_snapshot.route_state_before_update` | `ROUTE_RECOVERING` |
| `stop_snapshot.clear_progress_cm` | 12.01 cm（正好耗尽恢复 12 cm） |
| `pose_axle` | (11.44, -15.96)（按 P(0,110) 朝北锚点算；不是物理位置） |
| `start_x/y/heading` | 0 / 110 / -π/2 |

`navigation_trace` 只有停车前 640 ms：全程 `route_before=route_after=RECOVERING`、`line_mask=0`、`raw_mask=0xFF`，
最后一帧才转 `FAILED/EXIT_LOST`，说明停车是恢复阶段持续无线到 12 cm，不是环岛动作本身。

## 根因

1. `HEXAGON` 的环岛几何在 `src/route.c` 里是**绝对坐标**：中心 `(310,165)`、右顶点 V0 `(345,165)`，
   入环段用“位姿车轴到 V0 的距离”判断何时开始 30° 枢轴。
2. 方案 8 的路线表却沿用生产起点 `P(0,110)` 朝北。车即使物理上放在环岛北侧 x=345 的主线上，
   位姿也认为自己在 P 附近：与 V0 相距约 380 cm。
3. 结果：环岛入口节点确实在 `d≈24 cm` 被确认。由现场可直接反推物理起点：第 2 次动作在
   `d=84.695` 是底部 T 口（探头在车轴前 24 cm，T 横线 y=220 → 车轴 y=196），
   所以起点物理 y≈196−84.695≈**111.3**，即 (345, ~111)；从 y=110 出发时环岛右顶点斜边
   在 d≈24 进入杆最外通道，与第一次动作吻合（1 cm 级误差）。但 `HEXAGON_ENTERING`
   只允许继续直行 `HEXAGON_ENTRY_APPROACH_MAX_CM=35 cm`，随后必然
   `ROUTE_FAILURE_ENTRY_SPEED`；恢复 12 cm 无线后 `EXIT_LOST` 停车。
   `hexagon.state` 从未到 `FOLLOWING` —— 即用户看到的“不进入环岛”。

同一现场还暴露出位姿航向换算写死北向起点的问题：`route_update_pose()` 用 `wh=h-π/2` 算探头位置、
用 `atan2+π/2` 算线段期望航向。对 P 点朝北的起点这与 `start_heading_rad=-π/2` 等价，但对方案 8 的朝南起点
会把 24 cm 前伸杆算到车后、把期望航向算反 180°。本轮一并改为按 `start_heading_rad` 换算（生产方案数值不变）。

## 修复

- `include/route.h`：新增 `RouteStartPose` 与 `route_scenario_start_pose()`。
- `src/route.c`：弱定义 `route_scenario_start_pose()` 返回 `ROUTE_START_*`（P 朝北，供只链接 route.c 的主机夹具）；
  `route_init()` 用它的返回值初始化 `start_x_cm/start_y_cm/start_heading_rad`。
  `route_update_pose()` 的探头位置/线段期望航向改为按 `start_heading_rad` 换算（P 点朝北时与原值逐位等价）。
- `src/route_table.c`：强定义覆盖。仅 `ROUTE_SCHEME_SELECT == 8` 时锚点改为
  **`(345,110)`，航向 `+π/2`（朝南）**；其它方案仍为 `ROUTE_START_*`。
- `test/sync_new_track_routes.py`：生成器头模板同步输出 `route_scenario_start_pose()`，避免重跑生成器时丢失该机制。
- 未改环岛几何、速度、门限、路径表数值与控制律。

## 复现与验证

- 新增 `test/test_ring_test_start_pose.c` + `test/run_ring_test_start_pose_tests.sh`（已接入 `run_host_tests.sh`，
  放在既有红测 `test_hexagon.c` 之前）。用**真实方案 8 表**驱动 `route.c`：
  - 锚点为 `(345,110)` 朝南；d≈24 给环岛入口节点后 `HEXAGON` 进入 `EXECUTING/ENTERING`，
    走到 V0 前一个枢轴提前量时进入 `FOLLOWING/turning`、`turn_index=0`、目标 V1=(327.5,195.3)。
  - 旧锚点（P 朝北，同一组灰度输入）必然 `ENTRY_SPEED`，`hexagon.state` 停在 `ENTERING`。
  - 方案 1 二进制验证其它方案仍锚在 P。
- `regression-after.log`：scheme 8/1 × 灰度极性 × IMU 开关 8 组全 PASS。
- `regression-before.log`：去掉方案 8 强覆盖（只留弱默认 P）后，新回归在 `pose->x_cm==345` 断言失败退出 134。
- 定向回归：`run_pose_turn_distance` 4×3794、`run_pose_node_authorization` 4×24302、`run_pose_exit_search` 16、
  `run_short_link_exit_capture` 12、`run_pose_clear_anchor`、`run_bottom_right_turn` 2×2826、
  `run_route_capacity` 8、`run_straight_gray_steer` 11486 全 PASS。
- `pio run` SUCCESS（默认方案 4：Flash 54100 B / RAM 11180 B；`-DROUTE_SCHEME_SELECT=8` 也单独编译通过：
  Flash 53128 B / RAM 11180 B，RAM 不变）。`git diff --check` 通过。
- 完整 `run_host_tests.sh` 仍会停既有红测 `test_hexagon.c:63`（本轮未改该夹具）；`run_hexagon_entry_tests.sh`
  在本轮工作树上同样是既有红测（用改前 route.c 复跑 line 49 仍失败），不能宣称完整主机套件全绿。

## 边界

- **未烧录、未实车复测。** 烧录方案 8 后必须把车放在环岛北侧 x=345 主线上、y≈110（环岛右顶点前约 55 cm）
  并朝南，再按 START；这是新锚点对应的物理位置。放在别处仍会因锚点与物理位置不一致而失败 —— 这不是本轮可以
  自动推断的量。
- 环岛一进入后仍是六边形固定几何（边长 35 cm、右顶点进/出），实际赛道接线、打滑、IMU 漂移未验证。
- 方案 8 第 1 行 STOP 依赖底部 T 口（(345,220)）确认；若实车 STOP 距环岛出口不足/灯下节点判断不同，
  需单独标定该行，不要改环岛锚点。
- 外部仿真器 `stm32car_simulator` 的 `route.ts`/`config.ts` 仍是固定 P 起点与 `h-π/2` 位姿换算，本轮未同步；
  方案 8 的起跑锚点与新的 `start_heading` 换算是 C 侧修复。
