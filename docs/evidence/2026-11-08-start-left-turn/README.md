# 2026-11-08 在线上启动就左转（而不是先直行）：根因与修复

## 现象

用户：车摆在线上按 START 后立刻左转，不先直行。第 0 行动作是 `CUSTOM_TURN -90°`
（表内段长 100 cm，计数 1）。

## 根因（两个独立条件，都会让位姿在里程 d≈0 就把动作交出去）

1. **表内段长被改成 0**：`src/route_table.c` 第 0 行 `segment_length_cm` 在 11:35 被手工改为
   `0.0f`。`route_start` 计算 waypoint 时只加 `ROUTE_WAYPOINT_MARGIN_CM`，于是
   `waypoint[0]` 落在起点前 5 cm；探头在车轴前 24 cm，`bar_proj ≈ -19 cm ≤ 2.5 cm`、
   横偏 0 `≤ 12 cm` → `passed=true` → `accept_target()` 立即执行第 0 行左转。
2. **START 时相对航向不为 0**：位姿换算写死 `world = h − π/2`，隐含“START 时航向为 0”。
   上电后再把车搬上赛道会转动车体；搬动前后车头差接近 180° 时，第一行 corner 被换算到车后，
   `lateral` 又小，同样在 d=0 判 `passed`。旧实现主机复现：START 后立刻
   `ROUTE_EXECUTING` / `LINE_JUNCTION`、里程 **0.00 cm**。

## 修复

- `include/line_follow.h` / `src/line_follow.c`
  - 新增 `imu_heading_offset_rad`。每次接受 START：把 IMU 相对航向对齐到 0、
    里程位姿 `heading/x/y/sensor_x/sensor_y` 清零，后续 IMU 航向统一减去该偏移。
    START 因此成为真正的位姿原点，上电后的搬动/旋转不再污染导航。
- `src/route.c`
  - 段长 `==0` 的行禁止位姿交棒，也不套用角点灰度闸门（退化为“只按灰度节点计数”，
    与“距离 0 忽略距离”的既有语义一致）。
  - “已过角点”新增 `ROUTE_WAYPOINT_MAX_PASSED_LAG_CM = 30 cm` 滞后上限：
    位姿错位/退化时不会把几十厘米以外的角点判成已过。
- `src/route_table.c`：第 0 行段长从误改的 `0.0f` 恢复为 `100.0f`（第 2 行保留用户的 70 cm）。
- `test/run_host_tests.sh`：接入新回归 `test_start_pose_realign`。

## 回归

- 新增 `test/test_start_pose_realign.c`：4 组上电航向（0 / 3.0 / π / −2.0 rad）+ 段长 0 行，共 5 组；
  断言 START 后 `heading≈0`、`x=y≈0`、`route.state==ROUTE_FOLLOW`，起步 5.4 cm 内不得进动作、
  `pose_gap_bar_cm` 仍 >20 cm、左右目标差 <5 cm/s。
- 旧实现（HEAD 的 `route.c`/`line_follow.c`）：航向组在 `heading<1e-3` 断言失败；段长 0 组在
  `state==LINE_TRACKING` 断言失败（实际已 `ROUTE_EXECUTING`、里程 0）。修复后 5 组全 PASS。
- `test/test_imu_heading.c`：基准航向由写死 4.0 rad 改为 START 后的 0-based 当前航向。
- `pio run` SUCCESS：Flash 51056 B / RAM 10888 B。
- 主机套件在既有红测处停止：`test_motor_hal`（电机极性 `MOTOR_LEFT_IN1` 夹具未随极性反转更新）、
  `test_floor_seam`（纯 gray_sensor 掩码夹具）、`test_route_schemes`（期望总长 480 cm 对应已提交表，
  与用户 WIP 表 100/220/70/220 不一致）——三项均与本次改动无关。

## 边界

- **未烧录、未上板验证**。烧录后若仍“启动即转”，先看 `route.state` 是否 START 后立刻
  `ROUTE_EXECUTING`，再看 `pose_gap_bar_cm`（应≈81 cm）与 `imu_heading_offset_rad`
  是否等于 START 时刻的相对航向。

## 追加：起转延迟 17 → 10 cm（2026-11-08 12:0x）

板上固件与本地 ELF 逐字节一致（含上面的 START 修复）。用 `follow.turn_trace`（20 ms/点，48 点）实测第 0 行左转：

| 事件 | 车轴里程 |
| --- | --- |
| 动作开始（灰度确认后进入接近段）`entry_cm` | 95.42 cm |
| 起转（轮目标 0/28 cm/s 枢轴） | ≈95.4 cm |
| 转过 90°（`turn_rad`→−1.51 rad） | 108.6 cm |
| 进入 CLEARING / `clear_cm` | 107.8 cm |
| 该次停车 | 157.6 cm（`LINE_STOP_LOST`，已推进到第 1 行） |

- 枢轴段 `mask=00` 全程，说明这一弯是纯位姿/航向完成，不依赖灰度出口。
- “灰度确认 → 起转”= `TURN_PIVOT_APPROACH_CM` = 17 cm，用户要求 10 cm → 改为 **10.0f**。
- `pio run` SUCCESS（Flash 51056 B / RAM 10888 B），未烧录；仿真器 `TURN_PIVOT_APPROACH_CM` 需同步改 10。
- 主机套件仍停在既有红测（`test_motor_hal`、`test_floor_seam`、`test_route_schemes`，
  `run_turn_angle_exit_tests`/`run_short_link_tests` 在 17 cm 时同样失败 → 与本次无关）。
