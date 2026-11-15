# HEXAGON 六边形环岛（INS 匀速圆弧方案）

> **本文件描述当前（2026-11-15，`feat/INS-hexagon`）已实现的惯导圆弧绕环方案，参数以源码为准。**
> 历史多边形折线/灰度沿环实现已归档至 [`CHANGELOG.md`](../CHANGELOG.md)；当前全工程生效规则见 [`AGENTS.md`](../AGENTS.md)。

---

## 1. 路径调用与路径表配置

`RouteStep` 为 9 列，仅在 `ENCODER_CONTROL_ENABLED=1` 与 `PRESET_ROUTE_ENABLED=1` 下执行：

```c
{junction_count, turn_speed, action, cruise_speed, angle_deg,
 corner_arc_enabled, segment_length_cm, short_link_cm, turn_approach_cm}
```

| 顺序 | RouteStep 字段 | 说明（INS 匀速圆弧模式） |
| --- | --- | --- |
| 1 | `junction_count` | `1`：上一段离口后在入环前确认的第一个目标节点（如方案 1/5/10 的 `V0(345,165)` 分岔口） |
| 2 | `turn_speed` | 圆弧期望轴速与入环上限（cm/s，直接受 `WHEEL_TARGET_MAX_CM_S` 保护，如方案 10 为 `28.0f`、方案 1 为 `50.0f`、方案 5 为 `64.0f`） |
| 3 | `action` | `HEXAGON` |
| 4 | `cruise_speed` | 入环直行接近段的巡航上限（cm/s，须 ≥ `turn_speed`） |
| 5 | `angle_deg` | 绕环净转角（度，右正左负，合法绝对值 `60~720`，不做取模；顺时针整圈为 `+360.0f`，逆时针为 `-360.0f`） |
| 6 | `corner_arc_enabled` | 必须为 `false`（HEXAGON 使用独立 INS 圆弧控制器，禁止复用 90° `corner_arc`） |
| 7 | `segment_length_cm` | 入环起点/上一角点到入环确认点的总段长 − 5 cm（如 `Q13(345,110) -> V0(345,165)` 几何 55 cm，表写 `50.0f`；`0.0f` 仅兼容旧位姿触发） |
| 8 | `short_link_cm` | `0.0f`（HEXAGON 不走 `short_link` 投影分支） |
| 9 | `turn_approach_cm` | 确认入环节点后直走到 `V0` 圆弧切点的轮轴推进距离（cm）；表内统一填 `HEXAGON_ARC_APPROACH_CM`（`30.0f` = 24 cm 探头前伸 + 约 6 cm 分岔前导） |

典型调用示例（方案 10 单独环岛测试，锚点 `(345,110)` 朝南）：

```c
#include "route.h"

const RouteStep example[] = {
    {1, 28.0f, HEXAGON, 160,  360.0f, false, 50.0f, 0.0f, HEXAGON_ARC_APPROACH_CM},
    {1, 28.0f, STOP,    160,    0.0f, false, 50.0f, 0.0f, 0.0f},
};
```

当前 [`src/route_table.c`](../src/route_table.c) 中的 `HEXAGON` 行：
- **顺时针（北→南经过 `V0(345,165)`）**：方案 1（`turn_speed = 50.0f`, `+360°`）、方案 5（`64.0f`, `+360°`）、方案 10（`28.0f`, `+360°`）。
- **逆时针（南→北经过 `V0(345,165)`）**：方案 2（`28.0f`, `-360°`）、方案 6（`28.0f`, `-360°`）。
- **相邻段交接**：前一行角点（方案 1/5 第 9 行、方案 2/6 第 17 行）在 `pose_mode` 下通过 `adjacent_close_or_hexagon()` 把下一段 `HEXAGON` 的原点回退到前一转弯的几何出口轴基准；`route_init()` 仍要求 `turn_speed <= cruise_speed`、`!corner_arc_enabled` 与末项 `STOP`。

---

## 2. 几何模型与动态圆心锚定

- 赛道六边形参考边长 `HEXAGON_SIDE_CM = 35.0f`，右顶点 `V0(345, 165)`，小车轮距 `WHEEL_TRACK_CM = 14.0f`，前探头前伸 `GRAY_FORWARD_OFFSET_CM = 24.0f`。
- 圆弧半径常量 `HEXAGON_ARC_RADIUS_CM = 32.5f`：
  - 从 `x = 345` 切线进入 `V0(345, 165)` 后向内法线偏移 `R = 32.5 cm`，名义圆心为 `(312.5, 165.0)`，最西端切到 `x = 280.0 cm`，顺时针/逆时针对称闭环回到 `x = 345` 出环切线。
- **动态锚定（吸收前置整圈累积误差）**：
  - 进入 `HEXAGON_FOLLOWING` 瞬间，基准切线航向 `hbase` 取相对 `entry_heading` 解缠绕后的本行计划航向 `pose_seg_heading_rad`（`!pose_cross_valid` 时回退到 `entry_heading`），避免上一段枢轴微偏角使整个圆歪斜。
  - 若 `pose_valid` 成立，以当前实测轮轴位置 `(axle_x, axle_y)` 和入环切线世界角 `wh0 = hbase + start_heading_rad` 的内法线方向 `nx = -dir * sin(wh0)`、`ny = dir * cos(wh0)` 直接锚定圆心 `(center_x_cm, center_y_cm) = (axle_x + R * nx, axle_y + R * ny)`，而非死等全局 `(345,165)` 绝对坐标。
  - 当旧表 `segment_length_cm <= 0 && turn_approach_cm <= 0 && pose_valid` 时，保留向 `(HEXAGON_CENTER_X_CM + HEXAGON_SIDE_CM, HEXAGON_CENTER_Y_CM)` 到点（`<= 1.0f cm`）的兼容路径。

---

## 3. 状态机与控制律

外层处于 `ROUTE_EXECUTING`，子状态由 [`hexagon_update()`](../src/route.c) 推进：

```mermaid
stateDiagram-v2
    [*] --> HEXAGON_ENTERING: 入口节点确认且实测轮速 <= turn_speed
    HEXAGON_ENTERING --> HEXAGON_FOLLOWING: 推进达到 turn_approach_cm (30 cm) 到达 V0 切点
    HEXAGON_FOLLOWING --> HEXAGON_DONE: pose_mode 下净转角/弧长/圆心角均达 target_rad (360°)
    HEXAGON_DONE --> ROUTE_CLEARING: 锁定 line_exit_heading_rad 与 arc_just_exited，按退出切线行驶 ROUTE_CLEAR_POSE_CM (2 cm)
    HEXAGON_FOLLOWING --> HEXAGON_EXITING: 仅 !pose_mode 旧夹具回退，转角达标后等待连续窄线退出
    HEXAGON_EXITING --> HEXAGON_DONE: 居中窄线 >= 3 帧且持续 100 ms / 0.5 cm
    HEXAGON_ENTERING --> ROUTE_FAILED: 接近超过 HEXAGON_ENTRY_APPROACH_MAX_CM (+5 cm) 或总时距超时
    HEXAGON_FOLLOWING --> ROUTE_FAILED: 总时距/错向/过转超限
```

控制器实现见 [`src/line_follow.c`](../src/line_follow.c)：

1. **匀速轴速**：`axle` 经 `next_base()` 跟踪 `min(WHEEL_TARGET_MAX_CM_S, step.turn_speed)`，左右对称分配为 `left = axle + diff`、`right = axle - diff`（非负且上限受 `WHEEL_TARGET_MAX_CM_S` 保护，`diff` 限幅在 `±0.9 * axle`）。
2. **航向 + 径向双环导引**：
   - 前馈角速度 `omega_ref = dir * (axle / R)`，对应轮速半差前馈 `ff = dir * axle * (WHEEL_TRACK_CM / (2 * R))`。
   - 外环径向修正：`radius_err_cm = r - R`，计算径向航向微调 `radial_trim = clamp(HEXAGON_ARC_RADIAL_KP * radius_err_cm, ±max_trim)`（末段 `target_rad - phi < 0.35 rad` 时上限收紧到 `0.10 rad`，`< 0.25 rad` 时线性衰减归零以平滑对齐出环切线），切线目标角 `target_heading = hbase + dir * (min(target_rad, phi) + radial_trim)`。
   - 差分混合：`diff = (ff + HEXAGON_ARC_HEADING_KP * err - HEXAGON_ARC_YAW_DAMPING * (turn_yaw_rate_rad_s - omega_ref)) / yaw_scale`，其中 `HEADING_IMU` 时 `yaw_scale = 1.0f`，降级/无 IMU 使用 `HEADING_ENCODER` 时 `yaw_scale = ODOMETRY_HEADING_SCALE`（与 [`odometry_update_with_heading()`](../src/odometry.c) 的编码器航向比例匹配，避免稳态外扩滞后）。
3. **完成与出环交接（`pose_mode`）**：
   - 同时满足三项条件：解缠绕航向净进度 `yaw_progress >= target_rad - HEXAGON_ARC_EXIT_TOL_RAD(0.05)`、弧长进度 `s_arc >= HEXAGON_ARC_MIN_PROGRESS_RATIO(0.75) * R * target_rad`、圆心角进度 `arc_progress_rad >= target_rad - 0.35f`。
   - 完成后立即置 `HEXAGON_DONE`，设 `line_exit_heading_rad = hbase + dir * target_rad`、`arc_just_exited = true` 并进入 `ROUTE_CLEARING`，行驶 `ROUTE_CLEAR_POSE_CM(2.0 cm)` 后按本行期望航向切回下一段 `ROUTE_FOLLOW`。

---

## 4. 灰度传感器策略（全程暂停 PID 且免疫丢线/歧义）

- **`HEXAGON` 期间暂停灰度 PID**：进入 `ROUTE_EXECUTING`（`step.action == HEXAGON` 且非通过型路口）以及 `pose_mode` 下的 `HEXAGON` `ROUTE_CLEARING` 阶段，[`src/line_follow.c`](../src/line_follow.c) 对接管阶段调用 `pid_reset(&f->pid)`，持续置 `have_reliable = true`、`abnormal = false` 并刷新 `last_reliable_ms`。
- **免疫全黑/无线/歧义/伪交叉**：[`route_owns_gray_loss()`](../src/route.c) 在 `HEXAGON` 执行期与 `pose_mode` `HEXAGON` 离口期返回 `true`，`0x00` 丢线、`0xFF`/`0x66`/`0x99` 多区歧义、`0x01`/`0x80` 边缘扫线、过 `R14` 印刷图形以及约 `287°` 处重新扫过 `x = 345` 主线的伪路口均不会触发 `LINE_STOP_LOST`、不会写入 `junctions_seen`、也不会提前退出圆弧。
- **出环后衔接保护**：
  - `HEXAGON` 后紧跟的直行段（如第 11 行到 `(345,220)` 或第 19 行到 `Q13`）启用 `after_hexagon` 有界失线窗口扩展（允许至少覆盖 `row_len + ROUTE_WAYPOINT_MARGIN_CM + 10.0f` cm 与对应时间），防止出环回到直线前在空白区触发普通 30 cm / 2000 ms 位姿失线停车。
  - 若出环略微偏离主线导致未在下一节点前重新累计 3 帧窄线中心记忆，[`src/route.c`](../src/route.c) 允许紧随 `HEXAGON` 的下一行在达到段距门禁后凭 `white_count >= 4` 的真实目标节点放行历史并清除横移锁存。

---

## 5. 有界保护

| 保护项 | 常量 / 条件 |
| --- | --- |
| 入环直线接近上限 | `fmaxf(HEXAGON_ENTRY_APPROACH_MAX_CM(35.0), approach_cm + 5.0)`（旧位姿仅 `35.0 cm`）→ `ROUTE_FAILURE_ENTRY_SPEED` |
| 环岛动作总上限 | `HEXAGON_ACTION_TIMEOUT_MS = 30000U` / `HEXAGON_ACTION_MAX_CM = 400.0f` → `ROUTE_FAILURE_ACTION_TIMEOUT` |
| 错向保护 | `(h - h0) * dir < -JUNCTION_WRONG_WAY_RAD` → `ROUTE_FAILURE_WRONG_WAY` |
| 过转保护 | `(h - h0) * dir > target_rad + HEXAGON_OVERANGLE_RAD(2.0943951 rad / 120°)` → `ROUTE_FAILURE_TURN_LIMIT` |
| IMU 故障粘性降级 | 连续 I²C 故障或非法数据时切至 `HEADING_ENCODER` 且运行期不自动跳回，圆弧差速按 `ODOMETRY_HEADING_SCALE` 自动匹配 |
| `!pose_mode` 旧出环超时 | `HEXAGON_EXIT_TIMEOUT_MS = 3000U` / `HEXAGON_EXIT_MAX_CM = 30.0f` → `ROUTE_FAILURE_EXIT_LOST` |

---

## 6. 主机与构建验证

- 新增回归脚本 [`test/run_ins_hexagon_tests.sh`](../test/run_ins_hexagon_tests.sh)（已接入 [`test/run_host_tests.sh`](../test/run_host_tests.sh)），在 ASan/UBSan + `-Werror` 下覆盖 `GRAY_INVERT_ENABLED ∈ {0,1} × MPU6050_ENABLED ∈ {0,1}`：
  - [`test/test_hexagon.c`](../test/test_hexagon.c)（`ODOMETRY_HEADING_SCALE = 0.748f` 与 `1.0f`）：规划器 CW/CCW 与平移/偏航残差入口、28/50/64 cm/s 全速度闭环圆弧、各类灰度异常与 38 cm 后段空白免疫、弧中 IMU 故障切编码器降级、前序转弯爬行锚定与 `!pose_mode` 兼容。
  - [`test/test_ins_hexagon_schemes.c`](../test/test_ins_hexagon_schemes.c)：直接编译验证 [`src/route_table.c`](../src/route_table.c) 方案 1/2/5/6/10 表不变量及闭环入环→绕环→出环下一段移交。
- 实车道路验证尚未执行，真车轮径/打滑/实际出环线对中仍须上场实测确认。
