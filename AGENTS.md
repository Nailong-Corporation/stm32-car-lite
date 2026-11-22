# 项目协作约定（当前有效规则）

> 本文件**只写现在生效的规则**：每轮任务开始时按实际情况覆盖相关条目，历史流水一律进
> [`CHANGELOG.md`](CHANGELOG.md)。证据目录只保留索引与校验和，见
> [`docs/evidence/README.md`](docs/evidence/README.md)。
>
> 描述代码行为时以**源码**为准；本文件与源码冲突，先改本文件并说明原因，不要把文件当规范去回改代码。

---

## 0. 工作边界与报告口径

- 本项目（`stm32-car-lite`）：STM32F103C8T6 + TB6612FNG + 1103 无刷负压风扇（`PA15/TIM2_CH1`）+ 八路数字灰度（`GRAY_BUS_MODE` 编译期三选一：GPIO / 软件 I²C `PA4/PA5` / 硬件 USART2 `PA2/PA3`）+ 1000 线 1:10 编码器（25 mm 轮）+ MPU6050（支持任意 3D 竖装轴映射），C / STM32Cube HAL，
  HSI/2 × PLL16 = 64 MHz，唯一 PlatformIO 环境 `genericSTM32F103C8`。
- **默认只做软件与主机验证**：可以读代码、改固件/测试/文档、跑 `sh test/run_host_tests.sh` 与 `pio run`。
- **不要擅自烧录、复位、写内存、发 START 或驱动电机**。需要现场信息时，先只读（DAP halt → 读 → resume → detach），
  并记录“读取时 ELF”；未做整片 Flash 比对时不能宣称板上二进制与本地一致。
- 探针/端口问题先跑 `sh tools/free_dap.sh`（默认列表→结束残留 openocd→adapter-only 验证）；不要一上来拔插 USB。
- **三类结论必须分开报**：源码/文档状态、主机与交叉构建结果、实车验证结果。没跑过的检查不能说通过。
- 已知长期红测（跑聚合套件时会中断，属既有状态而非本轮回归）：
  `run_pose_clear_anchor_tests.sh`（`controller_row6`）、`run_q22_turn_origin_tests.sh`（4/6，夹具按旧枢轴点标定）、
  `run_hexagon_entry_tests.sh`。修改它们属独立任务。
- 改完代码后同步：相关测试 → `README.md` 相应小节 → 本文件（若规则变化）→ `CHANGELOG.md`（若仅归档本轮结论）。

## 1. 数据语义（不可混淆）

1. 原始 `raw[i]`：白色 = 0、黑色 = 1（深蓝底预期为 1，须用真实材料确认）。
2. `include/control_config.h` 的 `GRAY_INVERT_ENABLED`：**当前 = 1（巡白线，`line[i]=1-raw[i]`）**；
   `0` 为巡黑线。之后统一以 **1 表示目标线**。`white_count` 字段名保留，含义是“目标线路数”。
3. S0 → S7 是从车体前进方向看的左 → 右；权重 `[-7,-5,-3,-1,+1,+3,+5,+7]`。
4. `error = position - 0`，正值表示目标线在右侧：`left = base + corr`、`right = base - corr`，
   正修正 → 向右转。编码器模式混合 cm/s，PWM 模式混合 PWM。
5. 只有“可靠单一区域”才进位置 PID；全目标、多区域、无线都不能当成居中。
6. 里程/航向是**赛道绝对量**：`world = start + R(start_heading)·(odom.x, odom.y)`，`ROUTE_START_HEADING_RAD` 定义起点朝向。
   不要按起点航向再旋转一次。

## 2. 主授权链路（最重要的一条）

**正段距必须先达到，再由随后确认的灰度节点授权动作。** 计数先满不能放行，位姿到达计算角点也不能授权。

- 门禁值：`d + ROUTE_GATE_LOOKAHEAD_CM − origin ≥ segment_length_cm`，
  `ROUTE_GATE_LOOKAHEAD_CM = GRAY_FORWARD_OFFSET_CM(12.5) + GRAY_SENSOR_HALF_SPAN_CM(3.85) = 16.35 cm`
  （按**探头最外通道**计）。
- 节点证据：最近连续中心线 → 候选分型 → 多帧/位移 → 去重（见 §4）。门禁未达的节点只计数、直行通过。
- `segment_length_cm == 0` 的行按 `junction_count` 授权（旧表兼容），且禁止位姿交棒。
- `junction_count == 0` 忽略计数、只看距离；两者同时 0 → 表非法。
- 距离达到即置 `search_pending`，速度封到入口上限直到路口出现（不会停车，但可能长距离低速爬行）。
- 授权后仍要过**实测入口轮速门禁**（§6），再起枢轴/直行。

## 3. 路口证据与计数

| 证据 | 门槛 |
|---|---|
| 强候选（中心 + 同侧 ≥2 路分支） | 3 帧 / 0.10 cm；目标 LEFT/RIGHT 且同侧强中心分支可 2 帧 / 0.05 cm |
| 弱候选（2~3 路 L 形边、中心 ≥2 路 + 独立外侧区） | 4 帧 / 0.15 cm，单区 ≤3 路（`JUNCTION_EDGE_MAX_WIDTH`） |
| 三块及以上区域 / 双侧桥接 / 外侧单边弱证据 | 拒绝（`JUNCTION_REJECT_SIDE_CHANGE` / `SHAPE`） |
| 候选超时 | 100 ms；采样间隔 >15 ms 中断 |
| 中心记忆 | 250 ms / 1.5 cm |
| 确认后锁定 | 单次计数；离口 `JUNCTION_COUNT_CLEAR_MS/CM = 50 ms / 2 cm` 才重新武装 |
| 横移抑制 | 单区域窄线每帧 ≤2 权重向边缘滑 = 横移证据；`EDGE` 与 **≤3 路**的 `CENTER_BRANCH` 不单独计数，连续 3 帧中心才解除 |
| 4 路及以上中心分支 | 不套用横移锁存，恢复多帧/位移强候选（例如 Q4 的 `0x0f`） |

- 印刷元件（空心电阻、三极管 V、电池极板）**参与计数**：允许“两区域且 ≥3 路”与“两区域、中心两路全空、两侧外组”。
- 形状相同即计数，这是启发式，**不是语义识别**。窗口内虚线/图形也可能误触发，须实车回放校准 `junction_count`。
- `passing_junction = !route_target_ready(...) && !bar_marks_corner(...)`：非目标节点只计一次并直行。

## 4. 转弯几何：四种枢轴，各用各的依据

| 类型 | 识别依据 | 枢轴/接近方式 |
|---|---|---|
| 普通直角 / 普通 `CUSTOM_TURN` | 表内 `turn_approach_cm = TURN_RIGHT_ANGLE_STRAIGHT_CM` (9 cm) | 节点确认后直走该距离；`0` 时退回 `TURN_PIVOT_APPROACH_CM`(24 cm) |
| 三极管角点 | 第 9 列 = `TURN_TRANSISTOR_STRAIGHT_CM`(14) 或 `+5`(19)，且 ≥`TRANSISTOR_PIVOT_APPROACH_MIN_CM`(12) | `min(corner − track/2, d_confirm + TRANSISTOR_NODE_APPROACH_MAX_CM(16.85) − TRANSISTOR_PIVOT_LEAD_CM)`；累积里程只作上限 |
| 电阻紧接转角（95/45/245 cm 链） | `route_scenario_close_corner()` 按表内容匹配，方案 1/4/5/8/9 | 枢轴放到**几何角点**，并保留前一弯枢轴/搜索的出口轴位移 |
| 显式短连接 `short_link_cm>0` | 表内该列 | 前一口确认后的投影几何；`SHORT_LINK_TURN_EARLY_CM=1.0` 再提前 1 cm |

- **不要为了修一行去改全局常数**：三极管行统一提前曾让 Q18 提前转；把出口投影扣进普通行原点曾让 R19 被拉进窗口。
- 枢轴中心对齐的是**出弯轴**：单轮枢轴的旋转中心在轮距中点，所以 90° 行在角点前 `track/2`(7 cm) 起转。
- 滚动圆弧（局部 INS 重构，2026-11-18）：
  - 适用：`corner_arc_enabled=true` 且非显式短连接的 `LEFT`/`RIGHT`/`15°~180° CUSTOM_TURN`（出弯段已知正长度时需 `>= 2R + CORNER_ARC_MIN_LEG_MARGIN_CM(4)`）；方案 1 当前第 0/1/5 行 `corner_arc_enabled=true`，其余行与其它方案 `false`。
  - 几何与入弧：确认路口瞬间锁存局部 INS 状态（`arc_confirm_*`：里程/2D 轮轴位姿 + 航向，不受 `ROUTE_BRAKING` 滑行或累积全局 `waypoint` 漂移影响），若 `waypoint[index]` 与本地确认前伸距偏差 `<= 5 cm` 且更靠前则以 INS `waypoint` 封顶防止确认滞后令角点后移；`route_uses_corner_arc()` 为真时在 `begin_action()` 跳过 `turn_approaching`（`turn_approach_cm=0`），定位角点 `K` 与切线距 `L_tan = R·tan(|target|/2)`（`CORNER_ARC_RADIUS_CM=14`），按速度前瞻门限 `arc_roll_cm <= max(CORNER_ARC_ENTER_TOL_CM(2.0), v·CORNER_ARC_ENTRY_LEAD_S(0.080))` 切入圆弧；提前入弧段（`dphi < 0`）按已走弧长 `s_arc / R` 推进参考角，避免 `arc_progress_rad=0` 反抗入弯。
  - 内轮不停转与收尾：圆弧轴速取本行 `turn_speed`（外偏 `arc_radius_err_cm > 0.5 cm` 时按 `v_nom / (1 + 0.12·(err - 0.5))` 适度收轴速至不低于 `0.55·v_nom` 以收紧曲率）；**无论 IMU 还是编码器模式统一按物理转向比例 `ODOMETRY_HEADING_SCALE` 缩放曲率前馈与反馈**，正向转向半差受 `min(CORNER_ARC_MAX_DIFF_RATIO(0.86)·axle, nom_ff + CORNER_ARC_MAX_EXTRA_DIFF_CM_S(18.0))` 限制并清除减速轮负积分饱和，确保内轮全程正转不停止；圆弧内带强径向闭环 `CORNER_ARC_RADIAL_KP(0.14)` 与出弯轴外偏拉回 `0.16·out_err`（限幅 `0.45 rad`，`rad_err > 1.5 cm` 或 `out_err > 1.0 cm` 时在收尾段保留向内收敛修偏）与 `CORNER_ARC_EXIT_DAMPING(5.0)` 角速度跟踪，末段按角速度平方包络 `CORNER_ARC_SETTLE_ACCEL_RAD_S2(16.0)`（下限 `CORNER_ARC_SETTLE_RAD=0.45`）平方根衰减前馈、阻尼 `CORNER_ARC_SETTLE_DAMPING(4.5)` 并激活 `decel_engaged` 撤前馈。
  - 退出与原点补偿：取消提前预测角交棒，统一由陀螺仪累计转角达到设定角（`arc_turn >= target - CORNER_ARC_EXIT_TOL_RAD(0.02)` 且弧长 `>= 0.55·R·target`）判完成进入 `ROUTE_CLEARING`；`ROUTE_CLEARING` 暂未见线时叠加局部 INS 出弯轴横偏收敛（`JUNCTION_CROSS_KP * across`），防止与白线平行偏走；`anchor_next_segment()` 回退下一段原点 `extra_out = clamp(arc_out - track/2, 0, R + 4)` 对齐枢轴段距基准；出弯对准稳定后清零 `arc_just_exited`，出弯保持不套用 `JUNCTION_EXIT_REWIND_RAD`。
- 出口搜索 `turn_exit_search`：普通 ±90° 枢轴转满角仍无出口时进入，冻结灰度 PID、按出口航向直行、
  双轮 ≤`min(turn_speed, 16)`；`JUNCTION_EXIT_SEARCH_TIMEOUT_MS/CM = 1200 ms / 12 cm` 先到即停车。
- 出口确认门限：普通位置 ±2；**显式短连接** ±3（观测中心约 ±1.65 cm），且逐帧出口轴航向差 ≤0.30 rad、
  连续 3 帧、持续 50 ms / 0.5 cm；普通偏边出口需 100 ms / 0.5 cm、逐帧 ≤0.30 rad。

## 5. 三类特殊行（都属于“用户授权的特例”）

1. **全排横线保持** `bar_hold`：滤波后 `line_mask == 0xFF`（或门禁前 ≥4 路分支）首帧锁航向+里程，
   暂停灰度 PID，按本行 `turn_approach_cm` 直走。`route_bar_hold_caps_speed()` 对 `junction_count < 3` 行及角点横杠
   仍封 `turn_speed`，对 `junction_count >= 3` 行中段非角点保持（`PASS/SIDE` 及门禁前非角点横杠）只锁航向不封速。
   跨候选取消、非目标过口、2 cm 后 FOLLOW 都继续；斜笔画/短暂居中/多区域/无线都不提前恢复 PID。
   **EXECUTING 内不能新建**保持。
2. **虚线行**（`route_scenario_dashed_row()`：前一行 35 cm 且 `short_link_cm>0`，本行 65/75 cm/+90°）：
   - 转弯进入虚线行（`route_entering_dashed_row()`）：`pose_mode` 下枢轴目标直接锁定虚线行计划惯导轴
     `route_turn_exit_heading_rad()`（消除上段 `entry_heading` 残差），仅按惯导角 `DASHED_ENTRY_EXIT_ANGLE_RAD`
     （`0.02 rad` ≈ 1.15°）完成转弯，不沿用普通直角 `0.12 rad` 提前交棒、不触发搜口也不被虚线短划提前截断。
   - 入口 CLEARING（保持 `turn_speed`，不再压到 20 cm/s）与整行 FOLLOW/候选/非目标 CLEARING 都锁定同一惯导轴、
     冻结位置 PID；`route_cruise_speed()` 直接按表内 `cruise_speed`（方案 1/4/9 已提至 `100`，受弯前包络约束），
     通过中间元件（R26）不降速；丢线窗口放宽到 `DASHED_HOLD_LOSS_MS/CM = 3200 ms / 50 cm`；
     末端横杠要求 ≥`DASHED_NODE_MIN_WHITE`(6) 路且仍须连续帧、位移、段距门禁；**持续空白仍停车**。
3. **R25 类空心电阻压在出口杆下**：宽线 + 航向与出口轴对齐时按“出口已过”交棒；
   `EXIT_COMPONENT_EXTEND_ENABLED` 只放宽**上限**（`+COMPONENT_CROSS_MS/CM`），
   **绝不要移动 `capture_line_ms` 基准**——无符号相减会溢出成“立即超时”，这正是上一轮无效的原因。

## 6. 速度、包络与入口门禁

| 量 | 值（源码 `include/motion_config.h`） |
|---|---|
| `segment_length_cm ≤ ROUTE_LONG_SEGMENT_CM`(70) | `ROUTE_SHORT_SPEED_CM_S = 60` |
| 长段 | 表内 `cruise_speed`（> 70 cm 及虚线行均直接按表内 `cruise_speed`） |
| 弯前包络 | `base ≤ sqrt(v_entry² + 2·a_safe·d)`，末 `BRAKING_ENVELOPE_MARGIN_CM = 4` 硬压到入口速度 |
| `a_safe` | `BRAKING_SAFE_DECEL_CM_S2 = 350`（轻量化 <200g + 负压起调值，待实车标定） |
| 弯前撤前馈减速 | 所有 `segment_length_cm > 0 && action != STOP` 行包络生效且 `fast_measured + BRAKING_DECEL_ENGAGE_LEAD_CM_S(4) >= envelope_cap`（及圆弧收尾 `in_settle` / 刚出弯超速段）时激活 `decel_engaged`：`speed_control_update_decel()` 在 `overspeed <= 0` 保持 100% 稳态前馈，在 `overspeed ∈ [0, max(3.0, 0.04·common_t)]` 连续线性撤除共模巡航前馈（保留 `diff > BRAKING_DECEL_STEER_MIN_CM_S(1.2)` 外轮差速前馈），并仅在 `overspeed > BRAKING_DECEL_INTEGRAL_CLEAR_CM_S(1.5)` 时清正向速度积分；正常驱动启用 `SPEED_STEER_PRIORITY_ENABLED=1` 转向优先防推头 |
| 入口速度上限 / 转弯外轮 / 角点横线保持 / 滚动与环岛圆弧轴速 | 表内 `turn_speed`（≤ `WHEEL_TARGET_MAX_CM_S`）；实测轮速超限 → `ROUTE_BRAKING`（双轮 0） |
| 入口 BRAKING 界限 | `2000 ms` / `24 cm` / 航向变化超限 → 转 `RECOVERING`（**不是**无线起转） |
| 出弯 CLEARING 与提速 | 非圆弧 `min(turn_speed, JUNCTION_EXIT_SPEED_CM_S = 60)`；滚动圆弧保持 `arc_exit_speed_cm_s`（`turn_speed`）。圆弧与非圆弧转弯离口后经 `post_turn_aligning` 门禁（连续 3 帧窄线居中 `\|position\|<=1.5`、航向 `<=0.06 rad`、角速度 `<=0.50 rad/s`）：未达标前按 `POST_TURN_SLOW_ACCEL_CM_S2(250)` 缓升并封顶 `90 cm/s`，达标后切 `TURN_EXIT_ACCEL_CM_S2(1000)` 弹射提速 |
| 通过型节点 | `<3` 口行 `COMPONENT_RECOVERY_SPEED_CM_S = 60`；`>=3` 口行不降速、不重置 `braking_slew`、非目标过口 `enter_clear` 不置 `post_turn_slow` |
| 满速 / 前馈 | `VEHICLE_MAX_SPEED_CM_S = 240`（初值，待 25 mm 轮实测），`SPEED_FEEDFORWARD = 255/240` |
| 单轮天花板 | `WHEEL_TARGET_MAX_CM_S = 500`（表值不得超过） |

- 目标不是实测。降目标不等于已降速；堵转/反向/速度 PID 保护照旧。
- `junction_count < 3`（1 或 2）的行过元件/路口/横杠的降速与恢复保持原样。
- `TURN_APPROACH_SLOWDOWN_ENABLED=1` 时短段转弯从 START 起就限到入口上限；通过型节点**不再**用 16 cm/s 爬行。
- `TRACKING_SPEED_LEAD_CM_S=30`、`TARGET_RISE_CM_S2=600`、`BRAKING_TARGET_JERK_CM_S3=6000`、`STARTUP_RAMP_TIME_S=0.5`：正常 TRACKING 时共同外轮目标最多领先较快实测轮 30 cm/s，在保留差速纠偏的同时放开直线加速推力。
- 反向制动默认关闭（`MOTOR_REVERSE_BRAKE_ENABLED=0`、`BRAKING_REVERSE_HARDWARE_CONFIRMED=0`），
  `REVERSE_BRAKE_MIN_CRUISE_CM_S=200` 只对快速组生效。`motor_stop()` 是 STBY 待机，不是短刹；不要混称。

## 7. 丢线、异常与有界恢复

| 场景 | 界限 |
|---|---|
| 普通 FOLLOW / 未确认候选 | `400 ms / 8 cm` → `LINE_STOP_LOST` |
| 位姿模式直行（`pose_mode`） / `bar_hold` 期间 | `2000 ms / 30 cm`（`POSE_BOUNDED_LOSS_MS/CM`）；**`line_mask==0` 无条件 arm**，不以位姿横偏为前提 |
| 普通 EXECUTING/CLEARING | 由阶段时距接管（不是立即停车）；转 `RECOVERING` |
| 图形单次恢复 | `12 cm / 1200 ms` / 每次动作一次，超限回原控制（不再直接 `EXIT_RECAPTURE`） |
| `RECOVERING` | 从最后连续 3 帧可靠窄线起算 `1200 ms / 12 cm`；持续有线会刷新；`NAVIGATION_RECOVERY_SPEED_CM_S`(16) 上限 |
| 离口去重 | `1500 ms / 20 cm` 总边界（`JUNCTION_CLEAR_TIMEOUT_MS` / `JUNCTION_CLEAR_MAX_CM`） |
| 动作超时 | 90° = 3000 ms，自定义角按比例；`STRAIGHT` 4500 ms（`JUNCTION_STRAIGHT_TIMEOUT_MS`） |

- 普通 LEFT/RIGHT/STRAIGHT/CUSTOM_TURN 的 EXECUTING/CLEARING **不因灰度失线直接停车**；
  到角无线不自动成功、不更新位置 PID、不豁免角度与出口证据。
- 位姿模式 FOLLOW 的分工：**灰度位置 PID 控向**，IMU 只做 `STRAIGHT_YAW_DAMPING`(1.2) 阻尼；
  只有灰度不可用（无线/宽线/多区域/图形）才按位姿保持 + 横偏回线。
  `gray_plausible()` 只看形状：单区域窄线一律可信，位姿只否决宽线/多区域/图形/无线。
  `JUNCTION_POSE_GRAY_SPREAD`、`POSE_GRAY_TRIM` 已停用（保留常量只为与仿真器同名）。
- 位姿交棒：`ROUTE_WAYPOINT_EXIT_CM = 14`、`ROUTE_WAYPOINT_EXIT_ANGLE_RAD = 0.12`；
  非 90° `CUSTOM_TURN` 不给这 0.12 rad 余量（必须转到设定角，出口无线也允许）；
  位姿离口 `ROUTE_CLEAR_POSE_CM = 2`，过口后要保留真实中心走廊（3 帧 / 20 ms / 0.3 cm）。
- `LOST_LINE_STOP_ENABLED=0` 只在非路径实验生效；`PRESET_ROUTE_ENABLED=1` 时路径模式强制有界停车。
- 明确 START 才启动，`STOPPED` 不自动恢复；`ROUTE_AUTO_RESUME_ENABLED` 保留但始终拒绝。
- 硬保护不放宽：编码器计数跳变 / 堵转 / 确认反向 / 速度 PID / 输入非法 / 控制时序 / 俯仰锁存 / 看门狗。
  反向反馈用左右独立确认（50 ms 或 0.1 cm；-5 cm/s 立即锁存），确认期间只撤输出不进入 STOPPED。

## 8. IMU（MPU6050）

- `MPU6050_ENABLED=1`：优先 IMU 航向；**运行期采样分 `OK/STALE/FAULT_I2C/FAULT_DATA`**
  （`Mpu6050Sample` / `HeadingSample`）。
  - `STALE`（1 kHz 采样 vs 200 Hz 控制的正常相位竞争）= 保持上一帧航向，**不降级**；
    连续 `MPU6050_STALE_TIMEOUT_MS=100` 无新样本才升级为停摆。
  - I²C 失败先在本周期有界重试 `MPU6050_RUNTIME_READ_RETRIES=1`（只在故障链第一帧），
    仍失败须连续 `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级（`HEADING_FALLBACK_I2C`）。
  - 数据非法（NaN / 越界 / 俯仰保护）= **当帧**降级（`HEADING_FALLBACK_DATA`）。
  - 降级后本次上电不自动跳回；`START` 不清除降级；复位才重新初始化。
- **运行期每周期只发一次 I²C 事务**：`0x3A` 起 15 字节 burst（`burst[0]`=状态，`burst[1..14]`=载荷），
  俯仰关闭也复用同一次连读的陀螺 Z。最坏阻塞 4 ms → 2 ms（`MPU6050_I2C_TIMEOUT_MS=2`）。
  初始化路径（`0x3A` 状态、`0x47`、重力基线）不变，那是待机下的 25 ms 事务。
- 初始化失败不阻塞 START；`imu_init_failure_stage` 保留证据（0 成功、1 I²C 初始化、2 探测、
  3 配置、4 新样本、6 回读、7 校准质量、8 释放、9 总线恢复电平）。
- 俯仰保护 `MPU6050_PITCH_STOP_ENABLED=1`：`|pitch| > 40°` 连续 50 ms → `LINE_STOP_TILT`；
  `0.70g~1.30g` 之外的采样不计时。已锁存的俯仰停车不因降级自动解除。
- 编码器降级航向 `turn = (Δl − Δr)/WHEEL_TRACK_CM × ODOMETRY_HEADING_SCALE(0.748)`；
  标定步骤：读 `handoff_turn_rad` + 量车体实际角 → `新系数 = 当前系数 × A/(handoff×180/π)`。
  同一条 90° 行 IMU 与编码器分支的交棒角应差 ≤4°。
- **轴映射与 3D 防拿起**：`MPU6050_YAW_AXIS`（`0=X / 1=Y / 2=Z`，竖装默认 `1=Y`）与 `MPU6050_FWD_AXIS`（竖装默认 `2=Z`），`g_diagnostics.imu_gyro_raw[0..2]` 暴露原始三轴便于核对；`tilt_guard_set_baseline()` 在启动静止时锁存 3D 重力单位基线，平装/倒装/竖装全自动防拿起。
- 运行期自恢复未启用，已清理旧残留宏与未实现声明。

## 9. PC13 状态灯

- 上电/复位先写**灭灯电平**再切输出，避免初始化闪一下。
- 判定 `gyro_ok = imu.ready && heading_source == HEADING_IMU`：常亮 = 仍用 IMU；闪烁（250 ms 亮/灭）= 陀螺仪异常。
- **每秒复查一次**；SysTick 只做 1 ms 计数 + 置标志，判定与闪烁相位在控制循环 `status_led_update()` 非阻塞推进。
  **中断里不读 I²C、不驱动 GPIO**（会吃掉 5 ms 控制预算）。
- 不逐帧看 `imu_valid`/`STALE`，否则正常相位竞争会让灯乱闪。`MPU6050_ENABLED=0` 时灯保持熄灭。
- 极性 `STATUS_LED_ACTIVE_LOW=1`（低电平点亮）；若实物相反，把该宏设 0 后重编译，不要改初始化流程。

## 10. 控制周期与计时保护

- 固定 **2 ms（500 Hz）**，PID 用实际 `dt`；单次间隔 > `CONTROL_MAX_INTERVAL_MS`(6 ms) → 锁存停车。
- 计算耗时用 DWT（1/64 µs）写入 `task_duration_us`：**单周期 ≥2 ms 只记录**；
  连续 2 周期超预算或单次 ≥4 ms 才锁存 `LINE_STOP_FAULT`（只在受控行驶时 arm）。
  触发值写 `task_timing_fault_us`，IDLE/STOPPED 只留峰值 `task_overrun_peak_us`。
- 无刷负压风扇（`src/esc.c`）：`PA15 / TIM2_CH1`（`TIM2_PARTIAL_1` + `SWJ_NOJTAG`），上电 `1000 µs` 解锁，IMU 校准期间停转，START 先软启动预增压 `0.25 s` 再起步，直道/刹车/圆弧动态协同，任何停止或异常立即归零停转。
  **不要放宽**：若仍超预算，先看 `imu_retry_count/imu_fault_count` 与实测分布。
- IWDG 只作卡死复位退路；不要在运行中冻结看门狗后宣称“暂停会安全停车”。

## 11. 路径表

- 文件 `src/route_table.c`，由 `test/sync_new_track_routes.py` 生成，但**已含手工实车标定**：
  **当前不要运行生成器覆盖**（它会写回几何值并重建其它手工方案与宏）。
- 字段顺序：
  ```c
  {junction_count, turn_speed, action, cruise_speed, angle_deg,
   corner_arc_enabled, segment_length_cm, short_link_cm, turn_approach_cm}
  ```
  - `angle_deg`：`CUSTOM_TURN`/`HEXAGON` 右正左负，`HEXAGON` 取绝对值 60~720 且不得取模。
  - `segment_length_cm`：START/上次动作完成点 → 目标灰度触发点的**总长**，中间节点不重建；
    未标定行 = 图纸几何 − 5 cm；**实车标定例外见逐行注释**（例：方案 4 索引 7 = 265）。
  - 末项必须 `STOP`，中途不得 `STOP`；`turn_speed ≤ cruise_speed`。
- `ROUTE_SCHEME_SELECT`：源码当前默认 **1**，可选 0~10（`#if` 只编译一张）。
  | 方案 | 内容 |
  |---|---|
  | 0 | 4 行调试表（含一处手工 234 cm 标定） |
  | 1 | 全元件 30 步（走虚线 + 环岛，当前默认） |
  | 2 | 不走虚线 28 步 |
  | 3 | 外框测试圈 5 步 |
  | 4 | 走虚线、不进环岛 29 步 |
  | 5 | 1 的快速版 30 步（220/64） |
  | 6 | 2 的快速版 28 步（160/28） |
  | 7 | 3 的快速版 5 步（260/64） |
  | 8 | 环岛单独测试（23 步手工表），锚点 `(345,110)` 朝南 |
  | 9 | 方案 4 的 `index 12…28` 后缀 17 步，锚点 `(375,220)` 朝北，末 STOP 在 P（不闭环） |
  | 10 | 环岛单独测试 2 步（`HEXAGON 360°` + `STOP`），锚点 `(345,110)` 朝南 |
- 起点锚点 `route_scenario_start_pose()`：方案 8/10 = `(345,110)` 朝南；方案 9 = `(375,220)` 朝北；
  其余（生产 1–7、调试 0）= `P(0,110)` 朝北。**方案 1 是生产整圈（第 0 行“P 北上”），
  不得与 8/10 的环岛测试锚点混用**；照别人的方案换表时必须同时核对起点与航向，否则 waypoint 链整体错位。
- 表行上限 `ROUTE_MAX_STEPS = 64`，超限在 `route_init` 直接判 `ROUTE_FAILED/INVALID`。
- 手改单行段距会**平移其后所有 waypoint**（链式累加），弯前包络/圆弧/环岛校验都读这条链。
- **HEXAGON 采用 `R = 32.5 cm` INS 匀速圆弧绕环（2026-11-15）**：
  入口节点确认并过实测轮速门禁后，在 `HEXAGON_ENTERING` 按本行 `turn_approach_cm`
  （`HEXAGON_ARC_APPROACH_CM = 30.0 cm`；仅 `segment_length_cm==0 && turn_approach_cm==0`
  的旧表退回固定 `V0` 位姿距离）直行到 `V0` 切点；`ENTERING→FOLLOWING` 用当前轮轴位姿与
  相对 `entry_heading` 解缠绕的计划航向 `hbase` 动态锚定圆心（吸收整圈累积漂移），
  按 `turn_speed` 匀速执行 `R = 32.5 cm` 顺/逆时针圆弧（方案 1/5/10 `+360°`、方案 2/6 `-360°`）
  至满足转角/弧长/圆心角条件，交棒 `ROUTE_CLEARING`（仅 `!pose_mode` 旧夹具保留 `HEXAGON_EXITING`）。
  `HEXAGON` 期间与 `pose_mode` 离口期暂停灰度位置 PID，`route_owns_gray_loss()` 免疫无线/全杠/分支；
  紧随其后的下一行启用 `after_hexagon` 扩展失线边界并允许 `>=4` 路目标在达段距后放行中心历史。

### 表内实车标定值（改前先看注释）

- `TURN_RIGHT_ANGLE_STRAIGHT_CM = 9.0`、`TURN_TRANSISTOR_STRAIGHT_CM = 14.0`、
  `TURN_Q4_STRAIGHT_CM = TURN_TRANSISTOR_STRAIGHT_CM + 4.0 = 18`（方案 1/4/8/9 的 Q4 行共用；
  2026-11-13 现场：15 cm 仍偏早、右转后丢线，按用户要求再延后 3 cm）。
  方案 5/6（快速版）的同一 Q4 几何行仍用裸 `TURN_TRANSISTOR_STRAIGHT_CM`，属故意不同。
- 方案 4 索引 7（底边东行）`segment_length_cm = 265`（几何 280−5 = 275 曾被实车门禁证明晚 7.5 cm）。
- 方案 0 调试行 `234`（几何 239−5）。

## 12. 更换赛道移植清单

| 位置 | 常量/字段 | 漏改后果 |
|---|---|---|
| `motion_config.h` | `ROUTE_START_X_CM/Y_CM/HEADING_RAD` | 原点/首段朝向写死，整链平移或旋转 |
| 同上 | `HEXAGON_ARC_RADIUS_CM`、`HEXAGON_ARC_APPROACH_CM`、`HEXAGON_CENTER_X/Y_CM`、`HEXAGON_SIDE_CM` | 环岛圆弧半径/入环接近距或参考几何与赛道不符 |
| 同上 | `CORNER_ARC_RADIUS_CM` | 所有 90° 弯共用同一滚动半径 |
| 同上 | `ROUTE_MAX_STEPS` | 超限直接判表非法（已改为显式报错） |
| `route_table.c` | `junction_count` / `segment_length_cm` / `turn_approach_cm` | 转早/转晚；`-5 cm` 约定下几何 ≤5 会写成 0、退化成“只按计数” |
| `route_table.c` | `ROUTE_SCHEME_SELECT` + 起点锚点 | 选错表或起跑点，整圈位置全错 |
| `motion_config.h` | `WHEEL_TRACK_CM`(14)、`COUNTS_PER_WHEEL_REV`(1064)、`ODOMETRY_DISTANCE_SCALE`(1.0)、`ODOMETRY_HEADING_SCALE`(0.748) | 里程/速度/转角/枢轴中心全偏 |

## 13. 诊断与停车

- 停车快照 `g_diagnostics.stop_snapshot`：原因、阶段、灰度、计数、角度、清零前目标/实测、恢复年龄位移。
  RAM 复位即丢失；**结构体布局会随版本变，现场必须用读取时 ELF 解释**。
- `route_failure` 编号：1 非法、4 候选超时、5 动作/离口超时、6 过转、7 错向、8 图形恢复超限、
  9 搜口超限、10 入口制动超限、11 已捕获出口再次失线、12 直行离口未恢复、13 末段余量耗尽仍超速
  （旧编号 2/3 停用）。
- `follow.navigation_trace`：每周期 128 帧（5 ms → 640 ms），含触发停车当帧并冻结；
  接受 START 才清空。窗口不含之前的历史，回放要舍弃前两帧暖机。
- 其它常用：`route_index/junctions_seen/search_pending/candidate_kind/candidate_reject`、
  `turn_exit[i].line_confirmed_exit/handoff_turn_rad`、`exit_anchor_*`、`heading_source/fallback_reason`、
  `imu_sample_state/fault_streak/ok_count/stale_count/fault_count/retry_count`、`task_duration_us`。

## 14. 验证入口

```sh
sh test/run_host_tests.sh      # 主机回归（ASan/UBSan，两极性 + 多模式）
pio run                        # 交叉构建（唯一环境）
git diff --check               # 空白检查
```

- 主机套件当前**先后在既有红测处中断**：依次通过 `run_timing_guard_tests.sh`、`run_control_schedule_tests.sh`、
  `run_corner_arc_tests.sh`、`run_status_led_tests.sh`、`run_imu_sample_stability_tests.sh` 与 `test_hexagon.c` 后，
  先停在 `run_ins_hexagon_tests.sh`（`test_ins_hexagon_schemes.c:369`，因 `13eb63e` 调整 `route_table.c` 方案 1 第 1 行段长 `40→30 cm` 使 `waypoint_x_cm[9]=320 vs 330`）；其后仍有 `run_fast_straight_tests.sh`（`test_route_table_contracts:258`，方案 1 `<3` 口行 `cruise=100`）、`run_turn_speed_unlock_tests.sh`（`FAIL test_planner_entry_speed_limits:143`）、`run_scheme9_q4_approach_tests.sh`、`run_q22_turn_origin_tests.sh`、`run_pose_clear_anchor_tests.sh`、`run_hexagon_entry_tests.sh`、`run_straight_gray_steer_tests.sh`（`line 222`）等既有表值/参数漂移红测；**不能宣称全绿**。报结果时给出中断点与已完成项。
- 定向脚本（按改动选择，均已接入 `run_host_tests.sh`，除注明外）：
  `run_corner_arc_tests.sh`、`run_fast_straight_tests.sh`、`run_ins_hexagon_tests.sh`、`run_dashed_hold_tests.sh`、`run_scheme9_q4_approach_tests.sh`、`run_scheme9_start_tests.sh`、
  `run_r17_turn_origin_tests.sh`、`run_close_resistor_corner_tests.sh`、
  `run_transistor_corner_origin_tests.sh`、`run_q16_pivot_center_tests.sh`、`run_q22_turn_origin_tests.sh`（红）、
  `run_r25_wide_exit_tests.sh`、`run_transverse_bar_hold_tests.sh`、`run_passing_corner_handoff_tests.sh`、
  `run_bottom_right_turn_tests.sh`、`run_ordinary_exit_edge_tests.sh`、`run_short_link_edge_tests.sh`、
  `run_short_link_exit_capture_tests.sh`、`run_two_turn_short_link_tests.sh`、`run_pose_turn_distance_tests.sh`、
  `run_pose_node_authorization_tests.sh`、`run_pose_exit_search_tests.sh`、`run_pose_clear_anchor_tests.sh`（红）、
  `run_encoder_heading_scale_tests.sh`、`run_straight_gray_steer_tests.sh`、`run_route_capacity_tests.sh`、
  `run_ring_test_start_pose_tests.sh`、`run_parallel_lines_tests.sh`、`run_smooth_center_branch_tests.sh`、
  `run_imu_sample_stability_tests.sh`、`run_turn_speed_unlock_tests.sh`、`run_status_led_tests.sh`、`run_timing_guard_tests.sh`。
- 未接入聚合入口（需显式开关）：`ROUTE_NEW_ALGO_TESTS=1`、`ROUTE_GENERATOR_CHECK=1`、
  `ROUTE_OLD_ENCODER_TESTS=1`、`test/run_pending_rewrite_tests.sh`（已知过期夹具）。
- 仿真器（工作区外 `/Users/zhendong/Documents/stm32car_simulator`）**不在本仓库**：
  同名常量需手工同步；`ROUTE_GATE_LOOKAHEAD_CM` 等与固件 1:1 的差异要单独记录。

## 15. 文档与证据归档（2026-11-13 起）

- `AGENTS.md`（本文件）= **当前规则**，每轮覆盖，长度控制在可读范围。
- `CHANGELOG.md` = 历史流水，**按日期倒序**，每条只写结论 + 边界 + 证据链接。
- `docs/evidence/` = 只保留 **2026-11-05 及以后**、且必须有 `README.md` 或在
  `docs/evidence/README.md` 索引里登记；`SHA256SUMS` 为校验和（`sh tools/evidence_checksums.sh`）。
- 二进制默认留在仓库（LFS 未启用，若已安装 git-lfs 可按 `docs/EVIDENCE-LFS.md` 迁移或挂附件）。
- `README.md` = 面向读者/队友的现状、接线、控制说明与图示；已过期的历史条目删除或缩短，
  细节让读者去 `CHANGELOG.md`。
- `.vscode` 只保留平台无关的 `extensions.json`；`settings.json`、`c_cpp_properties.json`、`launch.json`
  与 `compile_commands.json` 一律生成/忽略，不要提交带绝对路径或 `macos-gcc-arm` 的配置。
- README 的 Mermaid（总体架构 + 运行状态）在模块/数据流/转向符号/状态策略变更时必须同步；
  **不要声称渲染已验证**，说明未渲染。
