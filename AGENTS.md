# 项目协作约定（当前有效规则）

> 本文件**只写现在生效的规则**：每轮任务开始时按实际情况覆盖相关条目，历史流水一律进
> [`CHANGELOG.md`](CHANGELOG.md)。证据目录只保留索引与校验和，见
> [`docs/evidence/README.md`](docs/evidence/README.md)。
>
> 描述代码行为时以**源码**为准；本文件与源码冲突，先改本文件并说明原因，不要把文件当规范去回改代码。

---

## 0. 工作边界与报告口径

- 本项目（`stm32-car-lite`）：STM32F103C8T6 + TB6612FNG + 1103 无刷负压风扇 / **8 位 BLHeli_S 架构电调（固定单向）**（`PA15/TIM2_CH1`，`TIM2_PARTIAL_1` + `SWJ_NOJTAG` 保留 SWD `PA13/PA14`，默认 `400 Hz` PWM、`ESC_BIDIRECTIONAL=0` 单向 `1000 µs` 解锁 / `1000~2000 µs` 固定方向油门映射；信号线接 `PA15` [A15 载板 `J18` 含 `R5` `10 kΩ` 下拉]、地线接 `GND` 共地，若带 BEC +5 V 红线不接）+ **16 路多路复用数字灰度**（`GRAY_BUS_MODE` 编译期四选一：默认 `GRAY_BUS_ADC` `PA0=As, PA1..PA4=S0..S3` / 方式二 5-GPIO `PA10=As(5V耐压FT), PA1..PA4=S0..S3` / 8 路软件 I²C `PA4/PA5` / 8 路硬件 USART2 `PA2/PA3`）+ 1000 线 1:10 编码器（25 mm 轮）+ MPU6050（支持任意 3D 竖装轴映射），C / STM32Cube HAL，
  HSI/2 × PLL16 = 64 MHz，唯一 PlatformIO 环境 `genericSTM32F103C8`。
- **默认只做软件与主机验证**：可以读代码、改固件/测试/文档、跑 `sh test/run_host_tests.sh` 与 `pio run`。
- **不要擅自烧录、复位、写内存、发 START 或驱动电机**。需要现场信息时，先只读（DAP halt → 读 → resume → detach），
  并记录“读取时 ELF”；未做整片 Flash 比对时不能宣称板上二进制与本地一致。
- 探针/端口问题先跑 `sh tools/free_dap.sh`（默认列表→结束残留 openocd→adapter-only 验证）；不要一上来拔插 USB。
- **三类结论必须分开报**：源码/文档状态、主机与交叉构建结果、实车验证结果。没跑过的检查不能说通过。
- 已知长期红测说明：**旧电子元件与旧赛道方案漂移红测已随元件特例清理移除，`sh test/run_host_tests.sh` 现已端到端全绿通过**；独立开关未默认启用的遗留脚本（如 `ROUTE_NEW_ALGO_TESTS=1` 下的 `run_turn_speed_unlock_tests.sh` 及 `run_pose_clear_anchor_tests.sh` 等未接入聚合入口的历史夹具）属独立历史遗留，不纳入默认回归。
- 改完代码后同步：相关测试 → `README.md` 相应小节 → 本文件（若规则变化）→ `CHANGELOG.md`（若仅归档本轮结论）。

## 1. 数据语义（不可混淆）

1. 原始 `raw[i]`：白色 = 0、黑色 = 1（深蓝底预期为 1，须用真实材料确认）。
2. `include/control_config.h` 的 `GRAY_INVERT_ENABLED`：**当前 = 1（巡白线，`line[i]=1-raw[i]`）**；
   `0` 为巡黑线（`line[i]=raw[i]`）。之后统一以 **1 表示目标线**。`white_count` 字段名保留，含义是“目标线路数”。
   - **灰度总线运行时处理**（`src/main.c` / `src/line_follow.c`）：`gray_driver_read()` 失败不再回放缓存旧掩码；`line_follow_set_gray_health(false)` 在当周期立即屏蔽为 `GRAY_NONE`，禁止带总线故障 `START`，连续 `GRAY_BUS_FAULT_CONFIRM_FRAMES = 3` 帧且持续超过 `GRAY_BUS_FAULT_TIMEOUT_MS = 200 ms` 或超失线距离，在启用自动停车时故障停机（`gray_fault_streak` / `gray_fault_count` 可诊断）。
3. 通道 0 → `GRAY_CHANNEL_COUNT - 1`（默认 16 路）是从车体前进方向看的左 → 右（可用 `GRAY_CHANNEL_REVERSE=1` 软件镜像）；16 路归一化权重在 `[-7.0, +7.0]`（`(2*i - 15) * (7.0f / 15.0f)`），8 路权重为 `[-7,-5,-3,-1,+1,+3,+5,+7]`。
   - 当前 PlatformIO 固件以 `GRAY_IGNORE_S9=1` 屏蔽 16 路逻辑 S9。S8、S10 同时亮时才跨 S9 判断连续，S9 不参与亮位、计数和质心。可用通道全亮（`GRAY_MASK_ACTIVE = 0xFDFF`）按全排横线处理。原始读数保留供诊断，真实失线与总线故障保护继续生效。硬件修复后将编译参数设为 0。
   - 屏蔽 S9 且总线健康时，16 路编码器普通巡线在 `GRAY_NONE` 和窄线恢复确认帧以上一帧外轮目标封顶，取消额外失线限速。弯前包络和航向纠偏仍生效。只压 S9 与真实失线无法区分，关闭丢线停车时可能持续高速行驶。发车、急弯搜索、冲刺停车和故障接管维持各自规则。
4. `error = position - 0`，正值表示目标线在右侧：`left = base + corr`、`right = base - corr`，
   正修正 → 向右转。编码器模式混合 cm/s，PWM 模式混合 PWM。
   - **串级转向架构**（`include/steer_control.h` / `src/steer_control.c`）：
     - **外环（巡线核心）**：**二次项非线性 PD**（$u_p = k_{p1} e + k_{p2} s_v |e| e + k_d \dot{e}_{\text{filt}}$，严格 **`I = 0`** 防止过弯积分饱和导致出弯甩尾），默认参数 `OUTER_KP1_RAD_S = 0.040f`、`OUTER_KP2_RAD_S = 0.032f`（超过 `OUTER_CURVE_SPEED_REF_CM_S = 90` 按车速同比放大，上限 `OUTER_CURVE_SPEED_MAX_SCALE = 2.2f`；当使用默认 `OUTER_KP2_RAD_S` 且偏差进入外侧通道 `|e| > 3.0` 时，平滑 `C¹` 接入边缘高阶增益 `OUTER_EDGE_KP2_RAD_S = 0.270f` 以提供足够小半径弯道曲率而不扰动直道稳态）、`OUTER_KD_RAD_S = 0.0014f`、`OUTER_DERIVATIVE_TAU_S = 0.012f`，输出期望偏航角速度 $\omega_{\text{ref}}$（限幅 `OUTER_MAX_YAW_RATE_RAD_S = 18.0f rad/s`）。
     - **内环（抗物理干扰核心）**：**500 Hz（2 ms 控制周期）陀螺仪偏航角速度闭环**，直连 `imu.gyro_z_rate_rad_s`（零低通相位滞后）。`STEER_INNER_MODE` 编译期二选一：
       - `STEER_INNER_LADRC (1)`（默认首选）：一阶线性自抗扰控制器（二阶离散 LESO 实时估计包括减速带、单轮打滑、侧风、负压波动与左右电机差异在内的“总扰动” $z_2$ 并前馈抵消），参数 `LADRC_B0 = 6.0f`、`LADRC_WC_RAD_S = 28.0f`、`LADRC_WO_RAD_S = 90.0f`、`LADRC_Z2_LIMIT = 240.0f`、`LADRC_Z2_LEAK_PER_S = 23.5f`；带饱和反馈抗积分漂移。
       - `STEER_INNER_PID (2)`（备选）：高速位置式 PID（`YAW_RATE_PID_KP = 3.2f`、`KI = 20.0f`、`KD = 0.015f`、`INTEGRAL_LIMIT = 2.5f`、`DERIVATIVE_TAU_S = 0.004f`）。
       - IMU 不可用/降级时内环无缝回退到 `STEER_YAW_FF_CM_S_PER_RAD_S * omega_ref - ENCODER_YAW_DAMPING_CM_S_PER_RAD_S * yaw_rate`。
5. 常规“可靠单一区域”（16 路单区宽上限：编码器 `12` 路 / PWM `14` 路；8 路：`6`/`7` 路）进入外环非线性 PD；目标线掩码全零（断线）、可用通道全一（`GRAY_MASK_ACTIVE`，十字）、多区域（斑马线等）或超宽都不能当成居中——外环立即冻结并切入 `LINE_GAP_HOLD`，通过 16 槽环形缓冲锁存**进入干扰前 `HEADING_HOLD_LOOKBACK_MS = 20 ms` 的历史干净陀螺航向**，由内环锁死车身笔直冲过干扰区直至重新扫到可靠窄线。纯巡线模式（`PRESET_ROUTE_ENABLED=0`）下：
   - 外环在 `|position| > 1.0 && fwd > 20 cm/s` 时叠加纯追踪前瞻曲率前馈（`steer_line_preview_curvature`），并通过 `steer_curve_speed_limit()` 按摩擦圆横向加速度上限 `PROFILE_LAT_ACCEL_CM_S2` 对前瞻曲率与实测曲率动态限速；速度环同步施加 `PROFILE_TRACTION_ACCEL_CM_S2` 纵向牵引加速限幅防打滑。
   - 若进入完全失线前 `PURE_CORNER_MEMORY_MS = 120 ms / PURE_CORNER_MEMORY_CM = 10 cm` 内记住有效单边急弯（`|pos| >= 3.5` 或 `steer_corner_cue_direction` 单侧偏置线索；回到居中窄线 `> PURE_CORNER_CLEAR_CM(5.0)` 清除），则触发 `pure_corner_searching` 沿动态收紧半径（`steer_corner_search_radius`：`9.5 cm` 在转角 `1.0~1.6 rad` 线性收紧至 `PURE_CORNER_PIVOT_RADIUS_CM = 6.0 cm`）与摩擦圆外轮限速搜线（启用丢线停车时的边界 `40 cm / 1200 ms / 3.3 rad`，支持 120°~135° 锐角折弯并屏蔽反侧假边线），重扫到同侧 `GRAY_VALID` 时保持搜索窗直到稳定帧退出异常态后再回归常规巡线。
   - 16 路编码器路径模式仅在普通位姿 `ROUTE_FOLLOW` 中允许单路缺口纠偏（`split_lane_tracking`）。总线健康、近期位置可靠、无横线保持或选边，连续 3 帧双区 3/4 窄带触及 S6～S9、缺口位置相同且补齐后与最近可靠位置相差 ≤2 权重，才用补齐中心巡线并刷新可靠位置。之后同缺口 2/3 最多沿用 2 帧。基础速度不超过 `AMBIGUOUS_SPEED_CM_S`，不写干净航向历史。原始观测、发车捕线、节点授权、离口确认和失线时距上限不变。
   - 16 路 KEEP 按守线侧选 2～4 路实线质心。第 26 步已建立惯导原点且处于 FOLLOW 时，控制层也接受灰度分类器选中的 5～6 路连续带。该带须触及中心四路、质心在守线侧且观测有效。只用选中带纠偏，不合并旁边的虚线，不改变节点授权证据。出弯 20 cm 内允许按出口投影重捕。以当前航向加 0.10 rad × 位置纠偏，惯导确认后位置绝对值 ≤0.5 时改以出口轴为基准。失线回线系数 0.08 rad/权重，出口轴限幅 ±0.42 rad，不刷新失线预算。中心宽带保速最多 60 ms / 8 cm。
6. 里程/航向是**赛道绝对量**：`world = start + R(start_heading)·(odom.x, odom.y)`，`ROUTE_START_HEADING_RAD` 定义起点朝向。
   不要按起点航向再旋转一次。

## 2. 主授权链路（最重要的一条）

**灰度节点行必须先达到段距门禁，再由随后确认的灰度节点授权动作。** 三角形在 X 前用连续直线授权，X 只校正里程，弧间按里程衔接，直线捕线后恢复节点授权（§11）。计数先满不能放行，位姿到达计算角点也不能授权。

- 门禁值：`d + ROUTE_GATE_LOOKAHEAD_CM − origin ≥ segment_length_cm`，
  `ROUTE_GATE_LOOKAHEAD_CM = GRAY_FORWARD_OFFSET_CM(17.0) + GRAY_SENSOR_HALF_SPAN_CM(6.0) = 23.0 cm`
  （16 路按**探头最外通道**计；8 路兼容模式 `GRAY_SENSOR_HALF_SPAN_CM = 3.85 cm`）。
- 节点证据：最近连续中心线 → 候选分型 → 多帧/位移 → 去重（见 §4）。门禁未达的节点只计数、直行通过。
- `segment_length_cm == 0` 的行按 `junction_count` 授权（旧表兼容），且禁止位姿交棒。
- `junction_count == 0` 忽略计数、只看距离；两者同时 0 → 表非法。
- 距离达到即置 `search_pending`，速度封到入口上限直到路口出现（不会停车，但可能长距离低速爬行）。
- 16 路决赛第 25～27 步使用 `ROUTE_ARC_FROM_EXIT`。位姿模式下上一弯离口并重建原点才置 `dash_ins_armed`，允许里程授权。未建立原点时仍需灰度节点。总线故障不能作为授权证据。第 25 步用 53 cm 规划减速，扣除 23 cm 前瞻后，段距 30 cm 开窗。已建立离口原点时，横臂须为单区至少 7 路、转向侧外六路全亮且非全排。30～40 cm 前段还须先有近期单区居中实线（250 ms 内、1.5 cm 内），再连续确认横臂 4 帧且位移至少 0.15 cm。候选期间逐帧复核横臂，中心记忆到期不打断连续确认。40 cm 起按原强横臂 2 帧、0.05 cm 确认。未建立原点时仍需灰度，超过 69 cm 未确认则报窗口故障。第 26 步从 59 cm 起接收灰度证据。第 27 步已建立离口原点时，仅在 [110, 113) cm 增设早到横臂识别。中心两路和转向侧外六路须同时亮，亮线总数至多 10 路，连续 4 帧且位移至少 0.15 cm。未确认则按原规则从 117 cm 起判断，断线、全排不能提前授权。第 27 步建立离口原点后，段距达 117 cm 且连续无线（健康总线的 `GRAY_NONE`）时，允许按惯导确认，不再要求近期中心线。仍须位姿有效、相对出口轴偏差 ≤0.42 rad，并通过连续帧、位移和实测轮速检查。门槛前的无线帧不计入确认。三段最终里程兜底分别为 61.6（启扇 59.6）、66、126 cm，允许 2 cm 确认窗口。仍检查总线、航向、多帧、位移和实测轮速。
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

- **已移除全部电子元件特例**（`gray_is_component_pattern()`、`gray_is_parallel_pair()`、空洞图形放行及 `component_recovery`/`component_cross_*` 均已删除）：决赛赛道不再放置电子元器件，`JUNCTION_EVIDENCE_SEPARATED` 现要求中心两路非空 `(o.line_mask & 0x18U) != 0U`，避免斑马线/双平行线（如 `0x66`/`0xC3`）被误判为路口。
- `15° ≤ |angle| < 90°` 的 `CUSTOM_TURN`（带门禁或 `bend_gate`）：若过弯无岔路分支证据（如 `45°` 起点倒角或 `72°` 五边形纯折角），到达段距门禁并发生持续弯道偏转（`bend_deflected`）即可完成授权交棒，避免 `search_pending` 卡死在低入口速度。
- 形状相同即计数，这是启发式，**不是语义识别**。窗口内分叉/斑马线边缘仍可能触发，路径模式须实车校准 `junction_count`。
- `passing_junction = !route_target_ready(...) && !bar_marks_corner(...)`：非目标节点只计一次并直行。

## 4. 转弯几何：两套统一过弯机制（已移除旧版短连接、紧接角点与旧赛道特例）

| 类型 | 识别依据 | 过弯方式 |
|---|---|---|
| **主模式：局部 INS 滚动圆弧** | `corner_arc_enabled = true` | 节点确认瞬间锁存局部 INS，按本行 `arc_radius_cm`（`0` 用全局 `CORNER_ARC_RADIUS_CM = 11.5 cm`，九宫格用 `CORNER_ARC_GRID_RADIUS_CM = 9.5 cm`，非九宫格直角弯 `[25..27]` 用 `14.0 cm`）圆弧切入，内轮全程正转，陀螺仪达设定角退出并按 `extra_out` 回退下一段原点 |
| **备用：紧凑切点枢轴** | `corner_arc_enabled = false` | 确认后直走表内 `turn_approach_cm`（行值为零时用 `GRAY_FORWARD_OFFSET_CM = 17 cm`，起点 45° 倒角 `steps[0]=0.5 cm / steps[1]=3.5 cm`），再由 500 Hz 枢轴角度 PID 闭环精准转到设定角退出 |

- 旧版重车/24 cm 探头与旧赛道遗留的显式短连接特例（`short_link`）、紧接电阻角点特例（`close_corner`）、虚线行特例（`route_scenario_dashed_row`）、三极管提前量特例（`TRANSISTOR_PIVOT_APPROACH_MIN_CM`）、盲行搜口（`turn_exit_search`）、回拨（`turn_rewind`）与 `component_recovery` 均已移除。
- 滚动圆弧（局部 INS）：
  - 适用：`corner_arc_enabled=true` 的 `LEFT`/`RIGHT`/`15°~180° CUSTOM_TURN`，每步通过 `route_step_arc_radius_cm()` / `route_arc_radius_cm()` 解析单步半径 `arc_radius_cm`（`0` 用全局 `CORNER_ARC_RADIUS_CM`，`route_init()` 校验 `isfinite && >= 0` 且圆弧行 `R > WHEEL_TRACK_CM * 0.5f`；出弯段已知正长度时按转角切线长检验：`>= 2·R·tan(|target|/2) + CORNER_ARC_MIN_LEG_MARGIN_CM(4)`）；不支持时在 `arc_disabled_reason`（诊断 `route_arc_disabled_reason`）显式记录 `CORNER_ARC_DISABLED_*` 原因而非静默失效。`corner_arc_update()` 静态几何缓存键含 `c_R`，确保不同半径步骤切换即时重算切线长。
  - 几何与入弧：确认路口瞬间锁存局部 INS 状态（`arc_confirm_*`：里程/2D 轮轴位姿 + 航向，不受全局 `waypoint` 漂移影响）；`route_uses_corner_arc()` 为真时在 `begin_action()` 跳过 `turn_approaching`（`turn_approach_cm=0`），定位角点 `K` 与切线距 `L_tan = R·tan(|target|/2)`，按速度前瞻门限 `arc_roll_cm <= max(CORNER_ARC_ENTER_TOL_CM(2.0), v·CORNER_ARC_ENTRY_LEAD_S(0.045))` 切入圆弧；若 `ROUTE_BRAKING` 滑过 `E`：越过 `<= enter_tol` 时在当前轮轴重锚定 `arc_entry_override` 启动圆弧，`enter_tol < overrun <= K + enter_tol` 自动降级枢轴 (`arc_brake_fallback_pivot`)，超出 `K + enter_tol` 报 `ROUTE_FAILURE_ENTRY_SPEED`。入弧锁存 `arc_entry_lead_rad` 保证 `arc_progress_rad` 跨越 `E` 时严格单调递增不倒退。
  - 内轮不停转与收尾：圆弧轴速取本行 `turn_speed`（外偏 `arc_radius_err_cm > 0.5 cm` 时按 `v_nom / (1 + 0.12·(err - 0.5))` 适度收轴速至不低于 `0.55·v_nom` 以收紧曲率）；**无论 IMU 还是编码器模式，圆弧、`HEXAGON` 与枢轴均统一按物理转向比例 `ODOMETRY_HEADING_SCALE` 缩放曲率前馈与角速度阻尼**，并使用**零低通滞后 `yaw_rate_rad_s`**（`bar_hold` 仍用 30 ms 滤波 `turn_yaw_rate_rad_s`）；正向转向半差受 `min(max_diff_ratio·axle, nom_ff + CORNER_ARC_MAX_EXTRA_DIFF_CM_S(18.0))` 限制（默认 `R=11.5` 保持 `CORNER_ARC_MAX_DIFF_RATIO(0.86)`，当单步 `arc_r < CORNER_ARC_RADIUS_CM - 0.05` 时动态抬高至 `clamp(W/(2·arc_r·yaw_scale)+0.12, 0.86, 0.92)` 以保留小半径转向余量并确保内轮 `>= 0.08·axle > 0`）并清除减速轮负积分饱和，确保内轮全程正转不停止；圆弧末段统一调用 `route_corner_arc_settle_rad_r()`（含单步 `R` 与 `ODOMETRY_HEADING_SCALE` 缩放及 `CORNER_ARC_SETTLE_RAD=0.20` 下限）按平方根衰减前馈并激活 `decel_engaged`；备用紧凑切点枢轴改用 500 Hz **枢轴角度 PID 控制器**（`steer_pivot_pid_update()`：`KP=380 / KI=50 / KD=7.5`、`|err|<=0.25 rad` 抗饱和积分、`pivot_targets()` 在 `ROUTE_EXECUTING` 按 `b = min(0.5*outer, |corr|)` 零前冲收尾、在 `ROUTE_CLEARING` 保持 `0.5*outer` 推进并启用 `decel_engaged`），`15°~90°` 非圆弧折弯自动锚定入弯前直道居中航向防预转叠加，`ROUTE_CLEARING` 在角速度收敛（`<=1.6 rad/s`）且航向误差在 `±0.025 rad / ~1.4°` 内时才允许窄线即时衔接短倒角，欠转/超调或无线立即切回角度 PID 硬锁目标航向。
  - 16 路 KEEP 圆弧半径 ≥14 cm 时，节点确认且通过实测轮速门禁的首帧，以及已入弧未收尾期间，若转向角速度低于 `0.75 × axle / R`，半差直接取 `max_diff_ratio × axle`（当前 0.86），此时不受 `nom_ff + 18` 限制。轴速目标与正转约束不变。
  - 退出与原点补偿：由累计转角和弧长判定（九宫格入口圆弧要求 `arc_turn >= target`，其他圆弧要求 `arc_turn >= target - CORNER_ARC_EXIT_TOL_RAD(0.02)`，且弧长 `>= 0.55·R·target`）判完成进入 `ROUTE_CLEARING`；`ROUTE_CLEARING` 及切到下一段 `ROUTE_FOLLOW` 后尚未对准期间，保留有效的圆弧角点，灰度不可用时叠加局部 INS 出弯轴横偏收敛（`JUNCTION_CROSS_KP * across`），防止与白线平行偏走；`anchor_next_segment()` 回退下一段原点 `extra_out = clamp(arc_out - track/2, 0, R + 4)` 对齐枢轴段距基准；出弯对准稳定后清零 `arc_just_exited`，出弯保持不套用 `JUNCTION_EXIT_REWIND_RAD`。
  - 紧凑切点枢轴未折叠航向差：`src/line_follow.c` 枢轴误差直接使用未折叠 `target_heading - heading_rad`（不经 `fast_wrap_rad`），避免 `±180°` 发卡弯在 `±π` 边界反号误报 `ROUTE_FAILURE_WRONG_WAY`。

## 5. 全排横线保持（`bar_hold`）

- 滤波后 `line_mask == GRAY_MASK_ACTIVE`（或门禁前 ≥4 路分支）首帧锁航向+里程，暂停灰度外环 PD，按本行 `turn_approach_cm` 直走（仅非圆弧行生效）。
- `route_bar_hold_caps_speed()` 在非角点直行保持中只锁航向、不额外压速，仅角点横杠封到 `turn_speed`（已删除 `ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS` 元件特例分支）。
- 跨候选取消、非目标过口、2 cm 后 FOLLOW 都继续；斜笔画/短暂居中/多区域/无线都不提前恢复 PD；**EXECUTING 内不能新建**保持。
- 旧赛道的虚线行特例（`route_scenario_dashed_row`）与 R25 出口扩展特例已删除。

## 6. 速度、包络与入口门禁

| 量 | 值（源码 `include/motion_config.h`） |
|---|---|
| `segment_length_cm` / 长短段 | **不再对 `<= 70 cm` 段强制截断到 `60 cm/s`**，`route_cruise_speed()` 直接按表内 `cruise_speed` 执行（`route_init` 校验 `<= min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)`） |
| 弯前包络 | `base ≤ sqrt(v_entry² + 2·a_safe·d)`，末 `BRAKING_ENVELOPE_MARGIN_CM = 4` 硬压到入口速度 |
| `a_safe` | `BRAKING_SAFE_DECEL_CM_S2 = 300`（0.60 负压无反转滑行减速度保守标定值，配合 `BRAKING_DISTANCE_MARGIN_CM = 6`） |
| 弯前撤前馈减速 | 所有 `segment_length_cm > 0 && action != STOP` 行包络生效且 `fast_measured + BRAKING_DECEL_ENGAGE_LEAD_CM_S(4) >= envelope_cap`（及圆弧收尾 `in_settle` / 刚出弯超速段）时激活 `decel_engaged`：`speed_control_update_decel()` 在 `overspeed <= 0` 保持 100% 稳态前馈，在 `overspeed ∈ [0, max(3.0, 0.04·common_t)]` 连续线性撤除共模巡航前馈（保留 `diff > BRAKING_DECEL_STEER_MIN_CM_S(1.2)` 外轮差速前馈），并仅在 `overspeed > BRAKING_DECEL_INTEGRAL_CLEAR_CM_S(1.5)` 时清正向速度积分；正常驱动启用 `SPEED_STEER_PRIORITY_ENABLED=1` 转向优先（仅保留真实差模 `max(0, raw_outer - raw_inner)`，不把纵向加速饱和错扣到内轮，避免直道 240 cm/s 双轮饱和震荡） |
| 入口速度上限 / 转弯外轮 / 角点横线保持 / 滚动与环岛圆弧轴速 | 表内 `turn_speed`（≤ `WHEEL_TARGET_MAX_CM_S`）；实测轮速超限 → `ROUTE_BRAKING`（双轮 0）；非九宫格（`R != CORNER_ARC_GRID_RADIUS_CM`）且弯前不降速（`turn_speed == cruise_speed`）的滚动圆弧允许 `+max(6.0, 0.05*limit)` 速度 PID 超调容差，九宫格与减速弯严格零容差 |
| 入口 BRAKING 界限 | `2000 ms` / `24 cm` / 航向变化超限 → 转 `RECOVERING`（**不是**无线起转） |
| 出弯 CLEARING 与提速 | 非圆弧 `min(turn_speed, JUNCTION_EXIT_SPEED_CM_S = 70)`；滚动圆弧保持 `arc_exit_speed_cm_s`（`turn_speed`）。圆弧与非圆弧转弯离口后经 `post_turn_aligning` 门禁（连续 3 帧窄线居中 `\|position\|<=1.5`、航向 `<=0.06 rad`、角速度 `<=0.50 rad/s`）：未达标前按 `POST_TURN_SLOW_ACCEL_CM_S2(280)` 缓升并封顶 `95 cm/s`，达标后切 `TURN_EXIT_ACCEL_CM_S2(950)` 弹射提速 |
| 纯巡线三档速度配置（`SPEED_PROFILE=1/2/3`，`PRESET_ROUTE_ENABLED=0`） | 赛道无关物理抓地模型（`VEHICLE_MASS_KG=0.2`、`DOWNFORCE_MIN/MAX_N=1/5`、`TIRE_MU_STATIC/KINETIC=0.75/0.55`，均支持 `-D` 覆盖；全局负压硬上限 `ESC_MAX_THROTTLE=0.80f [1800 µs]`，控制层/斜坡层/驱动层三重钳位）：<br>• **`1` 稳定版 (`STABLE`，默认)**：`ESC=0` `100/80`、`ESC=1` `120/100 cm/s`，假设负压 `1.0 N`、`μ_lat=0.8·μ_k`、`ESC_CRUISE=0.60`（`1600 µs`）<br>• **`2` 快速版 (`FAST`)**：`ESC=0` `125/100`、`ESC=1` `150/120 cm/s`，假设负压 `2.0 N`、`μ_lat=μ_k`、`ESC_CRUISE=0.70`<br>• **`3` 极速版 (`EXTREME`)**：`ESC=0` `145/115`、`ESC=1` `165/140 cm/s`，假设负压 `3.5 N`、`μ_lat=0.9·μ_s`、`ESC_CRUISE=0.80` |
| 通过型节点 | 不降速、不置 `post_turn_slow`（已删除 `<3` 口行 `COMPONENT_RECOVERY_SPEED_CM_S` 降速特例） |
| 满速 / 前馈 | `VEHICLE_MAX_SPEED_CM_S = 240`（初值，待 25 mm 轮实测），`SPEED_FEEDFORWARD = 255/240` |
| 单轮天花板 | `WHEEL_TARGET_MAX_CM_S = 500`（`route_init()` 额外校验 `cruise_speed <= min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)`） |

- 目标不是实测。降目标不等于已降速；堵转/反向/速度 PID 保护照旧。
- `TURN_APPROACH_SLOWDOWN_ENABLED=1` 时短段转弯从 START 起就限到入口上限；通过型节点不爬行。
- `TRACKING_SPEED_LEAD_CM_S=45`、`TARGET_RISE_CM_S2=950`、`BRAKING_TARGET_JERK_CM_S3=12000`、`STARTUP_RAMP_TIME_S=0.30`：正常 `TRACKING` 与 `GAP_HOLD` 时共同外轮目标最多领先较快实测轮 45 cm/s，这些限幅沿用原 0.60 负压标定，低负压及关扇需实测复核；外环二次项速度增益按实测车速缩放。
- 反向制动默认关闭（`MOTOR_REVERSE_BRAKE_ENABLED=0`、`BRAKING_REVERSE_HARDWARE_CONFIRMED=0`），
  `REVERSE_BRAKE_MIN_CRUISE_CM_S=200` 只对快速组生效。`motor_stop()` 是 STBY 待机，不是短刹；不要混称。

## 7. 丢线、异常与有界恢复

表中前三项是开启 `AUTO_STOP_ENABLED=1` 和 `LOST_LINE_STOP_ENABLED=1` 时的停车门槛。

| 场景 | 界限 |
|---|---|
| 普通 FOLLOW / 未确认候选 | `400 ms / 15 cm`（`INTERFERENCE_MAX_DISTANCE_CM = 15.0f`）→ `LINE_STOP_LOST` |
| 纯巡线单边脱线急弯搜索 | `1200 ms / 40 cm / 3.3 rad`（`PURE_CORNER_SEARCH_*`，`PRESET_ROUTE_ENABLED=0`，半径 `9.5 → 6.0 cm` 渐进收紧） |
| 位姿模式直行（`pose_mode`） / `bar_hold` 期间（路径已接管的惯导段除外） | `2000 ms / 30 cm`（`POSE_BOUNDED_LOSS_MS/CM`）；**`line_mask==0` 无条件 arm**，不以位姿横偏为前提 |
| 灰度硬件总线故障 | 连续 `GRAY_BUS_FAULT_CONFIRM_FRAMES = 3` 帧且 `>= GRAY_BUS_FAULT_TIMEOUT_MS(200 ms)` 或超失线距离 → `LINE_STOP_FAULT` |
| 普通 EXECUTING/CLEARING | 由阶段时距接管（不是立即停车）；转 `RECOVERING` |
| 图形单次恢复 | `12 cm / 1200 ms` / 每次动作一次，超限回原控制（不再直接 `EXIT_RECAPTURE`） |
| `RECOVERING` | 从最后连续 3 帧可靠窄线起算 `1200 ms / 12 cm`；持续有线会刷新；`NAVIGATION_RECOVERY_SPEED_CM_S`(16) 上限 |
| 离口去重 | `1500 ms / 20 cm` 总边界（`JUNCTION_CLEAR_TIMEOUT_MS` / `JUNCTION_CLEAR_MAX_CM`） |
| 动作超时 | 90° = 3000 ms，自定义角按比例；`STRAIGHT` 4500 ms（`JUNCTION_STRAIGHT_TIMEOUT_MS`） |

- 虚线第 25～27 步在位姿有效且已建立离口原点（`dash_ins_armed`）时，FOLLOW 和 CANDIDATE 由路径窗口接管，灰度失线超过 30 cm 或 2 s 不再单独触发 `LINE_STOP_LOST`。无线时维持航向，不刷新可靠位置。未授权直行、灰度总线故障、动作超窗和硬件保护保持原规则。
- 普通 LEFT/RIGHT/STRAIGHT/CUSTOM_TURN 的 EXECUTING/CLEARING **不因灰度失线直接停车**；
  到角无线不自动成功、不更新位置 PID、不豁免角度与出口证据。
- 位姿模式 FOLLOW 的分工：**灰度位置 PID 控向**，IMU 提供内环角速度反馈；
  只有灰度不可用（无线/宽线/多区域/图形）才按位姿保持 + 横偏回线。
  `gray_plausible()` 只看形状：单区域窄线一律可信，位姿只否决宽线/多区域/图形/无线。
  `JUNCTION_POSE_GRAY_SPREAD`、`POSE_GRAY_TRIM` 已停用（保留常量只为与仿真器同名）。
- 位姿交棒：`ROUTE_WAYPOINT_EXIT_CM = 14`、`ROUTE_WAYPOINT_EXIT_ANGLE_RAD = 0.12`；
  非 90° `CUSTOM_TURN` 不给这 0.12 rad 余量（必须转到设定角，出口无线也允许）；
  位姿离口 `ROUTE_CLEAR_POSE_CM = 2`，过口后要保留真实中心走廊（3 帧 / 20 ms / 0.3 cm）。
- 当前 PlatformIO 固件设置 `AUTO_STOP_ENABLED=0`。**仅末圈第 32 步冲刺段独立启用全丢线停车**。总线健康且滤波后目标掩码为零（`GRAY_NONE`），连续至少 3 帧且从首帧前进至少 5 cm 才锁停。第 31 步的无线不累计，横杠、残留目标线、总线故障或采样中断会重置确认。已捕线且首个无线帧已过终点门禁时按完赛停车，否则按 `LINE_STOP_LOST` 停车，不发完赛回调。普通丢线、三角形出口和路径恢复超限继续捕线，A/B 赛道八字捕线超限后转入回程直线。路径失败、普通 STOP 行完赛、控制输入或速度环计算故障取消停车锁存，有效反馈恢复后转为 24 cm/s 低速接管。无有效观测的控制周期撤输出。灰度总线故障仍屏蔽旧读数，时序和俯仰仍记录，反向反馈取速度绝对值进入速度环。堵转锁停、外部 STOP、初始化失败和 CPU/看门狗失效的硬件停转独立生效。
- 明确 START 才启动，`STOPPED` 不自动恢复；`ROUTE_AUTO_RESUME_ENABLED` 保留但始终拒绝。
- **方框内发车直行捕线**（比赛规则禁止压线发车）：START 仅校验故障锁存、标定、路径表与灰度总线健康（`gray_bus_healthy`），**不再要求发车时已压在线上**。若发车瞬间未见连续 `LINE_CONFIRM_SAMPLES` 帧可靠窄线，则立即进入 `start_line_seeking`（`LINE_GAP_HOLD`）保持初始发车姿态直行（速度上限 `START_LINE_SEEK_SPEED_CM_S`，启用丢线停车时上限为 `START_LINE_SEEK_TIMEOUT_MS = 3000 ms` / `START_LINE_SEEK_MAX_CM = 80 cm`）；期间里程与位姿坐标保持 `0` 且不推进路径，方框内无白线与方框边缘全白（`GRAY_MASK_ACTIVE`）均不作为歧义处理、不触发 `bar_hold`/路口计数；捕到连续 3 帧可靠窄线后方才归零路径原点、开始计距并切入 `LINE_TRACKING`（诊断 `g_diagnostics.start_line_seeking`）。
- 启用自动停车时，编码器计数跳变、确认反向、速度 PID、输入非法、控制时序和俯仰可锁存停车。
  此模式下反向反馈用左右独立确认（50 ms 或 0.1 cm；-5 cm/s 立即锁存），确认期间只撤输出不进入 STOPPED。

## 8. IMU（MPU6050）

- `MPU6050_ENABLED=1`：优先 IMU 航向；**陀螺仪硬件配置为 `±2000 °/s`（`MPU6050_GYRO_CONFIG_2000DPS = 0x18U`，16.4 LSB/(°/s)）+ DLPF `MPU6050_DLPF_CFG = 2U`（`98 Hz` 带宽、1 kHz 输出）**，同时**软件合法角速度上界 `MPU6050_MAX_YAW_RATE_RAD_S = 34.0f`（~1948 °/s）**，修复旧 `12.0 rad/s`（`687 °/s`）在 200 g 负压车过急弯时误判 `FAULT_DATA` 永久降级的隐患。
- **运行期采样分 `OK/STALE/FAULT_I2C/FAULT_DATA`**（`Mpu6050Sample` / `HeadingSample`）：
  - `STALE`（1 kHz 传感器与 500 Hz 控制的正常相位竞争）= 保持上一帧航向与角速度 `imu->gyro_z_rate_rad_s`，**不降级**；
    连续 `MPU6050_STALE_TIMEOUT_MS=100` 无新样本才升级为停摆。
  - I²C 失败先在本周期有界重试 `MPU6050_RUNTIME_READ_RETRIES=1`（只在故障链第一帧），
    仍失败须连续 `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级（`HEADING_FALLBACK_I2C`）。
  - 数据非法（NaN / `> 34.0 rad/s` / ±32767 满幅 / 俯仰保护）= **当帧**降级（`HEADING_FALLBACK_DATA`），`gyro_z_rate_rad_s` 清零。
  - 降级后本次上电不自动跳回；`START` 不清除降级；复位才重新初始化。
- **运行期每周期只发一次 I²C 事务**：`0x3A` 起 15 字节 burst（`burst[0]`=状态，`burst[1..14]`=三轴加速度+温度+三轴陀螺，400 kHz I²C1 约 405 µs），
  `MPU6050_I2C_TIMEOUT_MS=2`。初始化路径（`0x3A` 状态、`0x43` 六字节三轴陀螺、重力基线）在待机下执行。
- 初始化失败不阻塞 START；`imu_init_failure_stage` 保留证据（0 成功、1 I²C 初始化、2 探测、
  3 配置、4 新样本、6 回读、7 校准质量、8 释放、9 总线恢复电平）。
- 俯仰保护 `MPU6050_PITCH_STOP_ENABLED=1`：`|pitch| > 40°` 连续 50 ms 置俯仰锁存，开启自动停车时进入 `LINE_STOP_TILT`；
  `0.70g~1.30g` 之外的采样不计时。已锁存的俯仰停车不因降级自动解除。
- 编码器降级航向 `turn = (Δl − Δr)/WHEEL_TRACK_CM × ODOMETRY_HEADING_SCALE(0.748)`；
  标定步骤：读 `handoff_turn_rad` + 量车体实际角 → `新系数 = 当前系数 × A/(handoff×180/π)`。
  同一条 90° 行 IMU 与编码器分支的交棒角应差 ≤4°。
- **轴映射与 3D 防拿起**：`MPU6050_YAW_AXIS`（`0=X / 1=Y / 2=Z`，实车竖装默认 `0=X`）与 `MPU6050_FWD_AXIS`（竖装默认 `2=Z`），`g_diagnostics.imu_gyro_raw[0..2]` 暴露原始三轴便于核对；`tilt_guard_set_baseline()` 在启动静止时锁存 3D 重力单位基线，平装/倒装/竖装全自动防拿起。
- 运行期自恢复未启用，已清理旧残留宏与未实现声明。

## 9. PC13 状态灯

- 上电/复位先写**灭灯电平**再切输出，避免初始化闪一下。
- 判定 `gyro_ok = imu.ready && heading_source == HEADING_IMU`：常亮 = 仍用 IMU；闪烁（250 ms 亮/灭）= 陀螺仪异常。
- **每秒复查一次**；SysTick 只做 1 ms 计数 + 置标志，判定与闪烁相位在控制循环 `status_led_update()` 非阻塞推进。
  **中断里不读 I²C、不驱动 GPIO**（会吃掉 2 ms 控制预算）。
- 不逐帧看 `imu_valid`/`STALE`，否则正常相位竞争会让灯乱闪。`MPU6050_ENABLED=0` 时灯保持熄灭。
- 极性 `STATUS_LED_ACTIVE_LOW=1`（低电平点亮）；若实物相反，把该宏设 0 后重编译，不要改初始化流程。

## 10. 控制周期、编译标志与计时保护

- 固定 **2 ms（500 Hz）**（`CONTROL_PERIOD_MS = 2U`），灰度 `SENSOR_FILTER_SAMPLES = 3U`（2-of-3 多数表决抗单帧毛刺同时不削窄斜线分支），外环/内环/速度环均用实际 `dt`；单次间隔 > `CONTROL_MAX_INTERVAL_MS`(6 ms) → 锁存停车。（注：64 MHz 无 FPU 下实测满负荷 `LINE_TRACKING` 周期耗时约 `1.2~1.56 ms`，故控制周期从 `1 ms` 调回 `2 ms`，预算对应 `2000 µs`。）
- 计算耗时用 DWT（1/64 µs）写入 `task_duration_us`：单周期预算 `2000 µs`（**单周期 ≥2 ms 只记录**；
  连续 2 周期超 `2000 µs` 或单次 `>= 4000 µs` 才报告时序异常，开启自动停车时锁存 `LINE_STOP_FAULT`，仅在受控行驶时 arm；tolerates 单帧 2 ms I²C 重试超时）。
  触发值写 `task_timing_fault_us`，IDLE/STOPPED 只留峰值 `task_overrun_peak_us`。
- `platformio.ini` **禁止开启 `-flto`**：GCC 7.2.1 下 `-flto` 会导致 `src/stm32f1xx_it.c` 中的 `SysTick_Handler` / `HardFault_Handler` 被汇编启动文件的 `.weak Default_Handler` 覆盖而死锁；交叉构建后可用 `arm-none-eabi-nm` 复核 `SysTick_Handler` 地址独立于 `Default_Handler`。
- 无刷负压风扇（`src/esc.c`）使用 `PA15 / TIM2_CH1`（`TIM2_PARTIAL_1` + `SWJ_NOJTAG` 保留 SWD `PA13/PA14`，`PB11` 释放不再占用），上电先拉低 `PA15` 再输出 `1000 µs` 解锁，IMU 校准期间停转，当前 `ESC_ENABLED=1`。设为 `0` 时保持零油门并跳过预增压。无线 START 直接进入预增压，实体按键先倒计时 5 s。启扇时预增压 1 s 至 10%，起步后按 0.60/s 继续调到行驶目标。直道/刹车/圆弧及纯巡线高偏角/高角速度（`>= 2.5 rad/s`）动态协同，停车立即归零。
  **不要放宽计时保护**：若超预算，先看 `imu_retry_count/imu_fault_count` 与 `task_overrun_peak_us`。
- 当前 PlatformIO 固件设置 `BLACKBOX_LOG_ENABLED=0`，关闭黑匣子记录以满足启扇配置的 64 KiB Flash 限制。头文件默认仍为 `1`，主机聚合回归使用头文件默认值。
- IWDG 只作卡死复位退路；不要在运行中冻结看门狗后宣称“暂停会安全停车”。

## 11. 路径表与预设路径状态

- **`PRESET_ROUTE_ENABLED` 默认 `1`**（启扇时直道 20%（1200 µs），入口制动、临近角点、重刹预增压和转弯 30%（1300 µs），末段冲刺回正后关闭）：已内置 **2026 决赛正式赛道**（`840 × 280 cm` 场地，上下对称 A/B 双赛道 × `138`/`349`/`248`/`468` 四种 45° 菱形 3×3 九宫格走法，每方案 33 行；起点倒角 `[0]` 关扇 65、启扇 75 cm/s，`[1]` 100 cm/s；第 2 行采用 `ROUTE_STRAIGHT_GAP`（关扇 200、启扇 240 cm/s） 直接高速直冲跨过 U 型阶梯顶边 `60 cm` 无白线缺口；三角形 `[3..5]` 走局部惯导双圆弧，直线轴速目标关扇 71、启扇 90 cm/s，弧内峰值目标关扇 99.4、启扇 126 cm/s；入/出九宫格 `[6]` 关扇 94、启扇 100 cm/s、`[23]` 80 cm/s；格内 `[7..22]` 16 行采用 `ROUTE_ARC_{LEFT,RIGHT}_R` `R = CORNER_ARC_GRID_RADIUS_CM = 9.5 cm`、关扇 67、启扇 92 cm/s；非九宫格直角弯 [24] 关扇 80、启扇 90 cm/s，[25..27] 采用 ROUTE_INS_*_KEEP_R，半径 14 cm，关扇 73/80/80、启扇 105/110/105 cm/s；右侧八字 [28..31] 入口授权后用惯导过枢轴和三弧，两侧回程均先捕线再冲刺，末段 [32] 用 ROUTE_STOP_SPRINT 回正后关闭负压，240 cm/s 冲线）；仍可通过 `-DPRESET_ROUTE_ENABLED=0` 切回纯高速巡线。

A138、A349、A248、A468、B138、B349、B248、B468 共用第 0～5 步和第 24～32 步，转向按 A/B 镜像。第 6～23 步按方案选择九宫格入口、格内路径和出口。起点两次倒角后的跨 U 提速、锐角提前入弧与回正、八字提前入环与长直线捕线均适用于八套方案。每次编译仍由 `ROUTE_TRACK_SIDE` 和 `ROUTE_GRID_MODE` 选定一条路线。

起点连续两个同向 45° 倒角。首弯入口轮速上限和枢轴外轮目标用 `START_CHAMFER_SPEED_CM_S`（关扇 65、启扇 75 cm/s），减少内轮减速、车身偏航尚未跟上时的前冲。第二弯保持 100 cm/s。两步接近距离分别为 0.5 cm 和关扇 2.5、启扇 3.5 cm。首圈位姿模式下，首弯确认航向若向反侧偏离发车方向不超过 0.12 rad，用发车局部零航向作为转角基准。首弯到角后若已前进 0.4 cm 且同侧窄线偏差达到 4.5，可提前结束离口。该帧不算第二弯证据，第二弯仍需门禁后的同侧灰度多帧与位移确认，并检查实测轮速。全程无线不启动第二弯。

两个 45° 均完成后，第 2 步跨 U 直行按轴速加减转向半差。轴速上升斜率提高 50%，关扇为 825 cm/s²，启扇为 1425 cm/s²。目标上限仍为关扇 200、启扇 240 cm/s。航向保持输入的角误差关扇放大到 3 倍、启扇为 2 倍。

16 路跨 U 进入三角形前，除原有单区窄线外，累计见到至少 3 帧无线且从入口走满 50 cm 后，连续 3 帧相同的双区窄带（连续四路中仅内部一路缺失，触及 S6～S9）也可确定捕线原点。换掩码重新计帧，仅用于这次离口。

三角形第 3 步 `ROUTE_LINE_ARC` 从 U 后捕线点计距，门禁 73 cm 含 23 cm 前瞻。16 路下 50 cm 后 3 帧相邻重叠窄线且位移 ≥0.10 cm 锁航向，仍检查双轮速度。允许 2～5 路单区、|位置|≤3.5 或触及中心的 3/4 单路缺口。屏蔽 S9 时，仅 S8 亮的有效单区也可接管，须连续至少 3 帧且从首帧前进至少 1 cm。该单路不用于 X 校正或弧前灰度纠偏。16 路首弧接管后至起弧前，航向半差增益为 58，距当前 X 估计点超过 10 cm 的单区 2～5 路实线按基准航向加 0.08 rad × position 逐帧纠偏，X 前同步更新来线掩码。其余帧恢复基准，不累加、不改弧向。X 初始里程为跨 U 入口加 144.4 cm。16 路关扇时若入口到捕线不足 62 cm，按差值的 1.5 倍提前，最多 5 cm。±7 cm 内同侧新分支连续 4 帧且位移 ≥0.15 cm 可校正一次，未识别按原预计点继续。从预计或校正后的 X 起，关扇再走 37.5 cm、启扇再走 39.5 cm 进入 240° 弧，半径分别为 15.2、14.9 cm。第 4 步关扇直行 24 cm、启扇 22.5 cm 再转 120°，半径 14.43 cm，A 左 B 右。两弧均按关扇 68、启扇 90 cm/s 入弧，进度达到关扇 75%、启扇 55% 后按 350、260 cm/s² 提升至原表速的 1.4 倍。入口轮速门禁、弧间直线和捕线仍用表速。航向增益关扇 20、启扇 26，半差变化率上限分别为 220、600 cm/s²，常规角速度阻尼分别为 5、7，剩余转角分别到 0.65、0.90 rad 时收尾。入口未确认直线超过 73 cm 或达到 2 s、弧间滑过门限 10 cm、单弧超过接近距加名义弧长加 30 cm 或 3 s，以 `ROUTE_FAILURE_WINDOW` 停车。DAP 可读 `follow.route.triangle_x_cm`、`triangle_x_corrected`、`node_mask_by_cm`（64～112 cm 逐厘米按位或）。第 5 步 `ROUTE_INS_EXIT` 从末弧完成点计距，回正至少 18 cm 后，航向误差 ≤0.12 rad 且连续 3 帧无分支单区窄线（16 路为 2～6 路）才重锚第 6 步 100 cm 段距。16 路启用 S9 屏蔽时，第 5 步也接受仅 S8 或仅 S10 的窄线，切换到无重叠的单路时重新计帧，仍须满足前述距离、航向和 3 帧门槛。未捕线的边界为 30 cm / 2 s。灰度总线保护不变。

锐角和八字出口的惯导横偏修正限于半轮距（`WHEEL_TRACK_CM / 2`，当前 6 cm）。目标为轮轴中心对准白线。该限幅约束控制输入，实车仍会受惯性和侧滑影响。

锐角首弧起转时，沿首弧外法向平移 27.4 cm 建立出口直线参考点。第 5 步借助陀螺航向差和探头前置距离，将单区 1～4 路有效窄线的偏位换算到轮轴。没有可用窄线时按局部惯导投影。出口前 22 cm 内横偏超过 3 cm 才按 0.075 rad/cm 修正目标航向，最大 0.45 rad，随后保持出口切向。航向增益 140、角速度阻尼 3，原捕线和失线门槛保留。

九宫格入口为 `INS_EXIT` 后的 45° `CUSTOM_TURN` 圆弧。16 路下补识别分离的 Y 形双臂，须探头到位（第 6 步段距 ≥83 cm）、最近 8 cm 且 250 ms 内有中心来线、双区左右外侧各 ≥3 路，仍需 2 帧、0.05 cm 和实测入口轮速门禁。已分离到两侧的双臂补偿确认延迟 2.5 cm。确认航向在近期居中航向 ±0.06 rad 内时锚定后者。入口圆弧用同向角速度前瞻 50 ms 收差速，最多抵扣余角的 85%，完成判据只用实测。16 路位姿下，入口和格内圆弧从到角帧到离口结束可交接下一格或出口 45° 弯。要求下一行过段距门禁、采样相邻、目标侧外区 ≥3 路，单区 ≥6 路或多区 ≥8 路含中心且双侧外区各 ≥3 路。当前帧交下一行重新分型，仍需后续帧、位移和实测轮速，双格中间口不能提前转。格内和出口确认来向相对上一弯目标出口轴误差 ≤0.25 rad 时沿用该轴，超限按原确认基准。制动偏转检查用修正前确认航向。入口及 9.5 cm 格内圆弧在 CLEARING 窄线跟踪时半差不超过最终外轮目标的 35%。启用黑匣子时 `follow.turn_exit[0..23]` 保留到九宫格出口，接受 START 清零，`g_diagnostics.turn_exit[0..1]` 仍只复制发车两弯。

仅 B468 第 19 步 `G(3,1)`（16 路位姿）在原门禁后也接受触及 S0 和中心、左半排至少六路的双区横臂。左外六路独亮起候选后，下一帧中间缺一路可续证。仍要求相邻采样、位移和实测轮速。段距超过 34 cm 未确认则按窗口故障停车，禁止借用下一个角点。

第 25～27 步以相隔至少 30 cm 的两个单区实线点估计直边航向，测得切向与当前航向相差小于 0.20 rad 时，优先使用该切向。第 28 步入口有同样的有效测量时，以实线观测点为投影零点，避免把确认瞬间的车轴横偏带进八字。

16 路第 28 步保留原制动包络和 47 cm 段距门禁。段距不足 57 cm 时，任何形状都不积累 U0 候选。到达后仍需连续灰度证据和实测轮速放行。150° 分叉拒绝不足 5 路的多区窄带作为普通路口。段距门禁通过、探头到位且见过来线后，若两区或三区之间补单路缺口后仍分离，转向侧外六路至少两路亮，可按分叉证据连续确认。单独的 `0x0580` 或镜像 `0x01A0` 不能授权。第 25～27 步守线或第 28 步双区来线进入失线保持时，若处于 FOLLOW 且中心四路仅 S7 或 S8 亮，向亮点一侧相对出口轴修正 0.10 rad，不刷新可靠位置或失线预算。

第 28 步 U0 授权后，关扇直走 6 cm、启扇直走 7 cm 再起转，让八字整体向起点提前 5 cm。回程方向相反，为保持原终点位置，第 32 步段长同步缩短至 675 cm，16 路扣除 23 cm 前瞻后在 652 cm 开窗。全丢线确认仍需至少 3 帧且前进 5 cm。

16 路位姿模式第 28 步 U0 通过段距与灰度授权后锁定入口横轴。制动、150° 枢轴、三段圆弧及弧间直线由惯导控制，保留总线保护、入口实测轮速和阶段时距检查。第 30 步到角时计算 `L = return_lead_cm`，径向外扩量乘关扇 1.25、启扇 0.8，限于 0～7 cm。第 31 步关扇仍至少走 9 cm、投影达到 `152.5 − L` cm 进入 R30。关扇兜底为投影不足 140 cm 时 `36 − 2.25L` cm、其余 `36 − 4.5L` cm，下限 14.3 cm。

启扇下环到角时计算法向余距 `D = 150 − L − 当前投影`，锁存 `c = return_cut_cm = max(0, min(6, 3 × (L − 4.5), 16 − D))`。第 31 步最短直行 `9 − c` cm，投影达到 `150 − L − 1.3c` cm 进入半径 `30 − 2c` cm 的 60° 弧，36 cm 兜底。A 右 B 左。三弧轴速目标 150 cm/s、角速度反馈增益 12，前瞻余角 0.22 rad 收尾。仅收紧末弧时半差变化率上限从 900 提至 1500 cm/s²，前瞻从 24 增至 48 ms。PlatformIO 设 `LEGACY_INS_PUSH_ENABLED=0` 省去八套表均未用到的旧 `CUSTOM_TURN` 直冲，头文件默认仍为 1。

八字末弧以距入口轴 168.884 cm 的长直线为目标。`return_cross_cm = 当前投影 − 168.884 + 2c`，关扇 `c=0`。此为补偿后的估计横偏。余角 θ 小于 0.6 rad 时，按 `当前横偏 + R·θ²/2` 估算切点横偏。预计向外越线时沿末弧转向每厘米追加 0.04 rad 修正，最多 0.24 rad。

- 离弧 1 cm 起，按探头前置距离、航向差和质心估计所见白线位置。仅接受参考轴内侧 11 cm 至外侧 `8 + c` cm 内、航向差 ≤0.40 rad 的无分支窄线。离弧 20 cm 后，若轮轴估计横偏 ≤7 cm，内侧外六路窄线可放宽至内侧 16 cm。相邻帧重叠后，短时失线最多沿用 8 cm / 80 ms，保持帧不计入交接。
- `c ≥ 3 cm` 且离弧扫描掩码始终为空时，搜线航向增益用 170，离弧超过 9 cm 仍全空则反向搜线。实际偏向无法靠无线判定，需现场复核。
- 正常有线时按质心修正 0.085 rad/权重。无线时按惯导修正 0.055 rad/cm，限于半轮距。离弧至少 2 cm、尚未见相邻帧重叠的有效窄线且总线健康、当前全空时才向内搜线。转向修正上限 0.34 rad，航向增益 95、角速度阻尼 6。搜线时离弧 20 cm 后内侧范围可达 22 cm。
- 离弧至少 12 cm、连续 3 帧实测窄线居中且航向达标，才正常交给第 32 步巡线冲刺。航向误差上限关扇 0.075 rad，启扇 0.12 rad（屏蔽 S9 时 0.10 rad）。冲刺上限仍为 240 cm/s。
- 第 31 步离弧后以 56 cm / 1500 ms 为界。开启丢线停车时无线限 32 cm。向内搜线后确认相邻帧重叠且仍可见（含短时保持）时，回正距离上限为 100 cm。关闭丢线停车时，超限仍交给回程直线寻线，居中对准后才提速。

停车后可读 `follow.route` 的 `ins_trigger_progress_cm`（触发段距）、`return_pos`（起弧触发时入口法向投影）、`return_lead_cm`（外扩提前量）、`return_cross_cm`（A/B 末弧回程捕线最后一帧的横偏）、`return_scan_mask`（离弧至少 1 cm 后采到的目标线掩码按位或）、`ins_trigger_mask`（只记录）、`ins_trigger_by_distance`（纯惯导触发后为真）。`ins_mask_by_cm[i]` 记录末弧起转前段距 [i, i+1) cm 内滤波目标线掩码的按位或，仅供诊断。零值也可能表示该区间未采样。下次 START 清零。
- **二轴编译期选择（`include/motion_config.h`）与统一方案号 `ROUTE_SCHEME_SELECT (0..8)`**：
  - `ROUTE_TRACK_SIDE`：`ROUTE_TRACK_A (0)`（当前默认，上赛道，起点 `(51.8128, 158.2066)` 朝北 `-π/2`）/ `ROUTE_TRACK_B (1)`（上下对称，起点 `(51.8128, 121.7934)` 朝南 `+π/2`，全路线左右与转角严格镜像）。
  - `ROUTE_GRID_MODE`：`138`（当前默认）/ `349` / `248` / `468`（45° 3×3 九宫格必经格组合）。
  - 未显式传 `-DROUTE_SCHEME_SELECT=N` 时自动映射：`0` 纯巡线占位、`1..3` = 赛道 A `138/349/248`、`4..6` = 赛道 B `138/349/248`、`7/8` = A/B `468`。从起点看 A 对应 468 左图，B 对应右图，第 8 步合并箭头 2、3 直穿 `G(1,1)`。按方案号判断赛道使用 `ROUTE_SCHEME_IS_B`。外部网页解析器尚未支持三角形新宏，联仿直接使用固件 C 路径表。
- `src/route_table.c` 字段顺序（9 列，新增末尾 `arc_radius_cm`，0 表示默认 `CORNER_ARC_RADIUS_CM`）：
  ```c
  {segment_length_cm, junction_count, action, cruise_speed, turn_speed,
   angle_deg, corner_arc_enabled, turn_approach_cm, arc_radius_cm}
  ```
  - 便捷构造宏（`include/route.h`）：`ROUTE_FORK_LEFT/RIGHT`、`ROUTE_ARC_LEFT/RIGHT`、`ROUTE_ARC_LEFT_R/RIGHT_R`、`ROUTE_ARC_LEFT_KEEP/RIGHT_KEEP`、`ROUTE_ARC_LEFT_KEEP_R/RIGHT_KEEP_R`、`ROUTE_PIVOT_LEFT/RIGHT`、`ROUTE_STRAIGHT`、`ROUTE_STRAIGHT_GAP`、`ROUTE_STOP`、`ROUTE_STOP_SPRINT`、`ROUTE_CUSTOM_TURN`、`ROUTE_HEXAGON`、`ROUTE_HEXAGON_R`、`ROUTE_LINE_ARC`、`ROUTE_INS_EXIT`。
  - **低角度缓弯不建项**：直接将缓弯与斜向行驶的弧长并入本段 `segment_length_cm`，由外环二次项 PD + 500 Hz LADRC/PID 内环连续高速巡线自然通过。
  - **分叉选边高速巡线（`FORK_LEFT` / `FORK_RIGHT`）**：到达段距门禁后自动启用 `gray_select_fork_position()`（双区域 Y 型分叉选最左/最右分支，单区域 `>=3` 路合流加宽带取最左/最右 2 路质心），不触发 `ROUTE_BRAKING` 急停、不做陀螺仪定点转向，越过 `FORK_PASS_MIN_CM`（4 cm）并连续 3 帧回到干净窄线即切换下一段。
  - **取消段内全局直线航点绑定**：删除 `waypoint_x_cm/y_cm` 全局直线链与 `pose_cross_cm`/`pose_seg_heading_rad` 强绑；段内巡航与弯前减速包络统一按编码器 **1D 弧长里程**执行，干扰保持用 **20 ms 历史陀螺航向**；大角度急弯（`LEFT`/`RIGHT`/`CUSTOM_TURN`/`HEXAGON`）保留**局部 INS 相对位姿**，在节点确认瞬间从当前斜向到达航向动态锚定圆弧/枢轴。
  - `angle_deg`：`CUSTOM_TURN`/`HEXAGON` 右正左负，`HEXAGON` 取绝对值 60~720 且不得取模；`FORK_*` 禁止开启 `corner_arc_enabled`。
  - `segment_length_cm`：START/上次动作完成点 → 目标灰度触发点的**沿线弧长总距**，中间节点不重建；`0` 表示仅按计数授权。
  - 末项必须 `STOP`，中途不得 `STOP`；`turn_speed ≤ cruise_speed ≤ min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)`；`ROUTE_REPEAT_COUNT` 默认 `1U`（单圈于 `STOP` 停机），且 `route_init()` 拒绝“仅 1 项 `STOP` 且 `repeat_count == 0U`”。
- 表行上限 `ROUTE_MAX_STEPS = 64`，超限在 `route_init` 直接判 `ROUTE_FAILED/INVALID`。
- **HEXAGON 通用 INS 圆弧绕环**：
  有节点要求的行先确认节点。纯 INS 行按段距触发。检查实测轮速后，在 `HEXAGON_ENTERING` 按本行 `turn_approach_cm`（0 时纯 INS 行直接入弧，通用环岛默认 `HEXAGON_ARC_APPROACH_CM`）直行到切点；`ENTERING→FOLLOWING` 用当前轮轴位姿与计划航向 `hbase` 动态锚定圆心（不依赖固定地图坐标），按 `turn_speed`（三角形两弧按 §11 分段提速）执行表内半径（默认 `HEXAGON_ARC_RADIUS_CM`）的顺/逆时针圆弧至满足转角/弧长/圆心角条件，交棒 `ROUTE_CLEARING`。

## 12. 更换赛道移植清单

| 位置 | 常量/字段 | 漏改后果 |
|---|---|---|
| `motion_config.h` | `PRESET_ROUTE_ENABLED` / `ROUTE_TRACK_SIDE` / `ROUTE_GRID_MODE` / `ROUTE_SCHEME_SELECT` | 默认 `PRESET_ROUTE_ENABLED=1`、`ROUTE_TRACK_SIDE=0(A)`、`ROUTE_GRID_MODE=138`（方案 1）；设 `PRESET_ROUTE_ENABLED=0` 切回纯巡线 |
| `motion_config.h` | `ROUTE_START_X_CM/Y_CM/HEADING_RAD` | 按 `ROUTE_SCHEME_SELECT` 自动切赛道 A `(51.8128, 158.2066, -π/2)` / 赛道 B `(51.8128, 121.7934, +π/2)`，支持 `-D` 覆盖 |
| 同上 | `HEXAGON_ARC_RADIUS_CM`、`HEXAGON_ARC_APPROACH_CM` | 环岛圆弧半径/入环接近距与新赛道不符 |
| 同上 | `CORNER_ARC_RADIUS_CM` / `CORNER_ARC_GRID_RADIUS_CM` | 全局默认圆弧半径（`11.5 cm`）与九宫格单步半径（`9.5 cm`，支持表内 `arc_radius_cm` 单步覆盖） |
| 同上 | `ROUTE_MAX_STEPS` | 超限直接判表非法 |
| `route_table.c` | `junction_count` / `segment_length_cm` / `turn_approach_cm` | 转早/转晚；段距为 0 退化成“只按计数” |
| `motion_config.h` | `WHEEL_TRACK_CM`(12)、`GRAY_FORWARD_OFFSET_CM`(17)、`COUNTS_PER_WHEEL_REV`(10000)、`ODOMETRY_DISTANCE_SCALE`(1.0)、`ODOMETRY_HEADING_SCALE`(0.748) | 里程/速度/转角/枢轴中心全偏 |

## 13. 诊断与停车

- 停车快照 `g_diagnostics.stop_snapshot`：原因、阶段、灰度、计数、角度、清零前目标/实测、恢复年龄位移。
  RAM 复位即丢失；**结构体布局会随版本变，现场必须用读取时 ELF 解释**。
- `route_failure` 编号：1 非法、2 路径窗口超限、4 候选超时、5 动作/离口超时、6 过转、7 错向、8 图形恢复超限、
  9 搜口超限、10 入口制动超限、11 出口捕线超限或再次失线、12 直行离口未恢复、13 末段余量耗尽仍超速
  （旧编号 3 停用）。
- `follow.navigation_trace`：每周期 `NAVIGATION_TRACE_CAPACITY = 64` 帧（2 ms 周期 → 128 ms），含触发停车当帧并冻结；
  接受 START 才清空。窗口不含之前的历史，回放要舍弃前两帧暖机。
- 其它常用：`imu_yaw_rate_rad_s`、`outer_omega_ref_rad_s`、`ladrc_z1_rad_s`、`ladrc_z2_rad_s2`、`route_index/junctions_seen/search_pending/candidate_kind/candidate_reject`、`route_arc_disabled_reason`、`gray_bus_healthy/gray_fault_streak/gray_fault_count`、
  `turn_exit[i].line_confirmed_exit/handoff_turn_rad`、`heading_source/fallback_reason`、
  `imu_sample_state/fault_streak/ok_count/stale_count/fault_count/retry_count`、`task_duration_us`。

## 14. 验证入口

```sh
sh test/run_host_tests.sh             # 主机回归（ASan/UBSan，两极性 + 多模式 + 决赛 8 方案镜像检验，全绿通过）
sh test/run_finals_lap_tests.sh drift # 九宫格后航向漂移与中心单路遮挡，A/B 镜像
sh test/run_finals_routes_tests.sh    # 2026 决赛 8 方案表合法性、A/B 严格镜像、起点双倒角、三角形、九宫格入口、八方案全格和旁侧虚线闭环仿真、72° bend_gate 与 ±180° 枢轴回归
node test/run_triangle_friction.mjs     # 可选，加载外部模拟器底盘，八方案起点与三角形摩擦联仿
sh test/run_speed_profiles_tests.sh   # 三档速度配置与物理抓地限速回归（SPEED_PROFILE=1/2/3 × ESC=0/1）
sh test/run_deepseek_issues_tests.sh  # DeepSeek #1-#14 专项回归（pure_route=0 / preset_route=1 × invert=0/1）
pio run                               # 默认构建 PRESET_ROUTE_ENABLED=1, 赛道A·九宫格138 (SCHEME=1)
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248" pio run  # 赛道B·九宫格248 (SCHEME=6)
PLATFORMIO_BUILD_FLAGS="-DPRESET_ROUTE_ENABLED=0" pio run                    # 纯高速巡线模式
PLATFORMIO_BUILD_FLAGS="-DSTEER_INNER_MODE=2" pio run
git diff --check                      # 空白检查
```

- 默认主机聚合套件 `sh test/run_host_tests.sh` 覆盖以下检查，构建结果见 [CHANGELOG.md](CHANGELOG.md)。
  1. `run_gray_16ch_tests.sh`（16 路 GPIO & ADC 多路复用驱动 HAL 模拟 + 16 路归一化权重/滤波/分叉/曲率前馈/锐角线索/闭环巡线与圆弧路径测试，`REVERSE=0/1`、`invert=0/1`、`seam=0/1`、`route=0/1`）、`run_finals_routes_tests.sh`（2026 决赛 8 套方案及占位表校验、Track A/B 33 行严格镜像、`±72°` `bend_gate`、`±180°` 未折叠枢轴）及 `run_deepseek_issues_tests.sh`（覆盖 45° 无分叉纯弯、纯巡线锐角失线恢复、边缘非线性曲率、`segment_length<=70` 不截断、按角度圆弧腿长检验、制动超限重锚/降级枢轴、非 90° 单调 `arc_progress_rad`、平滑枢轴收敛、`HEXAGON` 统一缩放、500 Hz 零滞后阻尼、灰度总线故障保护、`STOP` 单圈停机）；
  2. `run_steer_control_tests.sh`（500 Hz 一阶 LADRC vs 高速 PID 抗 1 ms 减速带与持续打滑、二次项非线性 PD 无积分饱和、`0x00`/`0xFF`/`0x66`/`0x55` 20 ms 历史航向保持、`±2000 °/s` 高角速度不误降级）、`run_speed_profiles_tests.sh`（`SPEED_PROFILE=1/2/3 × ESC_ENABLED=0/1` 摩擦圆限速、牵引加速限幅与锐角折弯渐进收紧搜线）与 `run_lite_tests.sh`；
  3. `run_timing_guard_tests.sh`、`run_control_schedule_tests.sh`、`run_status_led_tests.sh`、`run_imu_sample_stability_tests.sh`；
  4. 通用导航/运动套件：`run_corner_arc_tests.sh`、`run_pre_turn_decel_smoothness_tests.sh`、`run_straight_gray_steer_tests.sh`、`run_encoder_heading_scale_tests.sh`、`run_pose_turn_distance_tests.sh`、`run_pose_node_authorization_tests.sh`、`run_route_capacity_tests.sh`、`run_smooth_center_branch_tests.sh`；
  5. 通用 INS 环岛 `test_hexagon.c`（`invert=0/1 × imu=0/1`）；
  6. 启动/MPU6050/TiltGuard/IMU 降级矩阵（`test_configured_start.c`、`test_start_pose_realign.c`、`test_mpu6050.c`、`test_heading_scale.c`、`test_tilt_guard.c`、`test_imu_heading.c`）；
  7. 两极性与多模式全矩阵（`test_logic.c`、`test_encoder_hal.c`、`test_motor_hal.c`、`test_line_only.c`、`test_open_loop.c`、`test_loss_stop.c`、`test_floor_seam.c`）。
- 构建后核对 Flash 余量及 `SysTick_Handler`、`HardFault_Handler` 独立于 `Default_Handler`。
- 仅 `ROUTE_NEW_ALGO_TESTS=1`（`run_turn_speed_unlock_tests.sh`）、`ROUTE_GENERATOR_CHECK=1`、`ROUTE_OLD_ENCODER_TESTS=1`、`test/run_pending_rewrite_tests.sh` 等未随 `run_host_tests.sh` 默认触发。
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
