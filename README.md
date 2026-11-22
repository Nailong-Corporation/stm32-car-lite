# STM32 八路数字灰度巡线小车

STM32F103C8T6 + TB6612FNG + 八路 GPIO 数字灰度，C / STM32Cube HAL，HSI/2 × PLL16 = 64 MHz。
唯一 PlatformIO 环境 `genericSTM32F103C8`。

当前默认方案 **1**（全元件 30 步，走虚线 + 环岛；方案 4 为 29 步不进环岛）。导航核心是一条硬约束：

> **正段距必须先达到，再由随后确认的灰度节点授权动作。** 计数先满不能放行，位姿到达计算角点也不能授权。

**当前状态：源码与交叉构建通过，主机回归在三个既有红测处中断；未烧录、未实车验证。**
历史结论与原始证据见 [`CHANGELOG.md`](CHANGELOG.md) 与 [`docs/evidence/`](docs/evidence/README.md)。
当前生效的工程规则见 [`AGENTS.md`](AGENTS.md) —— 本文件与源码冲突时以源码为准。

---

## 1. 当前状态与边界

**2026-11-18（局部惯导 INS 滚动圆弧重构：弯前降速、内轮不停转、陀螺仪达设定角退出、稳定后快速加速）**

- **局部 INS 圆弧与内轮不停转**：当 `route_uses_corner_arc()` 为真（当前方案 1 第 0/1/5 行 `corner_arc_enabled = true`，适配 `LEFT`/`RIGHT`/`15°~180° CUSTOM_TURN`）时，在节点确认瞬间锁存局部 INS 状态（`arc_confirm_*`：里程/2D 位姿 + 航向），绕过全局累积 `waypoint` 漂移与 `ROUTE_BRAKING` 滑行影响并跳过 `turn_approaching`；按速度前瞻门限 `max(CORNER_ARC_ENTER_TOL_CM, v·CORNER_ARC_ENTRY_LEAD_S)` 切入 `R = 13 cm` 圆弧，正向差速受 `min(0.78·axle, nom_ff + 10)` 限制且清除减速轮负积分饱和，确保转弯全程内轮正转不停止。
- **弯前降速、陀螺仪判角与稳定后快加速**：入弯前仍经弯前距离包络、`decel_engaged` 撤前馈与 `ROUTE_BRAKING` 实测轮速门禁降至本行 `turn_speed`；末段按角速度平方包络平滑衰减前馈、增强阻尼并撤前馈防过冲；取消提前预测角交棒，统一由陀螺仪计算累计转角达到设定角（`arc_turn >= target - CORNER_ARC_EXIT_TOL_RAD`）后进入 `ROUTE_CLEARING`，同时按 `extra_out = clamp(arc_out - track/2, 0, R + 4)` 回退下一段原点；与非圆弧转弯一致，离口经 `post_turn_aligning` 确认连续 3 帧窄线居中（`≤1.5`）、航向对齐（`≤0.05 rad`）及角速度收敛（`≤0.40 rad/s`）后，从 `50 cm/s²` 切换为 `400 cm/s²` 快速加速。

**2026-11-16（`opt/speed`：`>=3` 口长直行过元件/路口不降速 + 提速 `160 cm/s` + 弯前闭环撤前馈刹停）**

- **`>=3` 口长直行不降速与提速**：`junction_count >= ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS(3)` 的长直行行（方案 1/4/8/9）表内 `cruise_speed` 提升至 `160 cm/s`（控制与制动链路同时兼容 `190 cm/s`）。行中经过印刷元件（空心电阻、侧卧三极管等）与非目标路口/横杠时**不压低速度**：不套用 `COMPONENT_RECOVERY_SPEED_CM_S(60)` 与 `braking_slew` 重置、中段非角点 `bar_hold`（`route_bar_hold_caps_speed() == false`）只锁航向不封 `turn_speed`、非目标过口 `enter_clear` 不置 `post_turn_slow`（消除离口 2 cm 后跌至 `20 cm/s`）、退出短暂异常窗口保留速度环积分、非位姿宽线/多区域保持 `base_speed`。
- **`<3` 口行与转弯速度原样保留**：`junction_count < 3`（1 或 2）的路径行表内速度与遇元件/路口/横杠降速恢复行为完全不变；所有方案各行 `turn_speed` 未改动。
- **弯前可靠刹停**：在 `>=3` 口行进入弯前减速包络且实测轮速接近/高于包络上限（`decel_engaged`）时，`speed_control_update_decel()` 清除速度环正向积分饱和并撤去共模巡航前馈（贴近目标时保留 `0.22` 过渡前馈与 `diff > 1.2 cm/s` 的转向外轮差速前馈），利用被动滑行减速度紧跟 `115 cm/s²` 包络，确保 `160 / 190 cm/s` 在转弯路口前降到 `≤ turn_speed`。

**2026-11-15（`feat/INS-hexagon`：HEXAGON 惯导 `R = 32.5 cm` 匀速圆弧重构）**

- **圆弧控制替代六边形折线**：入环确认后直行 `HEXAGON_ARC_APPROACH_CM = 30.0 cm`（表内第 9 列）到 `V0(345,165)` 切点，
  按本行 `turn_speed` 匀速画半径 `HEXAGON_ARC_RADIUS_CM = 32.5 cm` 圆弧（方案 1/5/10 顺时针 `+360°`，
  方案 2/6 逆时针 `-360°`），圆心以入口轮轴位姿与计划切线动态锚定（吸收前序累积漂移），
  使用 INS（里程计 + IMU 航向，`HEADING_ENCODER` 降级按 `ODOMETRY_HEADING_SCALE` 匹配前馈与差速增益）。
- **灰度策略**：`HEXAGON` 期间与 `pose_mode` 离口期暂停位置 PID 并由 `route_owns_gray_loss()` 接管，
  无线（`0x00`）、全杠（`0xFF`）或分支/多区不触发丢线或歧义停车；出环下一行启用 `after_hexagon` 扩展丢线边界并放行 `>=4` 路目标确认。

**2026-11-13 最新一轮（Q4 起转再延后 3 cm）**

- **Q4 起转距离**：方案 1/4/8/9 共用 `TURN_Q4_STRAIGHT_CM = TURN_TRANSISTOR_STRAIGHT_CM + 4 = 18 cm`
  （2026-11-13 现场：15 cm 仍偏早、从正面确认三极管后转完丢线，按实测再延后 3 cm）。
  **只动这一行**：段距门禁、其它行第九列、三极管角点枢轴规则均未改。

**2026-11-12（虚线 + 三极管枢轴）**

- **虚线整行固定航向**：进入虚线的转弯确认出口后即保持出口轴；虚线行 `FOLLOW`、候选、非目标过口离口
  全部沿本行固定方向，位置 PID 冻结。短划位置、空白和位姿横偏都不改变航向。末端横杠要求
  ≥`DASHED_NODE_MIN_WHITE`(6) 路，仍须连续帧、前进位移与段距门禁；**持续空白仍停车**。
- **三极管角点（Q16/Q18/Q22）枢轴按“确认点”定位**：
  `min(corner − track/2, d_confirm + 16.85 − TRANSISTOR_PIVOT_LEAD_CM)`，累积里程只作上限。
  不要改成“统一提前几厘米”——那会让上一行的角点提前转。
- **R25 空心电阻压出口杆**：宽线 + 航向与出口轴对齐即按“出口已过”交棒。放宽的是**上限**而非基准
  （动 `capture_line_ms` 会让无符号相减溢出成“立即超时”，上一轮就是这样无效的）。
- **IMU 运行期判据**：`STALE`（1 kHz/200 Hz 相位竞争）保持上一帧航向；I²C 连续 3 帧失败才降级；
  数据非法当帧降级。每周期只发一次 15 字节 burst，最坏阻塞 4 → 2 ms。
- **PC13 状态灯**：初始化前熄灭，成功常亮、失败立即闪烁；运行期每秒复查一次陀螺仪健康。

**已知未完成 / 不要误报**

| 项 | 状态 |
|---|---|
| `run_pose_clear_anchor_tests.sh`（`controller_row6`） | 既有红测，两极性失败 |
| `run_q22_turn_origin_tests.sh` | 既有红测，4/6（夹具按旧枢轴点标定） |
| `run_hexagon_entry_tests.sh` | 既有红测 |
| 环岛（`HEXAGON`） | `feat/INS-hexagon` 已重构为 INS `R = 32.5 cm` 匀速圆弧方案（方案 1/2/5/6/10 主机回归通过；方案 4 不进环岛；实车待验证） |
| IMU 运行期自恢复 | **未实现**：头文件声明了 `mpu6050_recovery_probe()`，`src/` 无实现 |
| 反向制动 | 默认关闭（硬件未确认），`motor_stop()` 是 STBY 待机不是短刹 |
| 滚动圆弧（`corner_arc_enabled`） | 方案 1 第 0/1/5 行为 `true`（其余行与其它方案 `false`）；已重构为局部 INS 圆弧，含弯前降速、内轮正转不停转、陀螺仪达角退出、`extra_out` 原点补偿及出弯稳定后快速加速；`run_corner_arc_tests.sh` 8 组全 PASS，实车待复测 |
| 生成器 | `test/sync_new_track_routes.py` **不要运行**，会覆盖手工实车标定 |

---

## 2. 构建与验证

```sh
pio run                        # 交叉构建（唯一环境 genericSTM32F103C8）
sh test/run_host_tests.sh      # 主机回归：ASan/UBSan，两极性 + 多控制模式
git diff --check               # 空白检查
```

- 主机套件使用 C11、`-Werror`、ASan/UBSan，覆盖两极性、三种控制模式、HAL 假件、真实 IMU 驱动与故障注入。
  它**当前会在既有红测处中断**，不能宣称全绿；报告时给出中断点与已完成项。
- 本轮实测（局部 INS 滚动圆弧重构）：`pio run` SUCCESS（Flash 63680 B / RAM 11336 B）；
  `sh test/run_corner_arc_tests.sh` 8 组 ASan/UBSan 全 PASS（`invert=0/1 × imu=0/1 × pose=0/1`，覆盖不进 `turn_approaching`、`ROUTE_BRAKING` 滑行保持确认锚点、100→50 / 160→64 / 自定义 60° 圆弧全程内轮 `>0`、陀螺仪达设定角退出、出弯电阻/偏线稳定后切换 `400 cm/s²` 快加速及方案 1 跨段门禁衔接）；`test_turn_speed_unlock.c` 第 2/3/4 节（含第 4b 节滚动圆弧轮速验证）8 组全 PASS；
  `sh test/run_host_tests.sh` 依次通过 `run_timing_guard_tests.sh`、`run_control_schedule_tests.sh`、`run_corner_arc_tests.sh`、`run_status_led_tests.sh`、`run_imu_sample_stability_tests.sh` 及 `test_hexagon.c` 后，因 `13eb63e` 改动方案 1 第 1 行段长停在既有表值漂移红测 `run_ins_hexagon_tests.sh`（`test_ins_hexagon_schemes.c:369`，其后另有 `run_fast_straight_tests.sh:258`、`run_turn_speed_unlock_tests.sh:143` 等既有红测）。
- 定向脚本按改动选择（已接入聚合入口）：`run_corner_arc_tests.sh`、`run_fast_straight_tests.sh`、`run_ins_hexagon_tests.sh`、`run_turn_speed_unlock_tests.sh`、`run_dashed_hold_tests.sh`、
  `run_scheme9_q4_approach_tests.sh`、`run_r17_turn_origin_tests.sh`、`run_close_resistor_corner_tests.sh`、
  `run_transistor_corner_origin_tests.sh`、`run_q16_pivot_center_tests.sh`、`run_r25_wide_exit_tests.sh`、
  `run_transverse_bar_hold_tests.sh`、`run_passing_corner_handoff_tests.sh`、`run_bottom_right_turn_tests.sh`、
  `run_ordinary_exit_edge_tests.sh`、`run_short_link_edge_tests.sh`、`run_short_link_exit_capture_tests.sh`、
  `run_two_turn_short_link_tests.sh`、`run_pose_turn_distance_tests.sh`、`run_pose_node_authorization_tests.sh`、
  `run_pose_exit_search_tests.sh`、`run_encoder_heading_scale_tests.sh`、`run_straight_gray_steer_tests.sh`、
  `run_route_capacity_tests.sh`、`run_ring_test_start_pose_tests.sh`、`run_parallel_lines_tests.sh`、
  `run_smooth_center_branch_tests.sh`、`run_imu_sample_stability_tests.sh`、
  `run_status_led_tests.sh`、`run_timing_guard_tests.sh`。
- 未接入聚合入口（需显式开关）：`ROUTE_NEW_ALGO_TESTS=1`、`ROUTE_GENERATOR_CHECK=1`、
  `ROUTE_OLD_ENCODER_TESTS=1`、`test/run_pending_rewrite_tests.sh`。
- CI（`.github/workflows/ci.yml`）只做 `pio run` + size + 上传固件，**不跑主机回归**。

---

## 3. 工程配置

| 项目 | 当前配置 |
|---|---|
| PlatformIO 环境 / board | `genericSTM32F103C8` |
| 平台 / 框架 / 语言 | `ststm32` / `stm32cube` / C |
| 系统时钟 | 内部 HSI 8 MHz / 2 × PLL16 = 名义 64 MHz |
| APB1 / APB2 | 32 MHz / 64 MHz；TIM3 时钟名义 64 MHz |
| TIM3 PWM | PSC=0、ARR=6399，名义 10 kHz，两路 PWM1 |
| TIM1 / TIM4 编码器 | PSC=0、ARR=65535、TI12 四倍频，输入滤波 6 |
| 控制周期 | 5 ms，PID 使用实际控制间隔 `dt` |

晶振未知，因此不依赖外部 HSE；[ST 数据手册](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf)
给出 HSI 作 PLL 输入时最高 64 MHz，RC 时钟误差与实际 PWM/周期仍待测量。
机械与标定值（`include/motion_config.h`）：轮径 4.8 cm、轮距 14 cm、轮轴到灰度杆 24 cm、
1064 计数/圈、`ODOMETRY_DISTANCE_SCALE=1.0`、`ODOMETRY_HEADING_SCALE=0.748`。

---

## 4. 接线方案

分配已由用户授权选择，定义见 `include/board_config.h`。**这是设计分配，不代表已连好或已验证。**
S0→S7 从车体前进方向看由左到右。

| 功能 | STM32 引脚 | 模块 / 说明 |
|---|---|---|
| S0–S5 | PA0–PA5 | 灰度数字输出（S3/S4 为中心两侧） |
| S6 / S7 | PB0 / PB1 | 灰度数字输出（最右） |
| 左轮 PWM | PA6 / TIM3_CH1 | TB6612FNG PWMA |
| 右轮 PWM | PA7 / TIM3_CH2 | TB6612FNG PWMB |
| 左轮方向 | PB12、PB13 | AIN1、AIN2；AO1/AO2 接左电机 |
| 右轮方向 | PB14、PB15 | BIN1、BIN2；BO1/BO2 接右电机 |
| 电机使能 | PB5 | STBY，由 MCU 控制，**不要固定接高** |
| 启动 / 停止按键 | PB10 | 常开按键另一端接 GND，内部上拉 |
| 左轮编码器 A / B | PA8、PA9 | TIM1_CH1 / TIM1_CH2 |
| 右轮编码器 A / B | PB6、PB7 | TIM4_CH1 / TIM4_CH2 |
| MPU6050 SCL / SDA | PB8 / PB9 | I²C1 重映射，**上拉到 3.3 V** |
| MPU6050 VCC / GND | +3V3 / GND | 模块必须兼容 3.3 V；AD0 接 GND = 0x68 |
| 状态灯 | PC13 | 低电平点亮（`STATUS_LED_ACTIVE_LOW=1`），仅指示灯、不接负载 |
| SWD | PA13、PA14 | 保留 SWDIO / SWCLK，另接调试器 GND |
| 负压无刷电调 PWM | PA15 / TIM2_CH1 | 1103 8500KV 微型无刷电调信号（TIM2 全重映射 + `SWJ_NOJTAG`，外接 10 kΩ 下拉） |

- PA9 已给编码器，PA9/PA10 不再是可用的完整 USART1 接线对。
- 引脚极性：`MOTOR_LEFT_FORWARD_IN1_HIGH=1`、`MOTOR_RIGHT_FORWARD_IN1_HIGH=0`；
  编码器 `ENCODER_LEFT_SIGN=-1`、`ENCODER_RIGHT_SIGN=+1`（两者必须同时成立，否则速度环判反向/堵转）。
- 灰度输入为上拉、无断线检测；模块型号/电平未知时**不要把 5 V 信号直接接入灰度引脚**。
- 霍尔编码器六线：1 电机 −、2 编码器电源、3/4 A/B 相、5 GND、6 电机 +。
  插拔电机/编码器插头后**先架空手转**，确认 `g_diagnostics.left_encoder/right_encoder` 随转动变化再上电。
  （2026-10-30 实车“转一下就停”的根因就是编码器 3.3 V 线脱落。）
- 供电：电池 12 V / 1200 mAh；A10 设计 `J13 → F1 → D1 → TPS54302/L1 → VM ≈ 5.077 V → TB6612`，
  `VM → R4(0 Ω) → 核心板 +5V`。**禁止把 VM 调到 7.4 V**（会经 R4 串到核心板）。

---

## 5. MPU6050

- `MPU6050_ENABLED=1`：优先 IMU 航向；初始化失败不阻塞 START，降级到编码器轮差。
- 倒置安装（芯片 Z 正轴朝下）→ `MPU6050_YAW_SIGN=+1`；板子须水平固定，无安装矩阵补偿。
- 初始化：先读 `WHO_AM_I=0x68`，±2000°/s、约 42 Hz DLPF、1 kHz 输出；
  待机下每窗 32 样本估零偏，最多 5 窗（名义 0.76~1.4 s）。**上电保持小车静止。**
- 运行期**每周期只发一次** `0x3A` 起 15 字节 burst（`burst[0]`=状态、`burst[1..14]`=载荷），
  俯仰关闭也复用同一次连读的陀螺 Z；`MPU6050_I2C_TIMEOUT_MS=2`。
- 采样状态 `imu_sample_state`：0 `OK` / 1 `STALE` / 2 `FAULT_I2C` / 3 `FAULT_DATA`。
  `STALE` 保持上一帧航向不降级；I²C 连续 `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级；
  连续 `MPU6050_STALE_TIMEOUT_MS=100` 无新样本升级为停摆；数据非法当帧降级。
  **降级后本次上电不自动跳回**，`START` 也不清除。
- 俯仰保护 `MPU6050_PITCH_STOP_ENABLED=1`：`|pitch| > 40°` 连续 50 ms → `LINE_STOP_TILT`；
  加速度模长不在 `0.70g~1.30g` 的采样不计时。锁定后不因降级自动解除。
- 编码器降级航向：`turn = (Δl − Δr)/WHEEL_TRACK_CM × 0.748`。
  重新标定：读 `turn_exit[i].handoff_turn_rad` + 量车体实际角 → `新系数 = 当前 × A/(handoff×180/π)`。
- 未实现运行期自动切回 IMU（见 §1）。

---

## 6. 采样与位置语义

```c
// include/control_config.h
#define GRAY_INVERT_ENABLED 1   // 1：巡白线（line = 1 - raw）；0：巡黑线
#define FLOOR_SEAM_FILTER_ENABLED 0
#define LOST_LINE_STOP_ENABLED 0
```

| 配置 | GPIO → 目标线 | 目标线电平 | 背景电平 |
|---|---|---|---|
| `GRAY_INVERT_ENABLED=1`（巡白线，当前） | `line[i] = 1 - raw[i]` | 白色 0 | 黑色 1 |
| `GRAY_INVERT_ENABLED=0`（巡黑线） | `line[i] = raw[i]` | 黑色 1 | 白色 0 |

原始 `raw[i]` 白色 = 0、黑色 = 1（深蓝底预期为 1，须用真实材料确认）。极性只在传感器层转换，
之后统一以 **1 表示目标线**；`white_count` 字段名保留，含义是“目标线路数”。

| 通道 | S0 | S1 | S2 | S3 | S4 | S5 | S6 | S7 |
|---|---|---|---|---|---|---|---|---|
| 权重 | -7 | -5 | -3 | -1 | +1 | +3 | +5 | +7 |

```text
position = Σ(w[i] × line[i]) / 选定区域目标线路数
error    = position - 0
# 编码器模式：
left_target_cm_s  = base_cm_s + correction_cm_s
right_target_cm_s = base_cm_s - correction_cm_s
# PWM 模式：
left_pwm  = base_pwm + correction_pwm
right_pwm = base_pwm - correction_pwm
```

正误差 = 目标线在右侧 → 正修正使左轮更快 → 向右转。两轮“正指令均向前”仍须架空确认。
单区域宽度上限：编码器模式 6 路、PWM 模式 7 路，超宽按歧义；**只有可靠单一区域**才更新位置 PID，
全目标 / 多区域 / 无线都不算居中。3 帧逐路多数滤波后再做分类，另有连续 3 次有效分类的确认延迟。

`LOST_LINE_STOP_ENABLED=0` 只影响非路径实验；`PRESET_ROUTE_ENABLED=1` 时路径模式强制有界停车。

---

## 7. 导航：授权、证据、几何

### 7.1 授权链路

- 门禁：`d + ROUTE_GATE_LOOKAHEAD_CM − origin ≥ segment_length_cm`，
  `ROUTE_GATE_LOOKAHEAD_CM = 24 + 3.85 = 27.85 cm`（按探头最外通道计，不是轮轴里程）。
- 门禁未达的节点**只计数、直行通过**；`segment_length_cm == 0` 的行按 `junction_count` 授权且禁止位姿交棒；
  `junction_count == 0` 只看距离；两者同时 0 → 表非法。
- 距离达到即置 `search_pending`，速度封到入口上限直到路口出现（不停车，但可能长距离低速爬行）。
- 授权后仍要过**实测入口轮速门禁**（≤ 表内 `turn_speed`，受 `WHEEL_TARGET_MAX_CM_S` 保护）才起枢轴；超速进 `ROUTE_BRAKING`（双轮 0）。

### 7.2 节点证据

| 证据 | 门槛 |
|---|---|
| 强候选（中心 + 同侧 ≥2 路） | 3 帧 / 0.10 cm；目标 LEFT/RIGHT 同侧强中心分支可 2 帧 / 0.05 cm |
| 弱候选（2~3 路 L 形、中心 ≥2 路 + 独立外侧区） | 4 帧 / 0.15 cm，单区 ≤3 路 |
| 三块以上区域 / 双侧桥接 / 外侧单边弱证据 | 拒绝 |
| 候选超时 | 100 ms；采样间隔 >15 ms 中断 |
| 中心记忆 | 250 ms / 1.5 cm |
| 计数锁定 | 单次计数；离口 50 ms / 2 cm 才重新武装 |
| 横移抑制 | ≤2 权重/帧的横向滑动不单独计数（`EDGE`、≤3 路 `CENTER_BRANCH`）；连续 3 帧中心解除 |
| 4 路及以上中心分支 | 不套横移锁存，恢复多帧/位移强候选 |

印刷元件（空心电阻、三极管 V、电池极板）**参与计数**。形状相同即计数，是启发式、**不是语义识别**；
`passing_junction = !route_target_ready(...) && !bar_marks_corner(...)`。

### 7.3 转弯几何（四种枢轴，各用各的依据）

| 类型 | 识别 | 枢轴方式 |
|---|---|---|
| 普通直角 / 普通 `CUSTOM_TURN` | 第 9 列 = 9 cm | 确认后直走 9 cm；`0` 退回 24 cm |
| 三极管角点 | 第 9 列 = 14 或 19，且 ≥12 | `min(corner − track/2, d_confirm + 16.85 − lead)` |
| 电阻紧接转角（95/45/245 链） | `route_scenario_close_corner()` 按表内容匹配 | 枢轴放到几何角点，保留前一弯出口轴位移 |
| 显式短连接 | 表内 `short_link_cm > 0` | 前一口确认后的投影几何，再提前 `SHORT_LINK_TURN_EARLY_CM=1.0` |

- 单轮枢轴的旋转中心在轮距中点，所以 90° 行在角点前 `track/2 = 7 cm` 起转；启用 `corner_arc_enabled` 且满足 `route_uses_corner_arc()` 的行改为在确认点重建局部 INS 圆弧（`R = 13 cm`、轴速 `turn_speed`、差速上限确保内轮持续正转），按陀螺仪到达设定角完成并按 `arc_out - track/2` 回退下一段原点。
- 出口搜索 `turn_exit_search`：转满角仍无出口时冻结灰度 PID、按出口航向直行、双轮 ≤16，
  `1200 ms / 12 cm` 先到即停车。普通出口位置 ±2；显式短连接 ±3，且逐帧航向差 ≤0.30 rad、3 帧、50 ms / 0.5 cm。

### 7.4 三类特殊行

1. **全排横线保持** `bar_hold`：`line_mask == 0xFF`（或门禁前 ≥4 路分支）首帧锁航向+里程，暂停位置 PID，
   按本行 `turn_approach_cm` 直走。`<3` 口行及角点横杠封 `turn_speed`，`>=3` 口行中段非角点保持只锁航向不封速（`route_bar_hold_caps_speed()`）；
   跨候选取消 / 非目标过口 / 2 cm 后 FOLLOW 都继续；**EXECUTING 内不能新建**。
2. **虚线行**：转弯进入虚线行按陀螺仪惯导精确转到虚线计划轴（`DASHED_ENTRY_EXIT_ANGLE_RAD = 0.02 rad`，
   不沿用 0.12 rad 提前交棒、不受短划或累积 XY 漂移干扰）；入口 CLEARING 保持 `turn_speed`，
   整行 FOLLOW/候选/非目标 CLEARING 锁定同一惯导轴、冻结位置 PID，按表内 `cruise_speed`（方案 1/4/9 为 `100`，
   受弯前包络约束）直行且过中间元件不降速；丢线窗口 `3200 ms / 50 cm`；末端横杠 ≥6 路且仍须连续帧/位移/段距门禁。
3. **R25 宽线**：宽线 + 航向与出口轴对齐 → 按“出口已过”交棒；只放宽上限（`+1000 ms / 20 cm`），
   不动 `capture_line_ms` 基准。

### 7.5 速度与包络

| 量 | 值 |
|---|---|
| 短段（`≤100 cm`） | `ROUTE_SHORT_SPEED_CM_S = 60` |
| 长段 | 表内 `cruise_speed`（方案 1/4/8/9 中 `junction_count >= 3` 行统一 `160`；`<3` 口行保持 `80 / 120`） |
| 弯前包络 | `base ≤ sqrt(v_entry² + 2·115·d)`，末 4 cm 硬压到入口速度；`>=3` 口行或 `corner_arc_enabled` 行进入包络后（及圆弧收尾 `in_settle`/刚出弯超速段）激活 `decel_engaged` 撤共模巡航前馈并清正向积分 |
| 入弯上限 / 转弯外轮 / 滚动圆弧 / 环岛圆弧轴速 | 表内 `turn_speed`（已解除 28/45 cm/s 固定钳制，受 `WHEEL_TARGET_MAX_CM_S` 保护） |
| 出弯 CLEARING 与加速 | 非圆弧 `min(turn_speed, JUNCTION_EXIT_SPEED_CM_S = 20)`；滚动圆弧保持 `turn_speed`。两类转弯离口均须经 `post_turn_aligning` 确认窄线居中、航向对齐与角速度收敛后，由 `50 cm/s²` 切换为 `400 cm/s²` 快速加速 |
| 通过型节点 | `<3` 口行 `COMPONENT_RECOVERY_SPEED_CM_S = 60`；`>=3` 口行不降速且非目标过口不置 `post_turn_slow` |
| 满速 / 前馈 | 190 cm/s、`255/190` |
| 单轮天花板 | 500 cm/s |

目标是规划值，不是实测值；降目标不等于已降速。

### 7.6 丢线与恢复

| 场景 | 界限 |
|---|---|
| 普通 FOLLOW / 未确认候选 | 400 ms / 8 cm → `LINE_STOP_LOST` |
| 位姿模式直行 / `bar_hold` 期间 | 2000 ms / 30 cm；`line_mask==0` 无条件 arm |
| 普通 EXECUTING / CLEARING | 由阶段时距接管，转 `RECOVERING` |
| 图形单次恢复 | 12 cm / 1200 ms，每次动作一次 |
| `RECOVERING` | 从最后 3 帧可靠窄线起 1200 ms / 12 cm，≤16 cm/s |
| 离口边界 | 1500 ms / 20 cm |
| 动作超时 | 90° = 3000 ms；`STRAIGHT` = 4500 ms |

普通动作的 EXECUTING/CLEARING **不因失线直接停车**；到角无线不自动成功、不豁免角度与出口证据。
位姿模式 FOLLOW 由**灰度位置 PID 控向**，IMU 只做 `STRAIGHT_YAW_DAMPING=1.2` 阻尼；
`gray_plausible()` 只看形状（单区域窄线一律可信），位姿只否决宽线/多区域/图形/无线。
`STOPPED` 不自动恢复；`ROUTE_AUTO_RESUME_ENABLED` 保留但始终拒绝。

### 7.7 硬保护（不放宽）

编码器计数跳变 / 堵转 / 确认反向 / 速度 PID / 输入非法 / 控制时序 / 俯仰锁存 / 看门狗。
反向反馈左右独立确认（50 ms 或 0.1 cm；-5 cm/s 立即锁存），确认期间只撤输出、不进 `STOPPED`。

---

## 8. 控制周期与计时保护

固定 5 ms，PID 用实际 `dt`；单次间隔 >15 ms 锁存停车。计算耗时用 DWT（1/64 µs）写入
`task_duration_us`：**单周期 ≥5 ms 只记录**，连续 2 周期超预算或单次 ≥10 ms 才锁存 `LINE_STOP_FAULT`
（只在受控行驶时 arm）。触发值写 `task_timing_fault_us`，IDLE/STOPPED 只留峰值 `task_overrun_peak_us`。
IWDG 只作卡死复位退路。

PC13 灯：`gyro_ok = imu.ready && heading_source == HEADING_IMU`；常亮 = 仍用 IMU，250 ms 闪烁 = 陀螺仪异常。
SysTick 只做 1 ms 计数 + 置标志，判定与相位在控制循环 `status_led_update()` 非阻塞推进，
**中断里不读 I²C、不驱动 GPIO**。

---

## 9. 路径表

`src/route_table.c`（由 `test/sync_new_track_routes.py` 生成，但**已含手工实车标定，当前不要运行生成器**）：

```c
{junction_count, turn_speed, action, cruise_speed, angle_deg,
 corner_arc_enabled, segment_length_cm, short_link_cm, turn_approach_cm}
```

- `segment_length_cm` = START / 上次动作完成点 → 目标灰度触发点的总长，中间节点不重建。
  未标定行 = 图纸几何 − 5 cm；实车标定例外见逐行注释。
- 末项必须 `STOP`，中途不得 `STOP`；`turn_speed ≤ cruise_speed`；行数上限 `ROUTE_MAX_STEPS = 64`。

`ROUTE_SCHEME_SELECT` 源码默认 **1**（可选 0~10）：

| 方案 | 内容 |
|---|---|
| 0 | 4 行调试表（手工 234 cm） |
| 1 | 全元件 30 步（走虚线 + 环岛，**当前默认**） |
| 2 | 不走虚线 28 步 |
| 3 | 外框测试圈 5 步 |
| 4 | 走虚线、不进环岛 29 步 |
| 5 | 1 的快速版 30 步（220/64） |
| 6 | 2 的快速版 28 步（160/28） |
| 7 | 3 的快速版 5 步（260/64） |
| 8 | 环岛单独测试 23 步，锚点 `(345,110)` 朝南 |
| 9 | 方案 4 的 `index 12…28` 后缀 17 步，锚点 `(375,220)` 朝北 |
| 10 | 环岛单独测试 2 步（`HEXAGON 360°` + `STOP`），锚点 `(345,110)` 朝南 |

**起点锚点必须与表一起核对**：方案 8/10 = `(345,110)` 朝南；方案 9 = `(375,220)` 朝北；
其余（含生产整圈方案 1）= `P(0,110)` 朝北。方案 1 的第 0 行是“P 北上”，不能套用环岛测试锚点。方案 9 不闭环，`ROUTE_REPEAT_COUNT=1`，跑完需重新摆车再 START。

手改单行段距会**平移其后所有 waypoint**（链式累加），弯前包络 / 圆弧 / 环岛校验都读这条链。

**HEXAGON INS 匀速圆弧**：确认入环口并过实测轮速门禁后，在 `HEXAGON_ENTERING` 按本行 `turn_approach_cm`
（`HEXAGON_ARC_APPROACH_CM = 30.0 cm`；旧无距离旧表才退回固定 `V0` 位姿距离）直走到 `V0` 切点；
`ENTERING→FOLLOWING` 用当前轮轴位姿与本行计划航向动态锚定 `R = 32.5 cm` 圆心（吸收整圈累积漂移），
按 `turn_speed` 匀速走完 `±360°` 圆弧并交棒 `ROUTE_CLEARING`；期间暂停灰度位置 PID 并免疫无线/歧义/分支，
紧随其后的下一行扩展 `after_hexagon` 失线窗口。详见 [`docs/hexagon.md`](docs/hexagon.md)。

---

## 10. 换赛道移植清单

| 位置 | 常量 / 字段 | 漏改后果 |
|---|---|---|
| `motion_config.h` | `ROUTE_START_X_CM/Y_CM/HEADING_RAD` | 原点/首段朝向错，整链平移或旋转 |
| 同上 | `HEXAGON_ARC_RADIUS_CM`、`HEXAGON_ARC_APPROACH_CM`、`HEXAGON_CENTER_X/Y_CM`、`HEXAGON_SIDE_CM` | 环岛圆弧半径/入环接近距或参考几何与赛道不符 |
| 同上 | `CORNER_ARC_RADIUS_CM` | 所有 90° 弯共用同一滚动半径 |
| 同上 | `ROUTE_MAX_STEPS` | 超限直接判表非法 |
| 同上 | `WHEEL_TRACK_CM` / `COUNTS_PER_WHEEL_REV` / `ODOMETRY_*` | 里程、速度、转角、枢轴中心全偏 |
| `route_table.c` | `junction_count` / `segment_length_cm` / `turn_approach_cm` | 转早/转晚；几何 ≤5 会写成 0、退化成只按计数 |
| 同上 | `ROUTE_SCHEME_SELECT` + 起点锚点 | 选错表或起跑点，整圈位置全错 |

其它真实边界：

1. 距离达成立即压到入口速度（长距离低速爬行，不停车）。
2. 手改一行段距会带动其后所有角点。
3. 路口识别窗口是绝对厘米/毫秒（3 帧 / 0.1 cm、100 ms 超时、1.5 cm 记忆、2 cm 去重），
   宽路口/粗线/间距 <2 cm 都会改变结果。
4. 必须有灰度节点：转弯、直行完成、终点 STOP 都要确认节点；新赛道没有可见路口就无法转弯/停车。
5. 死常量（`src/` 已无引用，调参不必再动）：`ROUTE_WAYPOINT_CONFIRM_CM`、`ROUTE_WAYPOINT_MAX_PASSED_LAG_CM`、
   `ROUTE_WAYPOINT_FALLBACK_CM`、`ROUTE_WAYPOINT_RING_CONFIRM_CM`、`JUNCTION_APPROACH_SPEED_CM_S`、
   `JUNCTION_SEARCH_MAX_CM`、`JUNCTION_POSE_GRAY_SPREAD`、`POSE_GRAY_TRIM`。

---

## 11. 诊断与现场只读

- 停车快照 `g_diagnostics.stop_snapshot`：原因、阶段、灰度、计数、角度、清零前目标/实测、恢复年龄位移。
  **RAM 复位即丢失，结构体布局随版本变化，现场必须用读取时 ELF 解释。**
- `route_failure`：1 非法、4 候选超时、5 动作/离口超时、6 过转、7 错向、8 图形恢复超限、9 搜口超限、
  10 入口制动超限、11 已捕获出口再次失线、12 直行离口未恢复、13 末段余量耗尽仍超速（2/3 停用）。
- `follow.navigation_trace`：128 帧（5 ms → 640 ms），含触发停车当帧并冻结；
  接受 START 才清空；回放要舍弃前两帧暖机。
- 常用：`route_index/junctions_seen/search_pending/candidate_kind/candidate_reject`、
  `turn_exit[i].line_confirmed_exit/handoff_turn_rad`、`exit_anchor_*`、`heading_source/fallback_reason`、
  `imu_sample_state/fault_streak/ok_count/stale_count/fault_count/retry_count`、`task_duration_us`。
- 只读流程：`tools/read_*.sh`（DAP halt → 读 → resume → detach），探针/端口问题先跑
  `sh tools/free_dap.sh`。未做整片 Flash 比对时不能宣称板上二进制与本地一致。

---

## 12. 总体架构与运行状态

模块与数据流（源码 `line_follow.c` / `route.c` / `encoders` / `mpu6050`）：

```mermaid
flowchart LR
    GPIO[八路 GPIO] --> GRAY[极性 / 3帧滤波 / 位置观测]
    GRAY --> POS[可靠单区域位置 PID]
    GRAY --> EVID[中心历史 / 强弱候选 / 横移抑制 / 计数去重]
    TABLE[路径表: 计数 / 段距 / 动作 / 转弯直走] --> EVID
    ENC[双轮编码器] --> ODO[里程 / 轮速]
    IMU[MPU6050 偏航] --> HEAD[航向源: IMU 优先 / 降级编码器]
    ENC --> HEAD
    GRAY --> HOLD[横线 / 虚线 / 宽线图形: 冻结 PID 保航向]
    HEAD --> HOLD
    TABLE --> HOLD
    ODO --> GATE[正段距门禁 + 确认灰度节点]
    EVID --> GATE
    GATE --> ENTRY[实测入口轮速门禁]
    ENTRY --> TURN[枢轴 / 直走 / 圆弧]
    HEAD --> TURN
    GRAY --> EXITCAP[出口窄线确认 / 出口搜索]
    TURN --> EXITCAP
    TURN --> CLEAR[离口去重 / 恢复下一段]
    EXITCAP --> CLEAR
    POS --> MIX
    TURN --> MIX
    EXITCAP --> MIX
    CLEAR --> MIX
    HOLD --> MIX
    ODO --> PLAN[弯前减速包络 / 短段限速]
    TABLE --> PLAN
    PLAN --> MIX[非负双轮目标 / 限速保差速]
    PLAN --> SPEED[双轮速度 PID / 弯前撤前馈]
    MIX --> SPEED
    ODO --> SPEED
    SPEED --> MOTOR[TB6612 PWM]
    ODO --> GUARD[堵转 / 反向 / 计数跳变]
    IMU --> GUARD2[俯仰锁存]
    GUARD --> STOP[锁存快照 / STBY 停车]
    GUARD2 --> STOP
```

运行状态与阶段切换：

```mermaid
stateDiagram-v2
    [*] --> IMU_INIT
    note right of IMU_INIT
        PC13: 初始化前熄灭
        成功常亮 / 失败立即闪烁
        运行期每秒复查: 用 IMU 常亮, 降级则 250ms 闪烁
    end note
    IMU_INIT --> IDLE: 成功用 IMU / 失败用编码器
    IDLE --> FOLLOW: 人工 START 且连续有效线
    FOLLOW --> CANDIDATE: 中心历史 + 分型
    CANDIDATE --> FOLLOW: 形状或采样中断
    CANDIDATE --> CLEARING: 非目标节点 / 门禁未达, 计数一次直行
    CANDIDATE --> BRAKING: 目标确认但实测轮速超入口上限
    CANDIDATE --> EXECUTING: 段距达标 + 节点确认
    BRAKING --> EXECUTING: 轮速合格且仍有线
    BRAKING --> RECOVERING: 合格但无线 / 超时 / 超距
    EXECUTING --> EXECUTING: 出口窄线接管 / 无线仍追角度
    EXECUTING --> EXIT_SEARCH: 满角无出口
    EXIT_SEARCH --> CLEARING: 出口证据成立
    EXIT_SEARCH --> STOPPED: 1200ms / 12cm 到限
    EXECUTING --> CLEARING: 出口确认
    CLEARING --> FOLLOW: 离口去重完成
    CLEARING --> RECOVERING: 离口超时限距
    FOLLOW --> RECOVERING: 候选超时 / 动作超时 / 错向 / 过转
    RECOVERING --> FOLLOW: 连续窄线 3帧 / 50ms / 2cm
    RECOVERING --> STOPPED: 持续失线 1200ms / 12cm
    FOLLOW --> STOPPED: 丢线 400ms / 8cm
    FOLLOW --> STOPPED: 硬故障或最终 STOP
    STOPPED --> FOLLOW: 人工重新 START
```

> 上述 Mermaid 未在本次渲染验证，仅按源码状态机同步；如有歧义以 `src/route.c` / `src/line_follow.c` 为准。

---

## 13. 文档与证据

| 文件 | 用途 |
|---|---|
| [`AGENTS.md`](AGENTS.md) | 当前生效的工程规则（每轮覆盖） |
| [`CHANGELOG.md`](CHANGELOG.md) | 历史结论与证据链接（按日期倒序） |
| [`docs/evidence/README.md`](docs/evidence/README.md) | 2026-11-05 起的现场/回归证据索引 |
| [`docs/EVIDENCE-LFS.md`](docs/EVIDENCE-LFS.md) | 二进制转 LFS 或挂 Release 附件的流程 |
| [`docs/navigation.md`](docs/navigation.md) | 双环/路径/编码器的设计说明（含历史） |
| [`docs/hexagon.md`](docs/hexagon.md) | HEXAGON 字段对照与可复制示例 |
| [`docs/A10-final-electrical-review.md`](docs/A10-final-electrical-review.md) | 电源与接口电气终审 |

`docs/evidence/` 只保留 2026-11-05 及以后的证据，且必须有 `README.md` 或在索引里登记；
`SHA256SUMS` 为校验和（`sh tools/evidence_checksums.sh`）。2026-10 与 2026-11-01…04 的目录已删除，
结论在 `CHANGELOG.md`，原始日志可用 `git log -- docs/evidence/<date>-<slug>` 取回。

---

## 14. 实车待办

1. 架空确认轮向、编码器计数符号、刹车/STBY 待机行为。
2. 低速验证十字 / T / L / 短连续弯的计数与去重（记录误计/漏计）。
3. 标定 IMU 转角与回线；确认 `ODOMETRY_HEADING_SCALE` 在两条 90° 行上差 ≤4°。
4. 量末段 L 与可重复 `a_safe`，逐级提速 → 制动距离。
5. 整圈压力测试：记录入口实测轮速、停车快照、电池电压；每轮先用 `read-time.elf` 对齐版本。
6. 反向减速启用前必须验证 TB6612 反向 PWM 的峰值/持续电流、供电跌落、零交叉与两轮同步，
   之后才把两个硬件确认标志置 1 —— 只改宏不代表硬件已验证。
