# STM32 轻量化负压巡线小车（stm32-car-lite）

STM32F103C8T6 + TB6612FNG + 1103 无刷负压风扇 + 八路数字灰度（GPIO / 软件 I²C / 硬件 UART 编译期三选一）+ 1000 线 1:10 编码器（25 mm 轮）+ MPU6050（支持任意 3D 竖装轴映射），C / STM32Cube HAL，HSI/2 × PLL16 = 64 MHz，唯一 PlatformIO 环境 `genericSTM32F103C8`。

导航核心硬约束保持不变：

> **正段距必须先达到，再由随后确认的灰度节点授权动作。** 计数先满不能放行，位姿到达计算角点也不能授权。

---

## 0. stm32-car-lite 实车联调自查清单（上电前到极速跑圈）

请按顺序逐项打钩确认，**未完成前一项不要直接上高速度**：

### A. 上电前机械与接线检查
- [ ] **整车重心与探头前伸距**：灰度杆中心到驱动轮轴中心建议 **`12.5 cm`**（推荐区间 `11 ~ 14 cm`，已配置于 `GRAY_FORWARD_OFFSET_CM`）；负压吸盘中心尽量紧贴驱动轮轴中心（或略靠前 1~2 cm），把下压力集中压在两只 `25 mm` 驱动轮上。
- [ ] **裙边离地间隙**：25 mm 轮胎底盘很低，确认裙边不顶起驱动轮（建议柔性裙边或留 0.5~1 mm 缝隙）。
- [ ] **供电与防反接**：确认电调独立从电池/大电流降压取电，避免负压满载瞬态压降把 STM32 3.3 V 拉复位；PA15 确认有 `10 kΩ` 下拉电阻。
- [ ] **灰度总线模式核对**：确认 `include/gray_bus_config.h` 中 `GRAY_BUS_MODE` 与实物接线一致：
  - `GRAY_BUS_GPIO (0)`（默认）：`PA0..PA5` (S0..S5) + `PB0, PB1` (S6, S7)
  - `GRAY_BUS_I2C  (1)`：`PA4` (SCL) + `PA5` (SDA)（独立软件 I²C，与 MPU6050 `I2C1 PB8/PB9` 物理隔离）
  - `GRAY_BUS_UART (2)`：`PA2` (USART2_TX) + `PA3` (USART2_RX)（原生硬件串口，波特率默认 `115200`）

### B. 陀螺仪竖装轴向与 3D 防拿起核对（风扇停转、车轮架空）
- [ ] **静止初始化**：小车平放赛道/桌面保持完全静止上电，观察 PC13 蓝灯常亮（代表 `imu.ready == true`；闪烁则查 `g_diagnostics.imu_init_failure_stage`）。
- [ ] **核对偏航轴 `MPU6050_YAW_AXIS` 与符号 `MPU6050_YAW_SIGN`**（关键！）：
  - MPU6050 芯片 Z 轴垂直于 PCB 平面；“反面朝前、正面朝后”竖装时，Z 轴沿车体前后，竖直偏航轴在 PCB 平面内（默认 `MPU6050_YAW_AXIS = MPU6050_AXIS_Y`，`MPU6050_FWD_AXIS = MPU6050_AXIS_Z`）。
  - 用 SWD/DAP 观察 `g_diagnostics.imu_gyro_raw[0..2]`（分别对应 X/Y/Z）与 `g_diagnostics.heading_rad`：
    - 水平**顺时针（向右）**转动小车 90°；
    - 确认 `imu_gyro_raw[MPU6050_YAW_AXIS]` 变化最明显且远大于其余两轴（若实际是 X 轴或 Z 轴响应最大，改 `motion_config.h` 中 `MPU6050_YAW_AXIS`）；
    - 确认右转 90° 后 `g_diagnostics.heading_rad` 变为约 **`+1.57 rad`**（若为 `-1.57`，将 `MPU6050_YAW_SIGN` 取反）。
- [ ] **3D 姿态无关防拿起保护测试**：`TiltGuard` 已在启动时锁存 3D 静止重力向量基准（平装/倒装/竖装自动适配）。将小车任意方向抬起超过 `40°` 持续 `50 ms`，确认 `g_diagnostics.pitch_stop_latched == 1` 且 `stop_reason == LINE_STOP_TILT`；放平后按 START 键可解除。

### C. 编码器（1000 线 + 1:10 减速）与 25 mm 轮胎标定（架空 + 推车）
- [ ] **确认 1000 线安装位置与倍频模式**：默认 `ENCODER_QUADRATURE_MODE = ENCODER_QUADRATURE_X2`（TI1 二倍频，对应电机轴 1000 线 × 1:10 减速 = `20000 counts/rev`，防 16 位定时器高速溢出）。
- [ ] **架空手转整 10 圈标定计数**：
  - 分别手转左、右输出轮整 10 圈，读 `g_diagnostics.left_encoder` / `right_encoder` 累计增量 ÷ 10，填入 `LEFT_COUNTS_PER_WHEEL_REV` / `RIGHT_COUNTS_PER_WHEEL_REV`（若 1000 线装在轮轴，实测约 `2000`；电机轴 1:10 约 `20000`）。
  - 往前推车确认 `distance_cm` 为**正增长**，若某轮为负则翻转 `ENCODER_LEFT_SIGN` / `ENCODER_RIGHT_SIGN`。
- [ ] **1 米直线实推复核**：把车在白线上沿直尺直线推进 `100.0 cm`，核对 `g_diagnostics.distance_cm` 误差 `< 1.0 cm`，必要时微调 `LEFT/RIGHT_WHEEL_DIAMETER_CM`（默认 `2.5 cm`）或 `ODOMETRY_DISTANCE_SCALE`。
- [ ] **实测轮距 `WHEEL_TRACK_CM`**：用游标卡尺量两只 25 mm 轮胎接地中心距（cm），更新 `include/motion_config.h` 中的 `WHEEL_TRACK_CM`（当前默认 `14.0f`）。

### D. 无刷负压风扇 ESC 解锁与联锁验证（务必注意扇叶安全！）
- [ ] **上电零油门解锁**：上电瞬间 PA15 输出 `1000 µs`，确认电调发出正常解锁提示音且**风扇不转**（严禁未按 START 误转）。
- [ ] **预增压软启动与急停联锁**：按 START 确认风扇先按 `ESC_PRECHARGE_THROTTLE (0.45)` 爬升 `0.25 s` 建立负压再放车轮；按 STOP 或触发拿起保护 `LINE_STOP_TILT` 时风扇**毫秒级归零停转**。
- [ ] **振动隔离核对**：风扇开到 `85%` 油门静止压地，观察 `g_diagnostics.imu_gyro_raw` 抖动与 `pitch_deg`（应 `< 5°`），若加速度计受高频振动污染，给 MPU6050 加薄硅胶减振垫或把 `MPU_REG_CONFIG` DLPF 从 `0x03 (42 Hz)` 降到 `0x04 (20 Hz)`。
- [ ] **可选 400 Hz 提速**：确认所用微电调支持 400 Hz PWM 后，将 `board_config.h` 中 `ESC_PWM_HZ` 从 `50U` 改为 `400U` 获得更快动态负压响应。

### E. 灰度巡线、满速前馈、制动与高速圆弧逐级标定
- [ ] **灰度三模通断验证**：白线扫过 S0→S7，确认 `g_diagnostics.line_mask` 依次 `0x01 → 0x80`，`position` 由 `-7 → +7`，且 `gray_bus_healthy == true`。
- [ ] **标定满 PWM 极速 `VEHICLE_MAX_SPEED_CM_S`**：直道测试测得稳态 `speed / (pwm/255)` 外推满速写入 `VEHICLE_MAX_SPEED_CM_S`（初值 `240 cm/s`），确保 `SPEED_FEEDFORWARD` 准确。
- [ ] **标定轻量化+负压减速度 `BRAKING_SAFE_DECEL_CM_S2`**：跑直道弯前减速后读取 `g_diagnostics.braking_accel_min_cm_s2`，取 `0.8 × |min|` 填入 `BRAKING_SAFE_DECEL_CM_S2`（起调值 `350 cm/s²`）。如需进一步极限刹停，先架空核对反刹方向与电流后再置 `MOTOR_REVERSE_BRAKE_ENABLED=1` 与 `BRAKING_REVERSE_HARDWARE_CONFIRMED=1`。
- [ ] **逐级拉高圆弧过弯与巡航速度**：先用起调表（圆弧 `65~75 cm/s`、直道 `160~220 cm/s`）确认 500 Hz 控制周期 `task_duration_us < 1200 µs`（远低于 `2000 µs` 预算）与圆弧轨迹贴线，再逐级提高 `turn_speed`（`80 → 100 → 120 cm/s`）和 `cruise_speed`（`220 → 260 → 300 cm/s`）。

---

## 1. 当前重构状态与边界（stm32-car-lite）

**轻量化极速版核心重构（相比旧版 500g+ 24 cm 探头架构）：**

- **500 Hz 低延迟控制链路**：控制周期由 `5 ms` 提频至 **`2 ms (500 Hz)`**（`CONTROL_MAX_INTERVAL_MS = 6 ms`），配合 1000 线编码器将轮速低通 `SPEED_FILTER_TAU_S` 从 `30 ms` 压至 **`10 ms`**，灰度滤波降至 `2 帧 (2 ms)`，整体控制链路延迟降低 60%+。
- **探头前伸与圆弧几何联动**：推荐前伸距缩短为 **`GRAY_FORWARD_OFFSET_CM = 12.5 cm`**，局部 INS 滚动圆弧半径 **`CORNER_ARC_RADIUS_CM = 11.5 cm`**（修复了旧版 `R+4` 硬编码偏移），确认角点即刻切入圆弧，方案 1 全面启用圆弧过弯，出弯加速斜率提至 `1000 cm/s²`。
- **直道串级阻尼 + 转向优先防推头**：直道巡线加入速度自适应外环调度（`STEER_SPEED_SCHED_REF_CM_S = 120`）与强化陀螺仪角速度内环阻尼（`STRAIGHT_YAW_DAMPING = 2.8`）；速度环新增**转向优先限幅**（`SPEED_STEER_PRIORITY_ENABLED = 1`），高速外轮饱和触顶时自动压低内轮保住差模转向力矩。
- **无刷负压风扇驱动与动态协同**：新增 [`include/esc.h`](include/esc.h) / [`src/esc.c`](src/esc.c)（`PA15 / TIM2_CH1` + `TIM2_PARTIAL_1` 重映射，不碰 `PB10` 按键），实现上电 `1000 µs` 解锁、START `0.25 s` 预增压、直道/弯前重刹/圆弧动态负压调节与全异常急停联锁。
- **灰度传感器三模编译开关**：新增 [`include/gray_bus_config.h`](include/gray_bus_config.h) 与 [`src/gray_driver.c`](src/gray_driver.c)，按 `GRAY_BUS_MODE` 仅编译所选接口（GPIO / 软件 I²C `PA4/PA5` / 硬件 USART2 `PA2/PA3`），省 Flash 且与 MPU6050 I²C1 物理隔离。
- **MPU6050 任意 3D 轴映射与姿态无关防拿起**：[`src/mpu6050.c`](src/mpu6050.c) 支持 `MPU6050_YAW_AXIS` / `MPU6050_FWD_AXIS` 任意映射并暴露 `imu_gyro_raw[3]`；[`src/tilt_guard.c`](src/tilt_guard.c) 改用 3D 重力基准向量夹角，平装/倒装/竖装全自动防拿起。
- **清空旧赛道预设路径与特例，保留通用算法（2026-11-25）**：因决赛赛道地图与规则完全改变，`PRESET_ROUTE_ENABLED` 默认改为 `0`（纯高速巡线 + IMU 阻尼 + 负压风扇）；[`src/route_table.c`](src/route_table.c) 删除旧赛道方案 0~10 仅保留 1 项通用 `STOP` 占位模板；移除旧赛道特例（`route_scenario_start_pose`、`route_scenario_dashed_row`、`route_scenario_close_corner`、三极管提前量、固定环岛坐标及 `RoutePlanner` 残留短连接/搜口字段），完整保留通用 `waypoint` 链与全部控制/导航算法（局部 INS 滚动圆弧、紧凑切点枢轴、动态锚定 INS 环岛、弯前减速包络、出弯对齐加速）。默认 `PRESET_ROUTE_ENABLED=0` Flash 占 `22560 B (34.4%)`、`PRESET_ROUTE_ENABLED=1` 占 `44240 B (67.5%)`，RAM `7568 B (37.0%)`。

历史版本记录与原始证据见 [`CHANGELOG.md`](CHANGELOG.md) 与 [`docs/evidence/`](docs/evidence/README.md)。当前生效的工程规则见 [`AGENTS.md`](AGENTS.md)。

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
| TIM2 ESC PWM | PA15 (`TIM2_PARTIAL_1` + `SWJ_NOJTAG`)，1 µs/tick，默认 50 Hz（支持 400 Hz），1000~2000 µs |
| TIM1 / TIM4 编码器 | PSC=0、ARR=65535、默认 TI1 二倍频（`ENCODER_QUADRATURE_X2`），输入滤波 2 |
| 控制周期 | **2 ms（500 Hz）**，最大允许间隔 6 ms，PID 使用实际控制间隔 `dt` |

晶振未知，因此不依赖外部 HSE；[ST 数据手册](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf)
给出 HSI 作 PLL 输入时最高 64 MHz。
轻量化机械与标定初值（`include/motion_config.h`）：轮径 **2.5 cm (25 mm)**、轮距 `14.0 cm`（按实车更新）、
轮轴到灰度杆 **`12.5 cm`**、圆弧半径 **`11.5 cm`**、1000 线 × 1:10 减速 TI1 二倍频 **`20000` 计数/圈**（待 10 圈实测校准）、
`ODOMETRY_DISTANCE_SCALE=1.0`、`ODOMETRY_HEADING_SCALE=0.748`。

---

## 4. 接线方案

分配定义见 [`include/board_config.h`](include/board_config.h) 与 [`include/gray_bus_config.h`](include/gray_bus_config.h)。
S0→S7 从车体前进方向看由左到右。

| 功能 | STM32 引脚 | 模块 / 说明 |
|---|---|---|
| 灰度（`GRAY_BUS_GPIO=0`，默认） | PA0–PA5 (S0–S5)、PB0–PB1 (S6–S7) | 8 路数字灰度输出（板载 MCU 自动校准） |
| 灰度（`GRAY_BUS_I2C=1`，可选） | **PA4 (SCL)、PA5 (SDA)** | 复用空闲灰度口走独立软件 I²C，与 MPU6050 I²C1 物理隔离 |
| 灰度（`GRAY_BUS_UART=2`，可选） | **PA2 (USART2_TX)、PA3 (USART2_RX)** | 复用空闲灰度口走原生硬件 USART2（默认 115200 bps，非阻塞读） |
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
| 负压无刷电调 PWM | **PA15 / TIM2_CH1** | 1103 8500KV 微型无刷电调信号（`TIM2_PARTIAL_1` + `SWJ_NOJTAG`，外接 10 kΩ 下拉） |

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
- **任意 3D 轴映射**（`include/motion_config.h`）：
  - `MPU6050_YAW_AXIS`（`0=X / 1=Y / 2=Z`）与 `MPU6050_YAW_SIGN`（`+1 / -1`，右转为正）；
  - `MPU6050_FWD_AXIS` 与 `MPU6050_FWD_SIGN`（纵向加速度轴）。
  - 竖直立装（反面朝前、正面朝后）时，垂直 PCB 的 Z 轴指向车体前后（`FWD_AXIS=2`），竖直偏航轴在 PCB 平面内（默认 `YAW_AXIS=1 (Y)`，上电务必按 §0-B 手持右转核对 `g_diagnostics.imu_gyro_raw[0..2]`）。
- 初始化：先读 `WHO_AM_I=0x68`，±2000°/s、约 42 Hz DLPF、1 kHz 输出；
  待机下（**电机与负压风扇均停转**）每窗 32 样本估选定偏航轴零偏并锁存 3D 静止重力向量基线。
- 运行期**每周期只发一次** `0x3A` 起 15 字节 burst（`burst[0]`=状态、`burst[1..14]`=三轴加速度+温度+三轴陀螺）；`MPU6050_I2C_TIMEOUT_MS=2`。
- 采样状态 `imu_sample_state`：0 `OK` / 1 `STALE` / 2 `FAULT_I2C` / 3 `FAULT_DATA`。
  `STALE` 保持上一帧航向不降级；I²C 连续 `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级；
  连续 `MPU6050_STALE_TIMEOUT_MS=100` 无新样本升级为停摆；数据非法当帧降级。
- **3D 姿态无关防拿起保护** `MPU6050_PITCH_STOP_ENABLED=1`：实时滤波重力向量相对静止基准偏角 `> 40°` 连续 `50 ms` → `LINE_STOP_TILT`（平装/倒装/竖装全自动适配）；加速度模长不在 `0.70g~1.30g` 的采样不计时。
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
