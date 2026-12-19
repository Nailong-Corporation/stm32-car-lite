# STM32 轻量化负压巡线小车（stm32-car-lite）

STM32F103C8T6 + TB6612FNG + 1103 无刷负压风扇 + **16 路多路复用数字灰度（默认方式二 5-GPIO：`PA10=As (5V 耐压 FT), PA1..PA4=S0..S3`；编译期兼容 8 路软件 I²C / 硬件 UART）** + 1000 线 1:10 编码器（25 mm 轮）+ MPU6050（支持任意 3D 竖装轴映射），C / STM32Cube HAL，HSI/2 × PLL16 = 64 MHz，唯一 PlatformIO 环境 `genericSTM32F103C8`。

导航核心硬约束保持不变：

> **正段距必须先达到，再由随后确认的灰度节点授权动作。** 计数先满不能放行，位姿到达计算角点也不能授权。

---

## 0. stm32-car-lite 实车联调自查清单（上电前到极速跑圈）

请按顺序逐项打钩确认，**未完成前一项不要直接上高速度**：

### A. 上电前机械与接线检查
- [ ] **整车重心、轮距与探头前伸距**：16 路灰度杆总长 **`12 cm`**（间距 `0.8 cm`，半跨 `6.0 cm`），中心到驱动轮轴（枢轴）中心已配置为 **`17.0 cm`**（`GRAY_FORWARD_OFFSET_CM`），两轮中心间距已配置为 **`12.0 cm`**（`WHEEL_TRACK_CM`）；负压吸盘中心尽量紧贴驱动轮轴中心（或略靠前 1~2 cm），把下压力集中压在两只 `25 mm` 驱动轮上。
- [ ] **裙边离地间隙**：25 mm 轮胎底盘很低，确认裙边不顶起驱动轮（建议柔性裙边或留 0.5~1 mm 缝隙）。
- [ ] **供电与防反接**：确认电调独立从电池/大电流降压取电，避免负压满载瞬态压降把 STM32 3.3 V 拉复位；**8 位 BLHeli_S 无刷电调（固定单向）信号线接 `PA15`（A15 载板 `J18` `PWM G`，亦引出至 `J11.9`）、地线接 `GND` 共地，若电调带 BEC +5 V 红线必须退针悬空并绝缘不接**（STM32 有独立电源，严禁与板上 5 V 并联反灌）；`PA15` 复位默认呈 JTDI 内部弱上拉，**必须接 `10 kΩ` 下拉电阻到 `GND`（A15 载板 `R5` 已内置）**。**16 路灰度模块按丝印接 5 V 供电时，`As` 已改接 5 V 耐压 `FT` 引脚 `PA10`（`GPIO_NOPULL` 浮空输入）；严禁接回到不耐 5 V 的 `PA0` 等 `TTa` 引脚**。
- [ ] **灰度总线模式核对**：确认 `include/gray_bus_config.h` 中 `GRAY_BUS_MODE` 与实物接线一致：
  - `GRAY_BUS_GPIO (0)`（默认，16 路方式二 5-GPIO）：模块从左到右 **`As -> PA10`**（5 V 耐压 `FT` 数字输入）、**`S0..S3 -> PA1..PA4`**（通道 `0..15` 选择；`PA0/PA5/PB0/PB1` 空闲）
  - `GRAY_BUS_I2C  (1)`（可选，8 路）：`PA4` (SCL) + `PA5` (SDA)（独立软件 I²C，与 MPU6050 `I2C1 PB8/PB9` 物理隔离）
  - `GRAY_BUS_UART (2)`（可选，8 路）：`PA2` (USART2_TX) + `PA3` (USART2_RX)（原生硬件串口，波特率默认 `115200`）

### B. 陀螺仪竖装轴向与 3D 防拿起核对（风扇停转、车轮架空）
- [ ] **静止初始化**：小车平放赛道/桌面保持完全静止上电，观察 PC13 蓝灯常亮（代表 `imu.ready == true`；闪烁则查 `g_diagnostics.imu_init_failure_stage`）。
- [ ] **核对偏航轴 `MPU6050_YAW_AXIS` 与符号 `MPU6050_YAW_SIGN`**（关键！）：
  - MPU6050 芯片 Z 轴垂直于 PCB 平面；“反面朝前、正面朝后”竖装时，Z 轴沿车体前后，竖直偏航轴在 PCB 平面内（实车重力基线沿 X 轴，默认 `MPU6050_YAW_AXIS = MPU6050_AXIS_X`，`MPU6050_FWD_AXIS = MPU6050_AXIS_Z`）。
  - 用 SWD/DAP 观察 `g_diagnostics.imu_gyro_raw[0..2]`（分别对应 X/Y/Z）与 `g_diagnostics.heading_rad`：
    - 水平**顺时针（向右）**转动小车 90°；
    - 确认 `imu_gyro_raw[MPU6050_YAW_AXIS]` 变化最明显且远大于其余两轴（若实际是 X 轴或 Z 轴响应最大，改 `motion_config.h` 中 `MPU6050_YAW_AXIS`）；
    - 确认右转 90° 后 `g_diagnostics.heading_rad` 变为约 **`+1.57 rad`**（若为 `-1.57`，将 `MPU6050_YAW_SIGN` 取反）。
- [ ] **3D 姿态无关防拿起保护测试**：`TiltGuard` 已在启动时锁存 3D 静止重力向量基准（平装/倒装/竖装自动适配）。将小车任意方向抬起超过 `40°` 持续 `50 ms`，确认 `g_diagnostics.pitch_stop_latched == 1` 且 `stop_reason == LINE_STOP_TILT`；放平后按 START 键可解除。

### C. 编码器（WHEELTEC 1000PPR 脉冲+DIR，1:10 减速）与 25 mm 轮胎标定（架空 + 推车）
- [ ] **确认编码器模式与计数**：默认 `ENCODER_INPUT_MODE = ENCODER_MODE_PULSE_DIR (0)`（TIM1/TIM4 硬件 `TI1` 上升沿外部时钟计脉冲 + `PA9/PB7` 读 `DIR` 方向电平，零中断开销；1000 PPR × 1:10 减速 = `10000 counts/rev`；若换回传统正交 AB 相编码器可改为 `ENCODER_MODE_QUADRATURE_X2 (1)` 或 `X4 (2)`）。
- [ ] **架空手转整 10 圈标定计数**：
  - 分别手转左、右输出轮整 10 圈，读 `g_diagnostics.left_encoder` / `right_encoder` 累计增量 ÷ 10，填入 `LEFT_COUNTS_PER_WHEEL_REV` / `RIGHT_COUNTS_PER_WHEEL_REV`（电机轴 1000 PPR × 1:10 减速默认 `10000`；若装在输出轮轴约 `1000`）。
  - 往前推车确认 `distance_cm` 为**正增长**，若某轮为负则翻转 `ENCODER_LEFT_SIGN` / `ENCODER_RIGHT_SIGN`。
- [ ] **1 米直线实推复核**：把车在白线上沿直尺直线推进 `100.0 cm`，核对 `g_diagnostics.distance_cm` 误差 `< 1.0 cm`，必要时微调 `LEFT/RIGHT_WHEEL_DIAMETER_CM`（默认 `2.5 cm`）或 `ODOMETRY_DISTANCE_SCALE`。
- [ ] **实测轮距 `WHEEL_TRACK_CM`**：用游标卡尺量两只 25 mm 轮胎接地中心距（cm），更新 `include/motion_config.h` 中的 `WHEEL_TRACK_CM`（当前默认 `12.0f`）。

### D. 无刷负压风扇 BLHeli_S ESC 解锁与联锁验证（务必注意扇叶安全！）
- [ ] **信号线与 BEC 隔离**：确认 8 位 BLHeli_S 电调仅接**信号线（→ `PA15` / A15 载板 `J18` `PWM G`）**与**地线（`GND` → STM32 `GND` 共地）**；若电调自带 BEC +5 V 红线，**必须退针绝缘不接**。电机转向固定（单向运转）；如抽气方向反，直接对调无刷电机任意两相线或用 BLHeliSuite 改向。
- [ ] **上电零油门解锁**。默认 `ESC_ENABLED=1`、`ESC_PWM_HZ=400U`、`ESC_BIDIRECTIONAL=0`（BLHeli_S 单向固定方向模式）。上电瞬间 `PA15` 先在 `esc_safe_gpio_init()` 释放 JTDI（保留 SWD `PA13/PA14`）并拉低，随后立即输出 **`1000 µs`（最低油门/停转解锁）**，确认电调发出正常解锁提示音且**风扇不转**。设为 `-DESC_ENABLED=0` 时保持零油门并跳过预增压。若电调刷写了双向模式，可用 `-DESC_BIDIRECTIONAL=1` 切回 `1500 µs` 解锁。
- [ ] **单机负压在线测试**。确认扇叶安全后运行 `sh tools/esc_test.sh`，默认 `1150 µs`，支持 `1000..1400 µs` 或 `0%..40%`。脚本独立限制脉宽，兼容 400 Hz 与 50 Hz，校验 `MOTOR_STBY` 停机状态，按 `Ctrl+C` 归零至 `1000 µs` 并恢复 MCU 运行。
- [ ] **低油门也接近满转**。在电调信号输入端对共地测高电平脉宽。默认周期 `2500 µs`，停转、预增压结束、巡航、普通转弯和提速段分别约为 `1000 / 1100 / 1200 / 1300 / 1400 µs`。20% 油门对应 `1200 µs`，在 400 Hz 下占空比为 48%。脉宽能随命令改变但转速几乎相同，优先读取实际电调的 BLHeli_S 方向及 PPM Min/Max Throttle 设置，再用转速计核对。
- [ ] **发车计时与急停**。默认启扇时，收到无线 START（`g_control_request`）后预增压 **1 秒**，通过发车检查即可起步。实体 START 键先倒计时 5 秒，合计约 6 秒。倒计时期间车轮与风扇均停转。再次按键或发 STOP 可取消发车，风扇立即回到 `1000 µs`。当前固件 `AUTO_STOP_ENABLED=0`，拿起车辆不会触发俯仰停车。首次联调请先不装扇叶或做好防护。
- [ ] **起步后继续增压**。通过 `g_diagnostics.esc_precharging` 和 `esc_throttle` 核对预增压结束时油门约为 10%。比赛路径直行捕线时，起步后约 0.17 秒升至 20%。油门指令与实际负压的关系需实测。
- [ ] **振动隔离核对**：风扇开到目标油门静止压地，观察 `g_diagnostics.imu_gyro_raw` 抖动与 `pitch_deg`（应 `< 5°`），若加速度计或角速度环受高频振动污染，给 MPU6050 加薄硅胶减振垫或把 `MPU6050_DLPF_CFG` 从 `2 (98 Hz)` 降到 `3 (42 Hz)` 或 `4 (20 Hz)`。

### E. 灰度巡线、500 Hz 串级 LADRC/PD、满速前馈与高速圆弧逐级标定
- [ ] **16 路灰度扫线通断验证**：当前 `GRAY_INVERT_ENABLED = 1`（巡白线）。目标线从左到右扫过通道 0→15，确认健康通道依次响应，`position` 由 **`-7 → +7`**，且 `gray_bus_healthy == true`、`gray_channel_count == 16`。当前固件屏蔽逻辑 S9，扫线只照到 S9 时 `line_mask` 为零。若左右反向可置 `GRAY_CHANNEL_REVERSE = 1` 软件镜像，并重新核对坏路的逻辑编号。
- [ ] **确认 500 Hz 控制链路耗时与内环整定**：架空或低速（默认无风扇 `LINE_FOLLOW_SPEED_CM_S = 60 cm/s`，开风扇默认 `120 cm/s`）确认 `g_diagnostics.task_duration_us < 1700 µs`（低于 `2000 µs` 预算）、`task_timing_fault_us == 0`；默认 `STEER_INNER_MODE = 1`（500 Hz 一阶 LADRC：`LADRC_B0=6.0`、`LADRC_WC_RAD_S=28`、`LADRC_WO_RAD_S=90`、`LADRC_Z2_LEAK_PER_S=23.5`），按先调内环 `LADRC_B0 / WC / WO`（手拨车尾脉冲回正稳态不抖），再调外环二次项 `OUTER_KP1_RAD_S / OUTER_KP2_RAD_S / OUTER_EDGE_KP2_RAD_S`（直道丝滑、急弯暴力拉回且不甩尾）的顺序整定；若须切换高速 PID 内环，设 `STEER_INNER_MODE = 2`。
- [ ] **标定满 PWM 极速 `VEHICLE_MAX_SPEED_CM_S`**：直道测试测得稳态 `speed / (pwm/255)` 外推满速写入 `VEHICLE_MAX_SPEED_CM_S`（初值 `240 cm/s`），确保 `SPEED_FEEDFORWARD` 准确（且路径表 `cruise_speed` 受其上限校验）。
- [ ] **标定轻量化+负压减速度 `BRAKING_SAFE_DECEL_CM_S2`**（如启用路径模式）：跑直道弯前减速后读取 `g_diagnostics.braking_accel_min_cm_s2`，取 `0.8 × |min|` 填入 `BRAKING_SAFE_DECEL_CM_S2`（起调值 `350 cm/s²`）。如需进一步极限刹停，先架空核对反刹方向与电流后再置 `MOTOR_REVERSE_BRAKE_ENABLED=1` 与 `BRAKING_REVERSE_HARDWARE_CONFIRMED=1`。
- [ ] **逐级拉高纯巡线/过弯速度**：先用低速（`60~120 cm/s`）验证全白/全黑/斑马线 20 ms 历史陀螺航向直行穿越与单边锐角搜线，再按需启用负压并拉高 `LINE_FOLLOW_SPEED_CM_S`（`60 → 120 → 180+ cm/s`）及 `OUTER_CURVE_SPEED_REF_CM_S`。

---

## 1. 当前重构状态与边界（stm32-car-lite）

**轻量化极速抗干扰版、物理抓地三档配置与弯道控制优化状态（2026-12-01 更新）：**

- **500 Hz（2 ms）高速串级控制与陀螺零滞后接入**：控制周期固定 **`2 ms (500 Hz)`**（`CONTROL_PERIOD_MS = 2U`、`CONTROL_MAX_INTERVAL_MS = 6 ms`，在 64 MHz 无 FPU 下为实测 ~1.2~1.56 ms 的全套双环/LADRC/I²C 周期留足余量），灰度 `SENSOR_FILTER_SAMPLES = 3U`（2-of-3 多数表决滤波），轮速低通 **`10 ms`**。[`src/main.c`](src/main.c) 直接将 `imu.gyro_z_rate_rad_s` 零相位滞后送入控制内环，并在圆弧/环岛/`RECOVERING`/枢轴阻尼中全面改用零滞后 `yaw_rate_rad_s`（`bar_hold` 保留 30 ms 滤波 `turn_yaw_rate_rad_s`）。
- **转向内环（物理抗干扰核心）：500 Hz 陀螺仪角速度一阶 LADRC（首选）/ 高速 PID（备选）**：[`include/steer_control.h`](include/steer_control.h) / [`src/steer_control.c`](src/steer_control.c) 通过 `STEER_INNER_MODE` 编译期二选一：
  - `STEER_INNER_LADRC (1)`（默认）：一阶线性自抗扰控制器，二阶离散 LESO 实时观测减速带冲击、单轮打滑、侧风、负压波动及左右电机不一致性等“总扰动”并在控制步长内反向力矩抵消（1 ms 冲击测试最大偏航角 `0.0519 rad` vs 备选 PID `0.0940 rad`）。
  - `STEER_INNER_PID (2)`：500 Hz 高速位置式 PID 备选内环（与外环协同切换仅改一个宏）。
- **转向外环（巡线核心）：`C¹` 边缘增强二次项非线性 PD（严格 $I=0$）+ 前瞻纯追踪曲率前馈 + 摩擦圆限速 + 锐角渐进收紧搜线**：
  - 外环采用**二次项非线性 PD**（`OUTER_KP1_RAD_S=0.040f`、`OUTER_KP2_RAD_S=0.032f`、`OUTER_KD_RAD_S=0.0014f`，严格 $I=0$）；在 `|e| <= 3` 保持柔和抑制直道画龙，默认主参数下当 `|e| > 3` 进入外侧通道时平滑 `C¹` 接入边缘高阶增益 `OUTER_EDGE_KP2_RAD_S = 0.270f`（并允许速度放缩上限 `OUTER_CURVE_SPEED_MAX_SCALE = 2.2f`）。纯巡线模式（`PRESET_ROUTE_ENABLED=0`）在 `|position| > 1.0 && fwd > 20 cm/s` 时平滑叠加 `0.85 × blend × sign × fwd × κ_preview` 前瞻纯追踪曲率前馈，并通过 `steer_curve_speed_limit()` 按摩擦圆横向加速度 `PROFILE_LAT_ACCEL_CM_S2` 对前瞻曲率与实测曲率动态限速；速度环同步施加 `PROFILE_TRACTION_ACCEL_CM_S2` 纵向牵引加速限幅防打滑。
  - 遇到全白（`0x00` 断线/虚线）、全黑（`0xFF` 十字）或多区域（斑马线 `0x66`/`0x55` 等）干扰，冻结外环 PD 切入 `LINE_GAP_HOLD`，通过 16 槽环形缓冲锁存**进入干扰前 20 ms 的历史干净陀螺航向**；纯巡线模式（`PRESET_ROUTE_ENABLED=0`）下，若完全失线前 `120 ms / 10 cm` 内记住了有效单边急弯（`|pos| >= 3.5` 或 `steer_corner_cue_direction` 单侧偏置线索），则自动进入 `pure_corner_searching` 沿动态收紧半径（`9.5 cm` 在转角 `1.0~1.6 rad` 线性收紧至 `6.0 cm`）与摩擦圆外轮限速搜线（启用丢线停车时的边界 `40 cm / 1200 ms / 3.3 rad`，支持 120°~135° 锐角折弯并屏蔽反侧假边线），辅以 `PURE_CURVE_SLOWDOWN_MAX = 0.35` 弯道适度降速。
- **可移植物理抓地模型与三档速度配置（`SPEED_PROFILE=1/2/3`，赛道无关）**：[`include/motion_config.h`](include/motion_config.h) 内置 200 g 车重（`VEHICLE_MASS_KG=0.2`）、1~5 N 负压（`DOWNFORCE_MIN/MAX_N=1/5`）、静/动摩擦系数（`TIRE_MU_STATIC=0.75`、`TIRE_MU_KINETIC=0.55`）参数（均支持 `-D` 覆盖），提供三档编译期配置，不绑定特定赛道几何：
  - 纯巡线三档的启扇巡航油门统一为 40%。各档速度目标和抓地模型参数保留，实际下压力待重新测量。
  - 比赛路径当前启用风扇（`ESC_ENABLED=1`）。预增压 1 秒升至 10%，行驶中每秒最多改变 60 个百分点。通常直道目标 20%，入口制动、临近角点、重刹和普通转弯目标 30%。锐角第 3、4 步和旁虚线第 26、27 步从进入该段起请求 `ESC_FAST_ARC_THROTTLE`，默认 40%（1400 µs）。末段 `ROUTE_STOP_SPRINT` 回正且行驶至少 10 cm 后关闭负压。全局硬上限 40%，停车立即归零。
- **灰度总线运行时健康门控**：[`src/main.c`](src/main.c) 与 [`src/line_follow.c`](src/line_follow.c) 协同处理 `gray_driver_read()` 失败，不再静默喂给控制器缓存旧掩码：异常帧立即置 `GRAY_NONE`、禁止带总线故障 `START`，连续 `3` 帧且超过 `200 ms`（或超失线距离）直接触发保护停机（诊断 `gray_bus_healthy / gray_fault_streak / gray_fault_count`）。
- **陀螺仪满量程 `±2000 °/s` 软硬件对齐**：MPU6050 硬件配为 `±2000 °/s`（`0x18U`）+ DLPF `98 Hz (0x02U)`，软件合法角速度天花板 `MPU6050_MAX_YAW_RATE_RAD_S = 34.0 rad/s (~1948 °/s)`，消除急弯高角速度伪故障降级；[`platformio.ini`](platformio.ini) 禁用 `-flto` 避免 `SysTick_Handler` 被覆盖。
- **16 路 5-GPIO 多路复用与尺寸同步（2026-12-02）**：[`include/gray_bus_config.h`](include/gray_bus_config.h)、[`include/board_config.h`](include/board_config.h) 与 [`src/gray_driver.c`](src/gray_driver.c) 将默认 `GRAY_BUS_MODE` 切回 `GRAY_BUS_GPIO (0)` 并升级为 16 路方式二 5-GPIO 采集（`PA10=As [5V 耐压 FT]`, `PA1..PA4=S0..S3`，切道建立 `4 µs`，全帧约 `64 µs`），全链路掩码扩宽至 `uint16_t`；同步更新 [`include/motion_config.h`](include/motion_config.h) 几何尺寸：16 路传感器宽 **`12.0 cm`**（间距 `0.8 cm`、半跨 `6.0 cm`）、前伸距 `GRAY_FORWARD_OFFSET_CM = 17.0 cm`、轮距 `WHEEL_TRACK_CM = 12.0 cm`，并优化 16 路 135° 锐角线索门槛（`GRAY_CORNER_CUE_ASYM_CH = 2.5f`、`PURE_CORNER_CLEAR_CM = 5.0f`）。
- **2026 决赛预设路径** 默认 `PRESET_ROUTE_ENABLED=1`，赛道 B · `ROUTE_GRID_MODE=138`，方案 4。设 `-DPRESET_ROUTE_ENABLED=0` 可切换到纯巡线。八字出口的惯导切点、捕线判据和仿真方法见[八字入口至回程直线](#八字入口至回程直线)。
- **无刷负压风扇与灰度多模总线**。[`src/esc.c`](src/esc.c) 使用 `PA15 / TIM2_CH1`，`TIM2_PARTIAL_1` + `SWJ_NOJTAG` 保留 SWD `PA13/PA14`，适配 **8 位 BLHeli_S 固定单向电调**。信号线接 `PA15` / A15 载板 `J18` 含 `R5` `10 kΩ` 下拉、`GND` 共地，若带 BEC 红线不接。默认 `400 Hz` PWM、`ESC_BIDIRECTIONAL=0` 单向 `1000 µs` 解锁、`1000~2000 µs` 油门映射。启扇时预增压 1 秒后起步，行驶中动态调压。[`include/gray_bus_config.h`](include/gray_bus_config.h) 按 `GRAY_BUS_MODE` 四选一仅编译所选接口。
- **探头与机械初值**：探头前伸 `GRAY_FORWARD_OFFSET_CM = 17.0 cm`、16 路跨度 `12.0 cm`（半跨 `6.0 cm`）、轮距 `WHEEL_TRACK_CM = 12.0 cm`、局部 INS 滚动圆弧半径 `CORNER_ARC_RADIUS_CM = 11.5 cm`、25 mm 轮 + 1000 线 × 1:10 编码器（`PULSE_DIR` 默认 `10000` 计数/圈）、[`src/mpu6050.c`](src/mpu6050.c) / [`src/tilt_guard.c`](src/tilt_guard.c) 支持任意 3D 竖装轴映射与 3D 重力防拿起保护。

历史版本记录与原始证据见 [`CHANGELOG.md`](CHANGELOG.md) 与 [`docs/evidence/`](docs/evidence/README.md)。当前生效的工程规则见 [`AGENTS.md`](AGENTS.md)。

---

## 2. 构建与验证

```sh
pio run                                                                      # 默认构建 PRESET_ROUTE_ENABLED=1, 赛道B·九宫格138 (SCHEME=4)
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=0 -DROUTE_GRID_MODE=349" pio run  # 赛道A·九宫格349 (SCHEME=2)
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248" pio run  # 赛道B(上下对称)·九宫格248 (SCHEME=6)
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=0 -DROUTE_GRID_MODE=468" pio run  # A · 468 左图（方案 7）
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=468" pio run  # B · 468 右图（方案 8）
PLATFORMIO_BUILD_FLAGS="-DPRESET_ROUTE_ENABLED=0" pio run                    # 纯高速巡线模式 (SPEED_PROFILE=1/2/3)
PLATFORMIO_BUILD_FLAGS="-DSTEER_INNER_MODE=2" pio run                        # 备选：500 Hz 高速位置式 PID 内环
sh test/run_host_tests.sh                                                    # 主机回归，含 ASan/UBSan 和全圈仿真
sh test/run_finals_lap_tests.sh triangle                                     # 弧间跟线、制动、惯导防接管和出口横移，含屏蔽 S9
LAP_FIRMWARE=1 sh test/run_finals_lap_tests.sh smoke                         # 仅跑屏蔽 S9、关闭自动停车和独立分叉行的全圈仿真，保留主机诊断
sh test/run_finals_routes_tests.sh                                           # 决赛 8 方案合法性、镜像、468 全格仿真与 72°/180° 专项回归
sh test/run_speed_profiles_tests.sh                                          # 三档速度配置与物理抓地限速回归
sh test/run_deepseek_issues_tests.sh                                         # DeepSeek #1-#14 专项回归
git diff --check                                                             # 空白检查
```

- 主机套件使用 C11/C99、`-Werror`、ASan/UBSan，覆盖两极性、三种控制模式、三档速度配置与物理抓地限速、500 Hz 串级 LADRC/PID 抗干扰、20 ms 历史航向保持、HAL 假件、真实 IMU 驱动与故障注入。全圈仿真在八字入口和回程仍有失败，详见 [CHANGELOG.md](CHANGELOG.md)。
- 实测编译与验证结果（2026-12-05）：
  - `pio run`（当时的 `GRAY_BUS_MODE=3` 16 路 ADC、`PRESET_ROUTE_ENABLED=1`, `ROUTE_TRACK_SIDE=1`, `ROUTE_GRID_MODE=138` 方案 4, `STEER_INNER_MODE=1` LADRC）：SUCCESS，Flash **`62512 B (95.4%)`** / RAM **`7760 B (37.9%)`**；
  - `-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248`（赛道 B 上下对称 · 九宫格 248，方案 6）：SUCCESS，Flash **`54236 B (82.8%)`** / RAM **`7456 B (36.4%)`**；
  - `-DPRESET_ROUTE_ENABLED=0`（纯高速巡线模式，`SPEED_PROFILE=1`）：SUCCESS，Flash **`35872 B (54.7%)`** / RAM **`7560 B (36.9%)`**；
  - 项目源码零警告，`arm-none-eabi-nm` 已核对 `SysTick_Handler (0x0800ea94 T)` 与 `HardFault_Handler (0x0800eaa6 T)` 独立于 `Default_Handler (0x0800f020 T)`；
  - `sh test/run_host_tests.sh` 端到端全绿 PASS（含新增 [`run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh) 决赛 6 方案合法性/A-B 严格镜像/72° `bend_gate`/±180° 枢轴测试、[`run_gray_16ch_tests.sh`](test/run_gray_16ch_tests.sh) 16 路驱动与闭环套件及全套 8 路矩阵）。
- 仅 `ROUTE_NEW_ALGO_TESTS=1`（`run_turn_speed_unlock_tests.sh`）、`ROUTE_GENERATOR_CHECK=1`、`ROUTE_OLD_ENCODER_TESTS=1`、`test/run_pending_rewrite_tests.sh` 须显式环境变量开启，不在默认回归内。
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
| TIM2 ESC PWM | PA15 (`TIM2_PARTIAL_1`, CH1; `SWJ_NOJTAG` 保留 SWD)，1 µs/tick，默认 **400 Hz**（兼容 50 Hz），BLHeli_S 固定单向默认 `1000~2000 µs`（`ESC_BIDIRECTIONAL=1` 时 `1500~2000 µs`） |
| TIM1 / TIM4 编码器 | PSC=0、ARR=65535、默认 Pulse+DIR 模式（`TIM_CLOCKSOURCE_TI1` 硬件上升沿计脉冲 + GPIO 读 `DIR`，零中断），输入滤波 2 |
| 控制周期 | **2 ms（500 Hz）**，最大允许间隔 6 ms，外环/内环/速度环均使用实际控制间隔 `dt` |

晶振未知，因此不依赖外部 HSE；[ST 数据手册](https://www.st.com/resource/en/datasheet/stm32f103c8.pdf)
给出 HSI 作 PLL 输入时最高 64 MHz。
轻量化机械与标定初值（`include/motion_config.h`）：轮径 **2.5 cm (25 mm)**、轮距 **`12.0 cm`**、
轮轴到 16 路灰度杆中心 **`17.0 cm`**、16 路总宽 **`12.0 cm`**（间距 `0.8 cm`，半跨 `6.0 cm`）、圆弧半径 **`11.5 cm`**、1000 线 × 1:10 减速 `PULSE_DIR` 模式 **`10000` 计数/圈**（待 10 圈实测校准）、
`ODOMETRY_DISTANCE_SCALE=1.0`、`ODOMETRY_HEADING_SCALE=0.748`。

---

## 4. 接线方案

分配定义见 [`include/board_config.h`](include/board_config.h) 与 [`include/gray_bus_config.h`](include/gray_bus_config.h)。
传感器从左到右接口引脚依次为 **`As, S0, S1, S2, S3`**（另加电源 `VCC` 与 `GND`），通道 0→15 从车体前进方向看由左到右。

| 功能 | STM32 引脚 | 模块 / 说明 |
|---|---|---|
| 灰度电源（`GRAY_BUS_GPIO=0`，默认） | **5 V / GND** | 按模块丝印接 **5 V** 供电；`As` 必须接 5 V 耐压 `FT` 引脚 `PA10` |
| 灰度输出 `As`（最左信号） | **PA10** | 5 V 耐压 `FT` 数字量输入（`GPIO_NOPULL` 浮空输入） |
| 灰度通道选择 `S0` | **PA1** | 推挽输出（通道位 0） |
| 灰度通道选择 `S1` | **PA2** | 推挽输出（通道位 1） |
| 灰度通道选择 `S2` | **PA3** | 推挽输出（通道位 2） |
| 灰度通道选择 `S3`（最右选择） | **PA4** | 推挽输出（通道位 3）；`PA0/PA5/PB0/PB1` 空闲 |
| 灰度（`GRAY_BUS_I2C=1`，可选 8 路） | **PA4 (SCL)、PA5 (SDA)** | 独立软件 I²C，与 MPU6050 I²C1 物理隔离 |
| 灰度（`GRAY_BUS_UART=2`，可选 8 路） | **PA2 (USART2_TX)、PA3 (USART2_RX)** | 原生硬件 USART2（默认 115200 bps，非阻塞读） |
| 左轮 PWM | PA6 / TIM3_CH1 | TB6612FNG PWMA |
| 右轮 PWM | PA7 / TIM3_CH2 | TB6612FNG PWMB |
| 左轮方向 | PB12、PB13 | AIN1、AIN2；AO1/AO2 接左电机 |
| 右轮方向 | PB14、PB15 | BIN1、BIN2；BO1/BO2 接右电机 |
| 电机使能 | PB5 | STBY，由 MCU 控制，**不要固定接高** |
| 启动 / 停止按键 | PB10 | 常开按键另一端接 GND，内部上拉 |
| 左轮编码器 脉冲 A / DIR | PA8 (脉冲 A)、PA9 (DIR) | TIM1_CH1 外部时钟 + GPIO 输入（正交模式为 A/B 相） |
| 右轮编码器 脉冲 A / DIR | PB6 (脉冲 A)、PB7 (DIR) | TIM4_CH1 外部时钟 + GPIO 输入（正交模式为 A/B 相） |
| MPU6050 SCL / SDA | PB8 / PB9 | I²C1 重映射，**上拉到 3.3 V** |
| MPU6050 VCC / GND | +3V3 / GND | 模块必须兼容 3.3 V；AD0 接 GND = 0x68 |
| 状态灯 | PC13 | 低电平点亮（`STATUS_LED_ACTIVE_LOW=1`），仅指示灯、不接负载 |
| SWD | PA13、PA14 | 保留 SWDIO / SWCLK，另接调试器 GND |
| 负压无刷电调 PWM（8 位 BLHeli_S，固定单向） | **PA15 / TIM2_CH1**、**GND** | **信号线→PA15**（A15 载板 `J18` `PWM G` 或 `J11.9`；`TIM2_PARTIAL_1` + `SWJ_NOJTAG` 保留 SWD `PA13/PA14`，400 Hz PWM，单向 `1000 µs` 解锁 / `1000~2000 µs` 油门，需保留 `10 kΩ` 下拉电阻 `R5`）、**地线→GND 共地**、**若带 BEC +5 V 红线不接**（退针绝缘）；转向固定，反风向对调任意两相线或 BLHeliSuite 改向 |

- `PA9` 已给左编码器、`PA10` 已给 5 V 耐压灰度 `As` 输入，`PA9/PA10` 不再作为 USART1 接线。
- 引脚极性：[`include/board_config.h`](include/board_config.h) 定义 `MOTOR_LEFT_FORWARD_IN1_HIGH=0`、`MOTOR_RIGHT_FORWARD_IN1_HIGH=1`；
  [`include/motion_config.h`](include/motion_config.h) 定义编码器 `ENCODER_LEFT_SIGN=1`、`ENCODER_RIGHT_SIGN=-1`（两者必须同时成立，否则速度环判反向/堵转）。
- 5 V 灰度模块电平说明：`PA10` 为 STM32F103 5 V 耐压 `FT` 引脚，必须保持 `GPIO_NOPULL`（不可启用内部上拉）；`S0..S3`（`PA1..PA4`）为 STM32 3.3 V 推挽输出，直接驱动 5 V 多路开关高阻地址脚。绝大多数模块可正常识别 3.3 V 高电平，但严格按 74HC4067 最坏情况 $V_{IH} = 0.7 V_{CC} = 3.5\text{ V}$ 计算时余量较窄——若实测发现高编号通道切换异常或串扰，可验证模块在 3.3 V 供电是否稳定或为 `S0..S3` 增加 3.3V→5V 电平转换；另外若日后改用方式一 ADC 采集（占用非 5 V 耐压的 `PA0`），必须在 `As → PA0` 间加电阻分压（如 `10 kΩ + 15 kΩ` 将 5 V 降至 3.0 V）。
- WHEELTEC 1000PPR 编码器 GH1.25-6PIN 线序（从左到右 1→6）：
  **1 电机+**、**2 编码器电源正极（3.3–5 V，推荐接 3.3 V）**、**3 脉冲计速脚 A（接 PA8 / PB6）**、**4 方向引脚 DIR（接 PA9 / PB7）**、**5 编码器电源负极 GND**、**6 电机-**。
  注意 1/6 脚电机极性与旧霍尔编码器相反，插拔插头后**先架空手转**核对 `left_encoder/right_encoder` 计数及电机转向。
- 供电：电池 12 V / 1200 mAh；A10 设计 `J13 → F1 → D1 → TPS54302/L1 → VM ≈ 5.077 V → TB6612`，
  `VM → R4(0 Ω) → 核心板 +5V`。**禁止把 VM 调到 7.4 V**（会经 R4 串到核心板）。

---

## 5. MPU6050

- `MPU6050_ENABLED=1`：优先 IMU 航向；初始化失败不阻塞 START，降级到编码器轮差。
- **任意 3D 轴映射**（`include/motion_config.h`）：
  - `MPU6050_YAW_AXIS`（`0=X / 1=Y / 2=Z`）与 `MPU6050_YAW_SIGN`（`+1 / -1`，右转为正）；
  - `MPU6050_FWD_AXIS` 与 `MPU6050_FWD_SIGN`（纵向加速度轴）。
  - 竖直立装（反面朝前、正面朝后）时，垂直 PCB 的 Z 轴指向车体前后（`FWD_AXIS=2`），竖直偏航轴在 PCB 平面内（默认 `YAW_AXIS=1 (Y)`，上电务必按 §0-B 手持右转核对 `g_diagnostics.imu_gyro_raw[0..2]`）。
- 初始化：先读 `WHO_AM_I=0x68`，**`±2000 °/s`**（`0x18U`）、DLPF **`MPU6050_DLPF_CFG = 2 (98 Hz)`**、1 kHz 输出；软件合法角速度上限 **`MPU6050_MAX_YAW_RATE_RAD_S = 34.0 rad/s (~1948 °/s)`**，防止高速急弯触发伪失效降级；
  待机下（**电机与负压风扇均停转**）每窗 32 样本读 `0x43` 六字节三轴陀螺估选定偏航轴零偏并锁存 3D 静止重力向量基线。
- 运行期**每周期只发一次** `0x3A` 起 15 字节 burst（`burst[0]`=状态、`burst[1..14]`=三轴加速度+温度+三轴陀螺）；`MPU6050_I2C_TIMEOUT_MS=2`。
- 采样状态 `imu_sample_state`：0 `OK` / 1 `STALE` / 2 `FAULT_I2C` / 3 `FAULT_DATA`。
  `STALE` 保持上一帧航向与角速度 `gyro_z_rate_rad_s` 不降级；I²C 连续 `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级；
  连续 `MPU6050_STALE_TIMEOUT_MS=100` 无新样本升级为停摆；数据非法当帧降级并清零 `gyro_z_rate_rad_s`。
- **3D 姿态无关防拿起保护** `MPU6050_PITCH_STOP_ENABLED=1`：实时滤波重力向量相对静止基准偏角 `> 40°` 连续 `50 ms` 置俯仰锁存，开启自动停车时进入 `LINE_STOP_TILT`（平装/倒装/竖装全自动适配）；加速度模长不在 `0.70g~1.30g` 的采样不计时。
- 编码器降级航向：`turn = (Δl − Δr)/WHEEL_TRACK_CM × 0.748`。
  重新标定：读 `turn_exit[i].handoff_turn_rad` + 量车体实际角 → `新系数 = 当前 × A/(handoff×180/π)`。
- 未实现运行期自动切回 IMU（见 §1）。

---

## 6. 采样与位置语义

```c
// include/control_config.h
#define GRAY_INVERT_ENABLED 1   // 0：巡黑线（line = raw）；1：巡白线（line = 1 - raw，当前）
#define FLOOR_SEAM_FILTER_ENABLED 0
#define AUTO_STOP_ENABLED 0       // 当前 PlatformIO 运行期自动停车总开关
#define LOST_LINE_STOP_ENABLED 0  // 总开关开启时可单独控制丢线停车
```

| 配置 | GPIO → 目标线 | 目标线电平 | 背景电平 |
|---|---|---|---|
| `GRAY_INVERT_ENABLED=0`（巡黑线） | `line[i] = raw[i]` | 黑色 1 | 白色 0 |
| `GRAY_INVERT_ENABLED=1`（巡白线，当前） | `line[i] = 1 - raw[i]` | 白色 0 | 黑色 1 |

原始 `raw[i]` 白色 = 0、黑色 = 1（深蓝底预期为 1，须用真实材料确认）。极性只在传感器层转换，
之后统一以 **1 表示目标线**；`white_count` 字段名保留，含义是“目标线路数”。

当前 `platformio.ini` 以 `GRAY_IGNORE_S9=1` 忽略 16 路阵列的逻辑 S9。只有 S8、S10 同时看到目标线时，分类器才把两侧视为连续。S9 的读数仍保存在原始诊断中，参与控制的亮位、路数和质心都排除 S9。其余 15 路全亮仍按全排横线处理。修复硬件后，将该编译参数设为 `0` 并重编译。

**屏蔽 S9 时的失线速度**。白线只落在 S9 上和真正离线都会使目标掩码为零。灰度总线健康时，16 路编码器普通巡线按原航向保持策略行驶，沿用上一帧较高的轮速目标作为上限，取消额外的失线限速。直道匀速时保持原速，加速中失线时暂停提速，回线确认期间也保持这一上限。连续 3 帧可靠窄线后恢复正常调速。航向纠偏仍可降低内轮目标，弯前制动仍可降低两轮目标。

当前普通失线停车已关闭，**真正脱线也可能持续高速行驶**。发车捕线、纯巡线急弯搜索、灰度总线异常、路径窗口和末圈冲刺全丢线停车沿用各自规则。单独失线不会直接触发 24 cm/s 的故障接管。若一直缓行，查看 `g_diagnostics.bypassed_stop_reason` 和 `route_failure`，人工 STOP 会清除前者。

| 通道（16 路，归一化位置） | bit 0 (最左) | … | bit 7/8 (中心) | … | bit 15 (最右) |
|---|---|---|---|---|---|
| 权重 | `-7.0` | `[-91/15 .. -7/15]` / `[+7/15 .. +91/15]` | `-7/15, +7/15`（均值 `0`） | … | `+7.0` |

（兼容 8 路 I²C/UART 模式时：`S0..S7` 权重为 `[-7, -5, -3, -1, +1, +3, +5, +7]`。）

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
单区域宽度上限：16 路下编码器模式 `12` 路、PWM 模式 `14` 路（8 路兼容模式下分别为 `6` 路 / `7` 路），超宽按歧义。**可靠单一区域**进入**外环二次项非线性 PD**（无积分项 `I=0`，默认参数下 `|e| > 3` 平滑接入边缘增强曲率 `OUTER_EDGE_KP2_RAD_S = 0.270f`）输出期望角速度 $\omega_{\text{ref}}$ 给 **500 Hz 内环 LADRC / 高速 PID**；全白（`0x0000`）/ 全黑（`0xFFFF`）/ 多区域斑马线立即冻结外环并切换**进入干扰前 20 ms 历史陀螺航向保持**（`LINE_GAP_HOLD`）笔直冲过，直至连续 `LINE_CONFIRM_SAMPLES=3` 帧稳定恢复窄线；纯巡线模式（`PRESET_ROUTE_ENABLED=0`）下若入白前记住了单边急弯，自动按动态收紧半径（`R = 9.5 → 6.0 cm`）与摩擦圆外轮限速圆弧搜线找回新直道。3 帧逐路 2-of-3 多数滤波后再做分类（500 Hz 下约 `4 ms` / 2 帧延迟）；若灰度总线读取失败，控制器立即屏蔽旧缓存掩码。

**九宫格出口与虚线三弯（第 24～27 步）**。四种格内走法共用第 24～32 步，只按赛道 A/B 镜像。以 A 侧为例，第 23 步 138 右转 45°、349 左转 45°，随后都进入第 24 步右弯。到角时按出口方向的里程投影补偿下一段原点。入弯姿态、轮速和侧滑会影响补偿后的段距，首弯需同时看实线和横臂。16 路位姿模式在上一步到角后计算段距原点，`dash_ins_armed` 置位后才允许惯导兜底。A 侧先守右、再守左两次，B 侧镜像。三个弯半径均为 14 cm。

| 步号 | 巡航目标（cm/s） | 关扇弯速（cm/s） | 启扇弯速（cm/s） |
|---|---:|---:|---:|
| 25 | 195 | 73 | 105 |
| 26 | 234 | 96 | 132 |
| 27 | 234 | 96 | 126 |

- 第 25 步用 53 cm 规划减速，扣除 23 cm 前瞻后，段距 30 cm 开窗。已建立离口原点时，横臂须为单区至少 7 路、转向侧外六路全亮且非全排。30～40 cm 前段还须先有近期单区居中实线（250 ms 内、1.5 cm 内），再连续确认横臂 4 帧且位移至少 0.15 cm。候选期间逐帧复核横臂，中心记忆到期不打断连续确认。40 cm 起按原强横臂 2 帧、0.05 cm 确认。未建立原点时仍需灰度，超过 69 cm 未确认则报窗口故障。
- 第 26 步从 59 cm 起接收灰度证据。第 27 步已建立离口原点时，仅在 [110, 113) cm 增设早到横臂识别。中心两路和转向侧外六路须同时亮，亮线总数至多 10 路，连续 4 帧且位移至少 0.15 cm。未确认则从 117 cm 起判断，断线、全排不能提前授权。117 cm 起连续无线（健康总线的 `GRAY_NONE`）允许按惯导确认。仍须位姿有效、相对出口轴偏差 ≤0.42 rad，并通过连续帧与位移检查。门槛前的无线帧不计入确认。
- 虚线第 25～27 步已建立离口原点（`dash_ins_armed`）时，三段里程兜底分别为 61.6（启扇 59.6）、66、126 cm。仍检查总线、航向、多帧和位移。只有开启自动停车时才检查 2 cm 确认窗口。无线时维持航向，不刷新可靠位置。
- 按守线侧选择 2～4 路实线质心。第 26 步已建立惯导原点且处于 FOLLOW 时，控制层也接受灰度分类器选中的 5～6 路连续带。该带须触及中心四路、质心在守线侧且观测有效。只用选中带纠偏，不合并旁边的虚线，不改变节点授权证据。出弯 20 cm 内允许用出口投影辅助重捕。每帧以当前航向加 `0.10 rad × 位置` 纠偏。上一弯由惯导确认且位置绝对值不超过 0.5 时，改用出口轴为基准。目标始终限制在出口轴 ±0.42 rad。
- 出弯对正后，最后可靠位置向守线侧偏出 2 个权重单位再失线时，按出口轴加 `0.08 rad × 最后可靠位置` 回线，避免平行偏走。偏角不累加，不刷新可靠位置或失线预算。触及中心的宽带最多保速 60 ms 或 8 cm，连续 3 帧可信实线恢复纠偏。
- `sh test/run_finals_lap_tests.sh last_arm` 在末弯段距 104 cm 时将仿真轮轴置于角点前 23 cm，控制器里程不变。109～112 cm 注入 0xFDC0 或镜像，之后无线至确认。要求 [110, 111) cm 确认且完成八字和全圈。位置偏移为仿真假设，分厘米合并掩码不能还原逐帧观测。
- `sh test/run_finals_lap_tests.sh last_gap` 在第 27 步从 114 cm 起持续遮挡至确认，检查段距在 [117, 118) cm 内授权，并继续检查八字和终点停车。单独的 DAP 回放用分厘米掩码合成采样，覆盖 A/B 两侧及无原点、总线故障、过大航偏和单帧无线。
- `sh test/run_finals_lap_tests.sh shifted` 在段距 27 cm 将仿真轮轴置于距首弯角点 22 cm 处，保留控制器里程。要求 30～35 cm 内确认，第一、二弯间车轴朝长直线方向的横偏小于 6 cm。该场景只模拟横臂早到，不能从中反推实车滑移量。
- `sh test/run_finals_lap_tests.sh early full blind` 分别检查提前遇到真角、常规全圈和遮挡。提前遇角仿真在段距 36 cm 时将车轴移到距角点 22 cm 处，不改变控制器里程。要求 40～44 cm 内确认，第一弯至第二弯车轴向终点直道一侧越过实线中心不足 6 cm。该值是仿真验收条件，不能据此判定实车比赛合规。
- `sh test/run_finals_routes_tests.sh` 覆盖 A/B 镜像掩码和第 24～28 步滚动仿真。仿真假定虚线每 3 cm 亮、3 cm 空，常规线距 4.5 cm，加扰时缩到 3 cm 并遮掉部分实线。上述阈值仍需实车核对。

**16 路位姿巡线的单通道缺口**。一条窄线中间有一路漏白时，探头仍可能看到两个相邻区域。例如 `0x0580` 的 S7、S8、S10 亮，S9 暗。普通 `ROUTE_FOLLOW` 下，若总线健康、近期有可靠位置、未锁横线或选边，连续 3 帧在同一路出现缺口，且每帧满足以下条件，控制器按补齐后的窄线中心纠偏。

- 仅有两个区域，4 路范围内亮 3 路，至少一路在 S6～S9。
- 补齐后的位置与最近可靠位置相差不超过 2 个权重单位。以 `0x0580` 为例，控制用位置约为 +0.93。

确认后，同一缺口退化为 `0x0500` 这类隔一位的两个亮点时，最多沿用 2 帧。随后需要重新确认。补线期间基础速度受 `AMBIGUOUS_SPEED_CM_S` 限制。诊断和路径判断保留实际掩码，补出的中心不参与发车、路口授权、离口确认或干净航向记录。启用丢线停车时，位姿模式下无线和持续歧义上限为 30 cm / 2 s。

当前 PlatformIO 固件设置 `AUTO_STOP_ENABLED=0`。**仅末圈第 32 步冲刺段独立启用全丢线停车**。总线健康且滤波后目标掩码为零（`GRAY_NONE`），连续至少 3 帧且从首帧前进至少 5 cm 才锁停。第 31 步的无线不累计，横杠、残留目标线、总线故障或采样中断会重置确认。已捕线且首个无线帧已过终点门禁时按完赛停车，否则按 `LINE_STOP_LOST` 停车，不发完赛回调。普通丢线、三角形出口和路径恢复超限继续捕线，A/B 赛道八字捕线超限后转入回程直线。

**当前固件在惯导期间禁止 24 cm/s 接管**。跨 U、三角形两弧和弧间斜线、已建立原点的虚线段、八字惯导、横线保持、动作执行、离口及出弯对准均按路径阶段控制。即使弧间显示 `LINE_TRACKING`，也会清除旧接管请求。瞬时控制输入或非堵转速度反馈异常只撤当帧输出，有效反馈恢复后继续原阶段。

**`AUTO_STOP_ENABLED=0` 时，惯导动作授权后不等待实测轮速下降，不因超时、超距、错向或过转而中断。** 弯前速度包络和速度闭环仍按表速调节。若角度反馈持续错误、车轮打滑或车身偏离，车辆可能持续前进或转弯。无效路径表和非法位姿仍不能执行。开启自动停车可恢复入口轮速检查和各阶段的故障判定。

其他阶段的路径失败、普通 STOP 行完赛、控制输入或速度环计算故障仍允许在有效反馈恢复后转为 24 cm/s 低速接管。灰度总线故障仍屏蔽旧读数，时序和俯仰仍记录，反向反馈取速度绝对值进入速度环。堵转锁停、外部 STOP、初始化失败和 CPU/看门狗失效的硬件停转独立生效。

---

## 7. 导航：授权、证据、几何（`PRESET_ROUTE_ENABLED=1` 时生效）

### 7.1 授权链路

- 门禁：`d + ROUTE_GATE_LOOKAHEAD_CM − origin ≥ segment_length_cm`，
  `ROUTE_GATE_LOOKAHEAD_CM = GRAY_FORWARD_OFFSET_CM(17.0) + GRAY_SENSOR_HALF_SPAN_CM(6.0) = 23.0 cm`（按 16 路探头最外通道计，不是轮轴里程；8 路模式为 `17.0 + 3.85 = 20.85 cm`）。
- 门禁未达的节点**只计数、直行通过**；`segment_length_cm == 0` 的行按 `junction_count` 授权且禁止位姿交棒；
  `junction_count == 0` 只看距离；两者同时 0 → 表非法。`15°–90°` `CUSTOM_TURN` 在段距门禁后支持 `bend_gate` / `bend_deflected` 无岔路纯弯触发（覆盖 `45°` 倒角与 `72°` 五边形折角）。
- 距离达到即置 `search_pending`，速度封到入口上限直到路口出现（不停车，但可能长距离低速爬行）。
- 当前固件授权后按 `turn_speed` 执行动作。开启自动停车时，实测轮速超过入口上限才进入 `ROUTE_BRAKING`（双轮目标为 0）。普通 STOP 行仍检查轮速。

### 7.2 节点证据

| 证据 | 门槛 |
|---|---|
| 强候选（中心 + 同侧 ≥2 路） | 3 帧 / 0.10 cm；目标 LEFT/RIGHT 同侧强中心分支可 2 帧 / 0.05 cm |
| 弱候选（2~3 路 L 形、中心 ≥2 路 + 独立外侧区） | 4 帧 / 0.15 cm，单区 ≤3 路 |
| 三块以上区域 / 双侧桥接 / 外侧单边弱证据 | 拒绝 |
| 候选超时 | 普通候选 100 ms，关闭自动停车时惯导段不按超时中断。采样间隔超过 `CONTROL_MAX_INTERVAL_MS`（6 ms）需重新确认。 |
| 中心记忆 | 250 ms / 1.5 cm |
| 计数锁定 | 单次计数；离口 50 ms / 2 cm 才重新武装 |
| 横移抑制 | ≤2 权重/帧的横向滑动不单独计数（`EDGE`、≤3 路 `CENTER_BRANCH`）；连续 3 帧中心解除 |
| 4 路及以上中心分支 | 不套横移锁存，恢复多帧/位移强候选 |

**已移除电子元件（电阻/三极管/电池极板）放行特例**：`JUNCTION_EVIDENCE_SEPARATED` 要求中心两路至少一路有效 `(line_mask & 0x18) != 0`，斑马线/双平行线不再计为路口；
`passing_junction = !route_target_ready(...) && !bar_marks_corner(...)`。

### 7.3 统一过弯几何

| 类型 | 识别 | 过弯方式 |
|---|---|---|
| **主模式：局部 INS 滚动圆弧** | `corner_arc_enabled = true` | 确认路口瞬间锁存局部 INS 锚点，按单步 `arc_radius_cm`（`0` 用全局 `CORNER_ARC_RADIUS_CM = 11.5 cm`，九宫格用 `CORNER_ARC_GRID_RADIUS_CM = 9.5 cm`）检查最小直道 `2·R·tan(|target|/2) + 4 cm`（后继为局部 INS `HEXAGON_R` 时豁免，不满足时置 `arc_disabled_reason`），滚动圆弧切入（含制动滑过 `E` 的重锚/降级枢轴处理、单调 `arc_progress_rad` 及小半径 `max_diff_ratio` 保护），内轮全程正转，统一通过 `route_corner_arc_settle_rad_r()` 收尾并回退下段原点 `extra_out` |
| **备用：紧凑切点枢轴** | `corner_arc_enabled = false` | 确认后直走表内 `turn_approach_cm`，由 500 Hz 枢轴角度 PID（`steer_pivot_pid_update()`，`KP=380 / KI=50 / KD=7.5`）收敛到设定角，再切入带 `±1.4°` 双向对齐守卫的 `ROUTE_CLEARING` |

### 7.4 全排横线保持（`bar_hold`）与干扰穿越

滤波后 `line_mask == 0xFF`（或门禁前 ≥4 路分支）首帧锁航向+里程，暂停外环 PD，按本行 `turn_approach_cm` 直走（仅非圆弧行生效）；角点横杠封到 `turn_speed`，非角点中段保持只锁航向不封速。已删除旧赛道的虚线行/R25 宽线/短连接/搜口特例。

### 7.5 速度与包络

| 量 | 值（源码 `include/motion_config.h`） |
|---|---|
| 纯巡线三档速度配置（`SPEED_PROFILE=1/2/3`，`PRESET_ROUTE_ENABLED=0`） | 巡线/保持目标，单位 cm/s。稳定版（默认）关扇 100/80、启扇 120/100。快速版关扇 125/100、启扇 150/120。极速版关扇 145/115、启扇 165/140。启扇均为 40%。 |
| 段内巡航（所有正段距行） | 直接按表内 `cruise_speed` 执行（已移除 `≤ 70 cm` 强制降到 `60 cm/s` 钳位） |
| 弯前包络 | `base ≤ sqrt(v_entry² + 2·300·d)`，末 `4 cm` 限至入口速度。进入包络或圆弧收尾时激活 `decel_engaged` 连续线性撤除共模前馈 |
| 入弯上限 / 转弯外轮 / 滚动圆弧 / 环岛圆弧轴速 | 表内 `turn_speed`（≤ `WHEEL_TARGET_MAX_CM_S`） |
| 出弯 CLEARING 与提速 | 非圆弧 `min(turn_speed, 70)`，滚动圆弧保持 `turn_speed`。圆弧离口后若仍未捕线，下一段 FOLLOW 继续用有效角点和出口航向纠正横偏，对准或开始下一动作时释放角点。对准前按 `280 cm/s²` 缓升，对准后按 `950 cm/s²` 提速 |
| 通过型节点 | 不再额外降速或置 `post_turn_slow` |
| 满速 / 前馈 | `VEHICLE_MAX_SPEED_CM_S = 240 cm/s`（初值，待 25 mm 轮实测）、`255/240` |
| 单轮天花板 | `WHEEL_TARGET_MAX_CM_S = 500 cm/s`（路径表 `cruise_speed` 校验 `<= min(240, 500)`） |

目标是规划值，不是实测值；降目标不等于已降速。

### 7.6 丢线与恢复

前三项失线停车需要同时开启 `AUTO_STOP_ENABLED=1` 和 `LOST_LINE_STOP_ENABLED=1`。灰度总线故障停车及惯导动作、离口的超时超距中断仅在开启自动停车时生效。

| 场景 | 界限 |
|---|---|
| 普通 FOLLOW / 未确认候选 | 400 ms / 15 cm（`INTERFERENCE_MAX_DISTANCE_CM = 15.0f`）→ `LINE_STOP_LOST` |
| 纯巡线单边脱线急弯搜索（`PRESET_ROUTE_ENABLED=0`） | `1200 ms / 40 cm / 3.3 rad`（半径 `9.5 → 6.0 cm` 渐进收紧） |
| 位姿模式直行 / `bar_hold` 期间（路径已接管的惯导段除外） | 2000 ms / 30 cm；`line_mask==0` 无条件 arm |
| 灰度总线硬件故障 | 连续 3 帧且 `>= 200 ms` 或超失线距离 → `LINE_STOP_FAULT` |
| 普通 EXECUTING / CLEARING | 启用自动停车时按阶段时距检查，允许恢复的故障转 `RECOVERING` |
| 图形单次恢复 | 12 cm / 1200 ms，每次动作一次 |
| `RECOVERING` | 从最后 3 帧可靠窄线起 1200 ms / 12 cm，≤16 cm/s |
| 离口边界 | 1500 ms / 20 cm |
| 动作超时 | 90° = 3000 ms；`STRAIGHT` = 4500 ms |

普通动作的 EXECUTING/CLEARING **不因失线直接停车**；到角无线不自动成功、不豁免角度与出口证据。
位姿模式 FOLLOW 由**外环非线性 PD + 500 Hz 陀螺内环**控向；`STOPPED` 不自动恢复；`ROUTE_AUTO_RESUME_ENABLED` 保留但始终拒绝。

### 7.7 自动停车开启时的保护

编码器计数跳变、确认反向、速度 PID、输入非法、控制时序和俯仰锁存均可触发停车。堵转检测和看门狗独立于软件自动停车开关。
反向反馈左右独立确认（50 ms 或 0.1 cm；-5 cm/s 立即锁存），确认期间只撤输出、不进 `STOPPED`。

---

## 8. 控制周期、编译标志与计时保护

固定 **2 ms（500 Hz）**（`CONTROL_PERIOD_MS = 2U`），控制律用实际 `dt`。单次间隔 `> 6 ms` 时本周期无有效控制输入，启用自动停车时锁存停车。计算耗时用 DWT（1/64 µs）写入
`task_duration_us`：**单周期 `≥ 2000 µs` 只记录**，连续 2 周期超预算或单次 `>= 4000 µs` 报告故障，启用自动停车时锁存 `LINE_STOP_FAULT`
（只在受控行驶时 arm；单次 2 ms I²C 重试超时不会误触发）。触发值写 `task_timing_fault_us`，IDLE/STOPPED 只留峰值 `task_overrun_peak_us`。
`platformio.ini` **禁用 `-flto`**（GCC 7.2.1 下 `-flto` 会导致 `SysTick_Handler` 等中断向量落入 `.weak Default_Handler`）。IWDG 只作卡死复位退路。

PC13 灯：`gyro_ok = imu.ready && heading_source == HEADING_IMU`；常亮 = 仍用 IMU，250 ms 闪烁 = 陀螺仪异常。
SysTick 只做 1 ms 计数 + 置标志，判定与相位在控制循环 `status_led_update()` 非阻塞推进，
**中断里不读 I²C、不驱动 GPIO**。

---

## 9. 路径表（默认 `PRESET_ROUTE_ENABLED=1`，2026 决赛正式赛道）

`src/route_table.c` 内置 **2026 决赛正式赛道（840 × 280 cm）** 上下对称 A/B 双赛道 × `138 / 349 / 248 / 468` 四种 45° 菱形 3×3 九宫格走法，共 8 套 33 行路径表，另有方案 0 纯巡线占位表。第 0～1 步为起点直角弯和回正，第 2 步跨过 U 型阶梯 60 cm 缺口，第 3～5 步为三角形惯导双弧和捕线。入格 `[6]` 关扇 94、启扇 100 cm/s，出格 `[23]` 80 cm/s，九宫格 `[7..22]` 半径 9.5 cm，关扇 67、启扇 92 cm/s。第 24 步弯速关扇 80、启扇 90 cm/s，第 25～27 步半径 14 cm，速度见虚线三弯。右侧八字 `[28..31]` 入口授权后用惯导过枢轴和三弧，两侧回程均先捕线再冲刺，末段 `[32]` 回正后关闭负压，目标 240 cm/s。

A138、A349、A248、A468、B138、B349、B248、B468 共用第 0～5 步和第 24～32 步，转向按 A/B 镜像。第 6～23 步按方案选择九宫格入口、格内路径和出口。每次编译由 `ROUTE_TRACK_SIDE` 和 `ROUTE_GRID_MODE` 选定一条路线。

第 0 步将起点两个同向 45° 倒角合为一次 90° 滚动圆弧。探头到位后由斜边同侧灰度连续确认。启扇轴速目标 95 cm/s、半径 14 cm、角点前瞻 22 cm，关扇分别为 80 cm/s、17 cm、23 cm（未屏蔽 S9 时 24 cm）。屏蔽 S9 时，若起点实线切向与航向相差超过 0.06 rad 且小于 0.20 rad，取两者均值作为入弯基准，减少跨 U 的横向偏移。第 1 步沿出口轴回正，离弧至少 2 cm 且连续 3 帧航向误差 ≤0.06 rad 后进入第 2 步。

第 2 步跨 U 直行按轴速加减转向半差。轴速上升斜率关扇为 825 cm/s²，启扇为 1425 cm/s²。目标上限关扇 200、启扇 240 cm/s。航向保持输入的角误差关扇放大到 3 倍、启扇为 2 倍。

**三角形连续圆弧（第 3～5 步）**

下图保留提前入弧和提速前的轨迹，当前目标见表。

![A 赛道三角形惯导仿真轨迹](docs/triangle-ins.svg)

A 赛道连续左转，B 赛道镜像右转。X 前直线确定惯导基准。两段圆弧按惯导行驶，首弧前和两弧之间用可靠窄线纠偏。陀螺仪提供累计航向，编码器提供里程。两弧的航向误差增益关扇为 20、启扇为 26。限制两轮半差变化率，减少突然入弧时的横滑。

| 配置 | 跨 U 目标速度 | 三角形直线 / 弧内峰值目标 | 弧间直行 | 半差变化率上限 |
|---|---:|---:|---:|---:|
| `-DESC_ENABLED=0` | 200 cm/s | 71 / 99.4 cm/s | 24 cm | 220 cm/s² |
| 当前启用负压 | 240 cm/s | 90 / 126 cm/s | 22.5 cm | 600 cm/s² |

跨 U 捕线后重新计距，第 3 步制动包络不再扣除上一弯的 12 cm 轮距，减速位置后移 12 cm。240° 和 120° 两弧启扇入弧目标 90 cm/s，进度达到 55% 后请求峰值，轴速上升限幅 260 cm/s²。关扇分别为 68 cm/s、75%、350 cm/s²。弧间直行和出口捕线仍按原表速执行。

16 路跨 U 进入三角形前，除原有单区窄线外，累计见到至少 3 帧无线且从入口走满 50 cm 后，连续 3 帧相同的双区窄带（连续四路中仅内部一路缺失，触及 S6～S9）也可确定捕线原点。换掩码重新计帧，仅用于这次离口。

1. 第 3 步 `ROUTE_LINE_ARC` 从 U 后捕线点计距。16 路下 73 cm 减去探头前瞻 23 cm，在 50 cm 后连续 3 帧确认直线、位移至少 0.10 cm 时锁航向。单区窄线允许略偏心，连续四路中漏掉内部一路的窄带也可用于接管。屏蔽 S9 时，仅 S8 亮的有效单区也可接管，须连续至少 3 帧且从首帧前进至少 1 cm。该单路不用于 X 校正或弧前灰度纠偏。
   接管后至起弧前，16 路探头距当前 X 估计点超过 10 cm 时，单区 2～5 路实线按 `基准航向 + 0.08 rad × position` 纠偏，并在 X 前更新来线掩码。X 附近、失线、宽线或多区时立即回到基准航向。修正量不累加，两弧的目标角保持不变。
2. 用跨 U 起点里程加 144.4 cm 估计探头扫到 X 的位置。16 路关扇时，若跨 U 入口到捕线的轮计距离不足 62 cm，按差值的 1.5 倍将预计点提前，最多 5 cm。预计点前后 7 cm 内，来线保留至少两路、同侧外缘新增至少两路，连续 4 帧且位移 ≥0.15 cm 时校正一次。屏蔽 S9 时，晚确认最多将 X 后移 1.5 cm。没有分叉信号就沿用预计点。从预计或校正后的 X 起，关扇再走 38.5 cm（未屏蔽 S9 时 38 cm）、启扇再走 39.5 cm 切入 240° 圆弧，半径分别为 15.2、14.9 cm。
3. 第 4 步 `ROUTE_HEXAGON_R` 在斜白线上连续 3 帧见到无分支、1～4 路有效单区时，按质心向白线一侧修正首弧出口航向。每单位位置关扇修正 0.03 rad、启扇 0.05 rad，上限 ±0.20 rad。修正不累加，遇到宽线、多区、失线或总线故障立即沿原出口轴行驶。弧间轮速半差限制在当前直行速度指令的 25% 以内。达到表内段距后以原出口轴为基准走半径 14.43 cm 的 120° 圆弧。两弧累计航向为 ±360°。
4. 第 5 步 `ROUTE_INS_EXIT` 沿出口方向回正至少 18 cm，航向误差 ≤0.12 rad 且连续 3 帧单区无分支窄线（16 路时 2～6 路）才恢复巡线。启用 S9 屏蔽时，只剩 S8 或 S10 的单路窄线也可计入，切换到无重叠的相邻单路时重新计帧。第 6 步以捕线点为里程原点，表内段长 100 cm。

锐角和八字出口的惯导横偏修正限于半轮距（`WHEEL_TRACK_CM / 2`，当前 6 cm）。目标为轮轴中心对准白线。该限幅约束控制输入，实车仍会受惯性和侧滑影响。

锐角首弧起转时，沿首弧外法向平移 27.4 cm 建立出口直线参考点。第 5 步借助陀螺航向差和探头前置距离，将单区 1～4 路有效窄线的偏位换算到轮轴。没有可用窄线时按局部惯导投影。出口前 22 cm 内横偏超过 3 cm 才按 0.075 rad/cm 修正目标航向，最大 0.45 rad，随后保持出口切向。航向增益 140、角速度阻尼 3，原捕线和失线门槛保留。

当前固件在弧间慢走超过 2 s 仍继续跟线，走满段距后即使超过原窗口 10 cm 也执行第二弧。`follow.bypassed_stop_reason` 应为 `LINE_STOP_NONE`。只有开启自动停车时才按原时距窗口报 `ROUTE_FAILURE_WINDOW`。

末弧后 30 cm 或 2 s 仍未捕线时，开启丢线停车会触发 `ROUTE_FAILURE_EXIT_LOST`，关闭时继续执行第 5 步捕线。灰度总线故障期间始终屏蔽旧掩码。DAP 可读 `follow.route.triangle_x_cm`、`triangle_x_corrected` 和 `node_mask_by_cm[0..47]`，最后一项按段距 64～112 cm 每厘米记录接管后、起弧前滤波掩码的按位或，未采样区间也为零。

**九宫格连续转弯（第 6～23 步）**

- 16 路下，常规路口门禁在段距 77 cm 打开。尖端漏采后若 Y 形两臂已经分开，另从段距 83 cm 起识别双区。要求最近 8 cm 且 250 ms 内有连续中心线，左右外侧各至少 3 路，连续 2 帧且位移至少 0.05 cm。空白不能授权。双臂分离时把局部角点前距缩短 2.5 cm，补偿探头越过尖端的距离。
- 入口确认时若与近期居中航向相差不超过 0.06 rad，用居中航向作为 45° 基准。只对这处圆弧按同向角速度预估 50 ms 的转动，提前收差速。预测最多抵扣剩余转角的 85%，保留最后几度的转向能力。实测转角达到 45° 且弧长达标才离口。第 6 步和格内 9.5 cm 圆弧离口时，窄线纠偏给内轮保留至少 30% 的外轮目标。外轮目标、反向保护和故障停车条件保持原值。
- 16 路位姿模式下，从入口到格内各弯的到角帧起，直至离口结束，都检查下一步的路口。下一步须是格内直角弯或出口 45° 弯，且达到独立段距门禁。补偿后的单格段距至少 5 cm，双格至少 35 cm，出口至少 3 cm。双格中间的十字不授权转弯。
- 采样相邻、目标侧外区至少 3 路，且单区至少 6 路，或多区至少 8 路、含中心且双侧外区各至少 3 路时，可以提前结束 2 cm 离口。当前帧交给下一步重新分型，后续仍要满足多帧和位移要求。普通窄线、单帧或失线不能授权下一弯。
- 仅 B468 第 19 步（从零编号，16 路位姿模式）在 `G(3,1)` 左转时补识别断开的横臂。段距达到 5 cm 后，双区触及 S0 和中心、S0～S7 至少六路亮，可开始候选。若前一帧恰好是左外六路全亮的候选，下一帧中间缺一路也可继续确认。仍检查连续帧和位移。普通巡线段距超过 34 cm 未确认则报 `ROUTE_FAILURE_WINDOW`，避免在 7 号格顶角执行迟到的左转。
- 确认航向与上一弯的目标出口方向相差不超过 `GRID_AXIS_TOL_RAD`（0.25 rad，约 14.3°）时，用该出口方向作为下一弯的来向，避免连续转弯累积航偏。超过范围时保留原确认基准。制动期间仍用修正前的确认航向检查偏转，转弯完成仍检查实测航向和弧长。
- 停车后用匹配的 ELF 和 [DAP 读取脚本](tools/read-turn-state.gdb) 查看 `follow.turn_exit[6..23]`。用 `capture_seen`、`capture_mask`、`confirm_progress_cm` 判断是否执行以及确认点，用 `clearing_turn_rad` 和 `handoff_turn_rad` 查看相对入弯基准的到角和交棒转角（目标方向为正，单位 rad）。到角帧直接交棒时本步 `clearing_ms` 和 `handoff_ms` 相同，下一步 `capture_ms` 必须更晚。每次接受 START 清零，后续格点不会覆盖。`g_diagnostics.turn_exit` 只复制前两个槽位。

![九宫格第二个路口的仿真起转位置对比](docs/grid-second-cross.svg)

[入口到角与首格横线重合的仿真对照](docs/grid-first-cross.svg)

**复现局部仿真**　各段独立运行。起点测试从方框内静止发车，要求完成一次直角圆弧、回正、跨过 U 型缺口并在出口重新捕线。三角形测试从 U 型缺口前、初速 220 cm/s 开始，运行至第 7 步。旁虚线测试从第 24 步角点前 24 cm、初速 90 cm/s 开始，要求按序完成四次圆弧并进入第 28 步。使用实际 C 固件、16 路采样、三帧滤波、轮速反馈和 PWM 电机响应。初始横偏取 −1、0、+1 cm，线宽取 2 和 2.5 cm，九宫格和旁虚线另测 3 cm。旧物理数据待重新标定。

- `sh test/run_finals_routes_tests.sh` 覆盖八套路径。每套起点 18 组，含两种滚动模型和一组模拟车身前冲、偏航滞后的模型。三角形 28 组，含两种轮差转向比例、接管起遮掉 X 与两弧的对照，以及接管后向左、向右各横移 4.5 cm 和出口轮轴分别偏离白线 ±6 cm 的测试。九宫格入口每套 37 组，含尖端遮挡 3.1 cm 和 20 ms 一阶偏航滞后。其中 1 组在入口弧内将轴位移设为编码器积分的 1.30 倍，模拟到角与首格横线重合。要求在首格之前起转、轮轴经过格点 15 cm 内并进入第 8 步。旁虚线每套 63 组，其中 36 组覆盖两种轮差转向比例和实线遮挡对照，9 组在第 25 步圆弧中模拟时间常数为 60 ms 的一阶偏航滞后，9 组在第 26 步通用门禁刚打开时注入 2 cm 半排宽带（A 侧 `0x00FF`、B 侧 `0xFF00`），检查提前误转和后续真弯捕获。另 9 组在第 25 步偏航滞后的基础上，把离口横偏设为向虚线侧 4.5 cm，并加入 0.15 rad 航向偏差，要求第 26 步局部坐标 x 为 54～55 cm 时横偏小于 2.5 cm，最终完成四弯。这些扰动仅用于压力测试，未拟合实车轮胎侧滑。
- 整格闭环覆盖全部八套走法，每套 18 组正常滚动和 18 组从第 7 步起持续 30 ms 偏航滞后、入弧轴位移放大 15% 的仿真。A/B·138 另各一组只在第 7 步使用 0.40 偏航增益和 30% 额外前冲，验证第二格横线与首弯到角重合。按独立格点坐标检查起转位置、逐格最近距离、黑匣子顺序和第 24 步出口朝向，避免绕过格点后靠远处横线补数。
- `TRIANGLE_FIRMWARE=1 TRIANGLE_ESC=1 node test/run_triangle_friction.mjs` 采用当前屏蔽 S9、关闭自动停车及独立分叉行的配置。省略 `TRIANGLE_FIRMWARE` 则使用头文件默认值。默认从 `../../../stm32car_simulator`（相对仓库根目录）加载底盘模型，也可在命令末尾指定仿真器根目录。需要该项目已安装的 esbuild。每套运行无扰动及 10 个随机种子，起点另加发车朝向 −0.05、0、+0.05 rad，共 198 组，三角形含遮线对照共 132 组。扰动包括质量、摩擦和负压。用 `TRIANGLE_ESC=0` 关扇。设置 `TRIANGLE_TRACE=1` 可将居中、2.5 cm 线宽、无扰动的轨迹写到标准输出，列为方案、毫秒、步骤、状态、x、y、航向（cm、rad）。
- 外部网页的路径解析器尚未支持新宏。联仿直接编译本仓库的路径表。三角形两条参考斜线向起点平移 4 cm，全圈仿真的八字入口参考点向起点平移 5 cm。胶带和探头输入的坐标不变。首弧最外点和弧间直线到各自参考斜线的偏差均要求 ≤4 cm，出口交接横偏 <3 cm。这些值不含圆弧主动切掉的尖角。图中为单组结果，实车需复核入口确认位置、转向响应和出口横偏。

### 八字入口至回程直线

`sh test/run_finals_lap_tests.sh full eight_exit` 验证常规全圈和出口。下环外扩测试按两次实车记录选取两组偏航增益和滞后（0.563、23.5 ms 和 0.592、17 ms），线宽取 2、2.5、3 cm。进入第 31 步时只把仿真轮轴向外平移，保留惯导估计。外移 12～18 cm 逐厘米检查直接接线，要求离弧期间每帧横偏不超过半轮距、6 cm 内见线且未启动搜线。屏蔽 S9、关闭自动停车时扩展到 0～27 cm，区间外允许搜线，仍须捕线、居中并完赛。横移量为仿真假设，赛道合规需现场核对整段轮迹。

第 25～27 步以相隔至少 30 cm 的两个单区实线点估计直边航向，测得切向与当前航向相差小于 0.20 rad 时，优先使用该切向。第 28 步入口有同样的有效测量时，以实线观测点为投影零点，避免把确认瞬间的车轴横偏带进八字。

16 路第 28 步保留原制动包络和 47 cm 段距门禁。段距不足 57 cm 时，任何形状都不积累 U0 候选。到达后仍需连续灰度证据。150° 分叉拒绝不足 5 路的多区窄带作为普通路口。段距门禁通过、探头到位且见过来线后，若两区或三区之间补单路缺口后仍分离，转向侧外六路至少两路亮，可按分叉证据连续确认。单独的 `0x0580` 或镜像 `0x01A0` 不能授权。第 25～27 步守线或第 28 步双区来线进入失线保持时，若处于 FOLLOW 且中心四路仅 S7 或 S8 亮，向亮点一侧相对出口轴修正 0.10 rad，不刷新可靠位置或失线预算。

第 28 步 U0 授权后，关扇直走 6 cm、启扇直走 7 cm 再起转，让八字整体向起点提前 5 cm。回程方向相反，为保持原终点位置，第 32 步段长同步缩短至 675 cm，16 路扣除 23 cm 前瞻后在 652 cm 开窗。全丢线确认仍需至少 3 帧且前进 5 cm。

16 路位姿模式从第 28 步 U0 通过段距与灰度节点授权起锁定入口横轴。150° 枢轴、三段惯导圆弧和弧间直线全程由惯导控制，不用灰度转向或提前加速。第 30 步到角时将径向外扩量乘以关扇 1.25、启扇 0.8，得到提前量 `L`，限于 0～7 cm。第 31 步通常沿上一出口轴至少走 9 cm，法向投影达到关扇 `152.5 − L`、启扇 `150 − L` cm 时起弧。启扇最远走 36 cm。关扇时，投影不足 140 cm 的直行上限为 `36 − 2.25L` cm，达到 140 cm 后为 `36 − 4.5L` cm，两种上限均不低于 14.3 cm。

| 行 | 动作（B 镜像） | 关扇 | 启扇 |
|---|---|---|---|
| 28 | 入环枢轴 +150° | 接近 6 cm，外轮 75 cm/s | 接近 7 cm，外轮 95 cm/s |
| 29 | −120° 上环 | R26 cm | R29 cm |
| 30 | 直穿 X 后 +90° | 37 cm 后 R30 cm | 32 cm 后 R29 cm |
| 31 | +60° 接西向长直线 | R30 cm | 通常 R30 cm，外扩时最小 R18 cm |

启扇时，若下环到角时 `L > 4.5 cm`，且到原切点的法向余距 `D = 150 − L − 当前投影` 小于 18 cm，提前切入并加大转向。令 `c = max(0, min(6, 6 × (L − 4.5), 18 − D))`，单位为 cm。最短直行为 `9 − c`，起弧投影为 `150 − L − 1.3c`，半径为 `30 − 2c`。A 侧向右、B 侧向左，保留 60° 出口切向。停车后可读 `follow.route.return_cut_cm` 核对 `c`。`return_pos` 保留原始起弧投影。

三弧轴速目标为关扇 106、启扇 150 cm/s。启扇时按陀螺角速度误差调整轮速半差，增益 12.0 (cm/s)/(rad/s)，剩余前瞻转角 0.22 rad 时收尾。收紧末弧时半差变化率上限由 900 提至 1500 cm/s²，收尾前瞻从 24 增至 48 ms，以便入弯更快建立差速、出弯更早撤差速。

回程长直线距入口轴 168.884 cm。60° 弧的理想法向位移为半径的一半。提前切入和半径收紧各按 `c` 补偿，弧尾及捕线时 `return_cross_cm = 当前投影 − 168.884 + 2c`，向外为正。该量是控制器估计，无法直接测量轮胎侧滑。剩余转角 θ 小于 0.6 rad 时，按 `当前横偏 + R·θ²/2` 估算切点横偏。预计向外越线时，沿末弧转向每厘米追加 0.04 rad 修正，最多 0.24 rad。

- 离弧 1 cm 起，按探头前置距离、航向差和质心估计所见白线位置。仅接受补偿后参考轴内侧 11 cm 至外侧 `8 + c` cm 内、航向差 ≤0.40 rad 的无分支窄线。离弧 20 cm 后，若轮轴估计横偏 ≤7 cm，内侧外六路窄线可放宽至内侧 16 cm。相邻帧重叠后，短时失线最多沿用 8 cm / 80 ms，保持帧不计入交接。
- 有线时优先按质心修正 0.085 rad/权重。无线时按惯导修正 0.055 rad/cm，横偏输入限于半轮距。离弧至少 2 cm、尚未确认相邻帧重叠的有效窄线且总线健康、当前全空时启动搜线。默认向内搜线，持续全空不会因走满 9 cm 反向。离弧 20 cm 后搜线内侧范围可达 22 cm。
- `c ≥ 3 cm` 时，末弧被动记录线带位置。前 10 cm 内连续 3 帧至少两路窄带未触及转弯侧外六路，随后窄带完全扫入该侧，或 10 cm 起连续 3 帧窄线完全落在另一侧外六路，记为可能切到内侧（`return_inner_path`）。记录不参与弧内转向和交接。离弧后若已启动搜线或扫到过目标线，该标记允许在无线时沿未补偿的长直线轴回线。离弧 8 cm 起见转弯侧外六路就撤销标记。短接线可能造成误判。
- 未补偿轴回线和 `c ≥ 3 cm` 且离弧扫描掩码全空的搜线采用航向增益 170，其他情况用 95。转向修正上限 0.34 rad，角速度阻尼 6。
- 离弧至少 12 cm、连续 3 帧实测窄线居中且航向达标，才正常交给第 32 步巡线冲刺。航向误差上限关扇 0.075 rad，启扇 0.12 rad（屏蔽 S9 时 0.10 rad）。冲刺上限仍为 240 cm/s。
- 第 31 步离弧后以 56 cm / 1500 ms 为界。开启丢线停车时无线限 32 cm。已启动搜线或 `c ≥ 3 cm` 时，须确认相邻帧重叠且仍可见（含短时保持）才将回正距离上限放到 100 cm。关闭丢线停车时，超限仍交给回程直线寻线，居中对准后才提速。

下图保留入口提前 5 cm 前的轨迹。

![八字惯导仿真与参考轨迹](docs/eight-ins.svg)

**现场模型复算**　`python3 test/calibrate_finals_field.py` 用历史 DAP 的 32 帧轮速与相对转角拟合轮差响应。关扇 42.5～106 cm/s 之间的等效增益从 0.68 线性降至 0.60，区间外钳位，时间常数 35 ms。零 PWM 内轮减速度上限 1550 cm/s²、时间常数 26 ms。原记录只有零目标，零 PWM 是模型假设。现场模型仅在八字接管期生效，其他路段沿用轮地摩擦模型。数据来自旧版，读取时 ELF 与板上 Flash 不一致，无法从中验证地面横移、启扇或新末弧的实车精度。

**重跑仿真**　`sh test/run_finals_lap_tests.sh full early blind field drift glare` 直接编译本仓库的 C 控制器。前三组覆盖开关扇，field 只测关扇。glare 在第 28 步 47 cm 处注入 A 侧 `0xFD07` 或 B 侧镜像 `0xE0BF`，持续 2～3 cm，检验 U0 不会提前确认。持续距离为仿真假设。drift 在第 24～27 步叠加 −0.011 rad/s 的航向积分偏差，从第 24 步到八字确认前遮挡 A 赛道 S9 或 B 赛道 S6。该工况按镜像坐标施加，是人为压力测试，不能反推陀螺零偏或判定通道损坏。用 `EIGHT_TRACE=1 sh test/run_finals_lap_tests.sh field | python3 test/plot_eight.py >docs/eight-ins.svg` 重画首组 A138 轨迹。仓库外的网页仿真器独立维护。

`sh test/run_finals_lap_tests.sh eight_exit` 在每套路线的开关扇配置各做锐角出口左右 6 cm 回正测试和 18 次八字出口测试，末弧到角时把物理车轴置于白线两侧各 6 cm，保持惯导读数不变。另对 A/B 两侧共八种启扇方案的三段八字弧施加 0.70 偏航增益和 40 ms 一阶滞后，回程白线偏移 −9、−6、−3、0 或 +3 cm。检查 150 cm/s 表速及回程捕线期间的轮速目标、交接横偏 ≤3.5 cm、终点停车。专项还会在屏蔽 S9、关闭自动停车与丢线停车的配置下复测全部八套方案的开关扇出口，启扇时额外模拟末弧到角时车轴向外偏移 12、15、18 cm，保持惯导读数不变。偏航、滞后和白线偏移为仿真假设。另用合成灰度帧检查短接线、全排、无线不得放行，以及边缘窄线连续出现后跨越 32 cm 的短丢帧、回中交棒和开关两种配置的超限行为。

全圈仿真从第 28 步入口授权后到第 32 步交接前并行运行一辆对照车。两车使用相同的编码器和惯导数据，对照车在末弧到角前依次输入空白、全排、中心和左右偏线，回程捕线时恢复相同的灰度输入。逐周期检查状态、左右轮目标、PWM 及交接时刻一致。常规 full 和 smoke 还检查末弧及离弧后车轴向外越线距离、离弧至首次识别长直线的距离均不超过 6 cm，且未进入向内搜线。

停车后可读 `follow.route` 的 `ins_trigger_progress_cm`（触发段距）、`return_pos`（起弧触发时入口法向投影）、`return_lead_cm`（外扩提前量）、`ins_trigger_mask`（只记录）、`ins_trigger_by_distance`（纯惯导触发后为真）。`ins_mask_by_cm[i]` 记录末弧起转前段距 [i, i+1) cm 内滤波目标线掩码的按位或，仅供诊断。零值也可能表示该区间未采样。下次 START 清零。

| 编译期宏 | 可选值 | 说明 |
|---|---|---|
| `ROUTE_TRACK_SIDE` | `ROUTE_TRACK_A (0)` / `ROUTE_TRACK_B (1)` | `0` = 赛道 A（原图/上赛道，起点朝北 `-π/2`）；`1` = 赛道 B（上下对称，起点朝南 `+π/2`，全路线左右镜像） |
| `ROUTE_GRID_MODE` | `138` / `349` / `248` / `468` | 45° 旋转 3×3 九宫格（40 cm/格）必经格组合 |
| `ROUTE_SCHEME_SELECT` | `0..8` | 自动由 `(ROUTE_TRACK_SIDE, ROUTE_GRID_MODE)` 映射（`1..3` = A-138/349/248，`4..6` = B-138/349/248，`7` = A-468，`8` = B-468），亦支持 `-DROUTE_SCHEME_SELECT=N` 直选 |

**468 走法**　从起点向前看，A 对应左图，入格左转 45°，出格右转 45°。B 对应右图，转向全部镜像。依次绕 4、6、8 格。图示第 2、3 个箭头合并为第 8 步，直穿 `G(1,1)` 后在 `G(2,1)` 转弯。该步沿线长 80 cm，段距门禁 58 cm，巡航目标 185 cm/s，弯速目标 55 cm/s。

[路径表测试](test/test_finals_routes.c)逐一核对 18 个箭头。[闭环仿真](test/test_triangle_sim.c)从入口前 100 cm、初速 100 cm/s 开始，每侧测试两种轮差转向比例、三种线宽和三种初始横偏，共 18 组。要求第 6～23 步依次通过预期角点附近（轮轴最近距离 <15 cm），回正后进入第 24 步。模型未包含实车全部滑移和传感器误差。

字段顺序：

```c
{segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 angle_deg, corner_arc_enabled, turn_approach_cm, arc_radius_cm}
```

- 便捷宏（`include/route.h`）：`ROUTE_FORK_LEFT/RIGHT`、`ROUTE_ARC_LEFT/RIGHT`、`ROUTE_ARC_LEFT_R/RIGHT_R`、`ROUTE_ARC_LEFT_KEEP/RIGHT_KEEP`、`ROUTE_ARC_LEFT_KEEP_R/RIGHT_KEEP_R`、`ROUTE_PIVOT_LEFT/RIGHT`、`ROUTE_STRAIGHT`、`ROUTE_STRAIGHT_GAP`、`ROUTE_STOP`、`ROUTE_STOP_SPRINT`、`ROUTE_CUSTOM_TURN`、`ROUTE_HEXAGON`、`ROUTE_HEXAGON_R`、`ROUTE_LINE_ARC`、`ROUTE_INS_EXIT`。
- **低角度缓弯不单独建项**：直接将沿弯道/斜线的弧长并入 `segment_length_cm`，由高速串级巡线自然通过；段内已取消全局直线 `waypoint` 强绑，避免斜向行驶时被旧直线航向拉偏。
- **分叉路口（`FORK_LEFT` / `FORK_RIGHT`）**：到达段距门禁后自动靠左/靠右选边继续高速巡线（双区域选最左/最右分支，单区域加宽带选最左/最右 2 路），不触发急停、不做陀螺仪定点转向，过口回到单条窄线后切换下一段。
- **大角度急弯（`LEFT` / `RIGHT` / `CUSTOM_TURN`）**：在节点确认瞬间按当前实际斜向到达航向动态锚定局部 INS 滚动圆弧或切点枢轴。
- `segment_length_cm` = START / 上次动作完成点 → 目标灰度触发点的沿线弧长；`0` 表示仅按计数授权。末项必须 `STOP`，中途不得 `STOP`；`turn_speed ≤ cruise_speed ≤ min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)`；`ROUTE_REPEAT_COUNT` 默认 `1U`（跑完 1 圈停机，且 `route_init()` 拒绝“仅 1 行 `STOP` 且 `repeat_count == 0U`”）；行数上限 `ROUTE_MAX_STEPS = 64`。
- **HEXAGON 通用 INS 圆弧绕环**：按当前入口航向动态锚定圆心（`R = HEXAGON_ARC_RADIUS_CM`），优先使用表内半径，接近距为 0 时纯 INS 行立即起弧，通用环岛直行 `HEXAGON_ARC_APPROACH_CM` 到切点，匀速绕环至满足转角/弧长条件交棒 `ROUTE_CLEARING`（曲率前馈统一按 `ODOMETRY_HEADING_SCALE` 缩放并使用零滞后陀螺角速度）。详见 [`docs/hexagon.md`](docs/hexagon.md)。

---

## 10. 换赛道与硬件移植清单

| 位置 | 常量 / 字段 | 说明 |
|---|---|---|
| `control_config.h` | `BLACKBOX_LOG_ENABLED` | 黑匣子日志开关。头文件默认 `1`，当前 PlatformIO 构建用 `-DBLACKBOX_LOG_ENABLED=0` 关闭日志以节省 Flash |
| `platformio.ini` | `ROUTE_FORK_ENABLED` | 头文件默认 `1`。为节省 Flash，决赛固件设为 `0`，拒绝含独立 `FORK_LEFT/RIGHT` 行的表。八套方案的 KEEP 和八字入口分叉识别不受影响。使用独立分叉行时需恢复为 `1` 并复核容量。 |
| `motion_config.h` | `PRESET_ROUTE_ENABLED` / `ROUTE_TRACK_SIDE` / `ROUTE_GRID_MODE` / `STEER_INNER_MODE` / `ESC_ENABLED` | 默认 `PRESET_ROUTE_ENABLED=1`（当前赛道 B · 九宫格 138，`-DPRESET_ROUTE_ENABLED=0` 切纯巡线）+ `1` 一阶 LADRC + `ESC_ENABLED=1` |
| `motion_config.h` | `OUTER_KP1/KP2/EDGE_KP2/KD_RAD_S` / `LADRC_B0/WC/WO` | 外环二次项 PD 与内环 500 Hz LADRC 核心整定参数 |
| `motion_config.h` | `ROUTE_START_X_CM/Y_CM/HEADING_RAD` | 随 `ROUTE_SCHEME_SELECT` 自动切换赛道 A `(51.8128, 158.2066, -π/2)` / 赛道 B `(51.8128, 121.7934, +π/2)` |
| 同上 | `CORNER_ARC_RADIUS_CM`、`CORNER_ARC_GRID_RADIUS_CM`、`HEXAGON_ARC_*` | 全局圆弧半径（`11.5 cm`）、九宫格单步半径（`9.5 cm`，支持表内 `arc_radius_cm` 覆盖）及环岛几何 |
| 同上 | `WHEEL_TRACK_CM` / `COUNTS_PER_WHEEL_REV` / `ODOMETRY_*` | 里程、速度、转角与角速度前馈比例（`PULSE_DIR` 默认 `10000` 计数/圈） |
| `route_table.c` | `junction_count` / `segment_length_cm` / `turn_approach_cm` | 填入新赛道路径表（置 `PRESET_ROUTE_ENABLED=1`） |

其它真实边界：

1. 窗口是绝对厘米/毫秒（`3 帧` / `0.1 cm`、`100 ms` 超时、`1.5 cm` 记忆、`2 cm` 去重），`SENSOR_FILTER_SAMPLES = 3` 在 500 Hz 下引入约 `4 ms`（2 帧）多数滤波延迟。
2. 死常量提示：`STRAIGHT_YAW_DAMPING`、`JUNCTION_POSE_GRAY_SPREAD`、`POSE_GRAY_TRIM` 在 `src/` 仅作兼容保留。

---

## 11. 诊断与现场只读

- `BLACKBOX_LOG_ENABLED`（[`include/control_config.h`](include/control_config.h)）：黑匣子日志总开关。当前 PlatformIO 固件设为 `0` 以满足 64 KiB Flash 限制，编译期关闭 `stop_snapshot`、`turn_exit`、`turn_trace` 与 `navigation_trace` 记录。运行期可通过 `g_diagnostics.blackbox_log_enabled` 确认开关状态。
- 停车快照 `g_diagnostics.stop_snapshot`（仅 `BLACKBOX_LOG_ENABLED=1`）：原因、阶段、灰度、计数、角度、清零前目标/实测、恢复年龄位移。
  **RAM 复位即丢失，结构体布局随版本变化，现场必须用读取时 ELF 解释。**
- `route_failure`：1 非法、4 候选超时、5 动作/离口超时、6 过转、7 错向、8 图形恢复超限、
  10 入口制动超限、11 已捕获出口再次失线、12 直行离口未恢复、13 末段余量耗尽仍超速（2/3/9 停用）。
- `follow.navigation_trace`：`NAVIGATION_TRACE_CAPACITY = 64` 帧（500 Hz 下 128 ms 环形窗口），含触发停车当帧并冻结；接受 START 才清空；回放要舍弃前两帧暖机。
- 常用串级与系统遥测：`imu_yaw_rate_rad_s`、`outer_omega_ref_rad_s`、`ladrc_z1_rad_s`、`ladrc_z2_rad_s2`、`imu_gyro_raw[0..2]`、`gray_bus_healthy/gray_fault_streak/gray_fault_count`、`route_arc_disabled_reason`、`heading_source/fallback_reason`、`imu_sample_state/fault_streak/ok_count/stale_count/fault_count/retry_count`、`task_duration_us`。
- 只读流程：`tools/read_*.sh`（DAP halt → 读 → resume → detach），探针/端口问题先跑
  `sh tools/free_dap.sh`。未做整片 Flash 比对时不能宣称板上二进制与本地一致。

---

## 12. 总体架构与运行状态

模块与数据流（源码 [`main.c`](src/main.c) / [`steer_control.c`](src/steer_control.c) / [`line_follow.c`](src/line_follow.c) / [`route.c`](src/route.c) / [`mpu6050.c`](src/mpu6050.c) / [`esc.c`](src/esc.c)）：

```mermaid
flowchart LR
    GRAY[16路灰度复用 / 总线健康门控 / 极性 / 3帧多数滤波] -->|可靠单区| OUTER[外环: C1边缘增强二次项PD I=0 -> omega_ref]
    GRAY -->|位姿巡线同一缺口连续3帧| SPLIT[仅补算窄线中心并限速] --> OUTER
    GRAY -->|16路 KEEP 直边| DASH[位置连续且方向匹配的实线]
    DASH -->|实线质心纠偏并限制出口轴偏角| HOLD
    DASH -->|守线侧实线消失时保留最后可靠纠偏方向| HOLD
    DASH -->|宽带或外侧突跳| HOLD
    GRAY --> HOLD[全白/全黑/斑马线: 冻结PD + 锁前20ms历史陀螺航向 / 纯巡线锐角搜索]
    HOLD -->|屏蔽S9且总线健康时普通失线沿用上一帧外轮上限| MIX
    GRAY --> EVID[可选路径: 中心历史/分支/起点斜边同侧偏转]
    IMU[MPU6050 ±2000dps: 15B Burst] --> RATE[零滞后陀螺角速度 gyro_z_rate]
    IMU --> HEAD[航向源: IMU优先 / 降级编码器]
    ENC[双轮编码器 1000线 1:10] --> ODO[里程 / 轮速]
    ENC --> HEAD
    HEAD --> HIST[16槽历史航向环形缓冲 20ms]
    HIST --> HOLD
    OUTER --> INNER[内环 500Hz: 一阶LADRC+LESO / 备选PID]
    HOLD --> INNER
    RATE --> INNER
    INNER --> MIX[outer_targets 差速混合 / 转向优先限幅]
    ODO -->|八字按下环外扩和法向余距计算末弧切点及半径| ROUTE[可选路径状态机 / 滚动圆弧 / 环岛]
    EVID -->|末弧被动记录线带，离弧后选择回线参考轴| ROUTE
    ODO -->|虚线三弯离口重建原点后分段兜底| ROUTE
    EVID -->|虚线三弯各自门禁后确认| ROUTE
    EVID -->|九宫格入口探头到位且近期居中时可确认分离双臂| ROUTE
    EVID -->|九宫格各弯到角且下一步过门禁时交接同侧强分支| ROUTE
    EVID -->|跨U后同一单路缺口窄带连续三帧可确定捕线原点| ROUTE
    EVID -->|首弧前窄线纠偏、X里程校正及出口捕线| ROUTE
    GRAY -->|弧间连续3帧窄线修正出口航向| LINK[斜线纠偏与角速度阻尼]
    ROUTE -->|首弧出口轴与直行速度| LINK
    RATE --> LINK
    LINK -->|半差不超过直行指令的25%| MIX
    ODO -->|切点里程与局部位置| ROUTE
    HEAD -->|连续圆弧累计转角| ROUTE
    ROUTE -->|圆弧出弯锚点与目标航向| HOLD
    ODO -->|相对出口轴的横偏| HOLD
    RATE -->|KEEP入弧偏航滞后时加强差速| ROUTE
    ROUTE --> MIX
    ODO --> SPEED[双轮速度环 + 弯前撤前馈]
    MIX --> SPEED
    SPEED --> MOTOR[TB6612 10kHz PWM]
    START[无线指令或按键倒计时结束] -->|启扇时预增压1秒至10%| FAN[可选无刷负压风扇 ESC PA15]
    ROUTE -->|行驶中继续调压| FAN
    OUTER --> FAN
    ODO --> GUARD[堵转 / 反向 / 跳变 / DWT时序]
    IMU --> GUARD2[3D重力防拿起]
    ROUTE -->|惯导期间禁止24cm/s接管| GUARD
    GUARD -->|关闭自动停车时惯导输入短暂无效| INHIBIT[撤本帧输出，保留路径阶段]
    GUARD -->|堵转或惯导路径无法恢复| STOP[STBY停车 / 风扇归零]
    GUARD2 -->|开启自动停车| STOP
```

运行状态与阶段切换：

```mermaid
stateDiagram-v2
    [*] --> IMU_INIT
    note right of IMU_INIT
        PC13: 初始化前熄灭
        成功常亮 / 失败250ms闪烁
        运行期每秒复查一次
    end note
    IMU_INIT --> IDLE: 成功用 IMU / 失败降级编码器
    note right of IDLE
        仅实体按键先倒计时5秒
        启扇时预增压1秒，起步后继续增压
    end note
    IDLE --> GAP_HOLD: START通过检查，方框内未压线，保持初始姿态直行捕线，不计距、忽略方框边缘全白
    IDLE --> TRACKING: START通过检查，已压连续有效线
    TRACKING --> TRACKING: KEEP并线时锁航向保速最多60ms或8cm，连续3帧实线恢复纠偏
    TRACKING --> GAP_HOLD: KEEP孤立虚线或并线超窗，出弯按最后可靠实线偏向保持，已授权三弯由路径窗口接管
    TRACKING --> GAP_HOLD: 屏蔽S9且总线健康时普通失线锁航向保速，弯前仍减速
    TRACKING --> GAP_HOLD: 其他失线、横线或多区域干扰，锁历史航向或锐角搜线
    GAP_HOLD --> TRACKING: 连续3帧可靠窄线恢复(方框发车捕线后起算距离)
    GAP_HOLD --> TRACKING: 16路位姿巡线连续3帧确认同一单路缺口，仅用于纠偏
    GAP_HOLD --> TRACKING: 第二弯连续确认守线侧有效宽带
    GAP_HOLD --> STOPPED: 路径未接管且两个停车开关均为1且超400ms/15cm(位姿有界失线2000ms/30cm，方框捕线超3000ms/80cm; 纯巡线搜线超1200ms/40cm)
    TRACKING --> ROUTE_MANEUVER: PRESET_ROUTE_ENABLED=1 门禁+节点确认(制动/圆弧/枢轴/离口)
    GAP_HOLD --> ROUTE_MANEUVER: 首弯早到窗口内单区中心来线后连续四帧强横臂并满足位移
    GAP_HOLD --> ROUTE_MANEUVER: 九宫格入口分离双臂经距离与多帧确认后起转
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 九宫格到角后按下一步门禁交接强分支，后续灰度和位移确认后起转
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 格内圆弧离口窄线纠偏保留内轮目标
    ROUTE_MANEUVER --> ROUTE_MANEUVER: KEEP圆弧授权后立即建立差速，偏航跟上后恢复常规控制
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 起点斜边授权一次90度圆弧，沿出口轴回正后检测跨U缺口
    ROUTE_MANEUVER --> GAP_HOLD: 跨U后连续三帧相同缺口窄带完成离口，等待可靠线
    ROUTE_MANEUVER --> TRACKING: 三角形240度首弧后连续3帧可靠斜线
    TRACKING --> ROUTE_MANEUVER: 弧间宽线或失线沿出口轴直行，段距达标后转120度
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 三角形首弧前窄线纠偏，X附近仅校正里程，弧间无灰度也按段距起转
    ROUTE_MANEUVER --> TRACKING: 末弧后直行至少18cm，航向对准且连续3帧捕线
    ROUTE_MANEUVER --> STOPPED: 开启自动停车时三角形超窗，或启用丢线停车且出口捕线超30cm或2s
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 关闭自动停车时瞬时输入异常撤输出，恢复后继续原阶段
    TRACKING --> LOW_SPEED: 关闭自动停车且处于非惯导巡线时故障接管24cm/s
    LOW_SPEED --> STOPPED: 外部STOP或堵转
    ROUTE_MANEUVER --> GAP_HOLD: 圆弧离口未捕线，保留角点并按出口横偏纠正
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 八字启扇外扩且余距短时提前收紧末弧，离弧后捕线，全空不按里程反向
    ROUTE_MANEUVER --> TRACKING: 八字回正至少12cm且航向达标后恢复巡线，两侧开关扇均须确认居中窄线
    ROUTE_MANEUVER --> STOPPED: 冲刺全丢线确认或人工STOP
    TRACKING --> STOPPED: 堵转 / 确认反向 / 3D拿起 / 500Hz超预算 / 灰度总线故障
    STOPPED --> IDLE: 复位或人工重新 START
```

> 上述 Mermaid 未在本次渲染验证，仅按源码架构与状态机同步；如有歧义以 [`src/steer_control.c`](src/steer_control.c) / [`src/line_follow.c`](src/line_follow.c) / [`src/route.c`](src/route.c) 为准。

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
