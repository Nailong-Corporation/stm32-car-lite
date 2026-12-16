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
- [ ] **上电零油门解锁**：`include/motion_config.h` 默认 `ESC_ENABLED = 1`（纯验证或暂不启扇可改 `0` 或 `-DESC_ENABLED=0`）、`ESC_PWM_HZ = 400U`、`ESC_BIDIRECTIONAL = 0`（BLHeli_S 单向固定方向模式）。上电瞬间 `PA15` 先在 `esc_safe_gpio_init()` 释放 JTDI（保留 SWD `PA13/PA14`）并拉低，随后立即输出 **`1000 µs`（最低油门/停转解锁）**，确认电调发出正常解锁提示音且**风扇不转**（严禁未按 START 误转；若电调刷写了双向模式，可用 `-DESC_BIDIRECTIONAL=1` 切回 `1500 µs` 解锁）。
- [ ] **单机负压在线测试**：确认扇叶安全后运行 `sh tools/esc_test.sh`（默认 `1150 µs` / `15%` 油门，支持 `1000..1800` 或 `0%..80%`；自动兼容 `400 Hz [ARR=2499]` 与 `50 Hz [ARR=19999]`、`TIM2_CH1 (PA15)`、`MOTOR_STBY` 停机校验与单向 `1000 µs` 解锁，按 `Ctrl+C` 立即归零 `1000 µs` 并恢复 MCU 运行）。
- [ ] **5 秒延时启动、3 秒负压预启动与急停联锁**：按物理 START 键先进入 `START_DELAY_MS (5000 ms)` 倒计时（倒计时期间电机与风扇均停转，再次按键或触发拿起保护立即取消；可通过 `g_diagnostics.start_delay_active` / `start_delay_remaining_ms` 观察），无线/指令发车（`g_control_request`）跳过 5 s 延时；随后若启用风扇（`ESC_ENABLED = 1`）则先以 `ESC_PRECHARGE_THROTTLE` 预启动 **`3.0 s`**（油门 `[0.0, 1.0]` 映射至 `1000~2000 µs` 固定方向正转）建立负压，满 3 秒后再放行车轮出发；按 STOP 或触发拿起保护 `LINE_STOP_TILT` 时风扇**毫秒级归回 `1000 µs` 停转**。首次联调请先不装扇叶或做好防护，核对固定转向为向下抽气。
- [ ] **振动隔离核对**：风扇开到目标油门静止压地，观察 `g_diagnostics.imu_gyro_raw` 抖动与 `pitch_deg`（应 `< 5°`），若加速度计或角速度环受高频振动污染，给 MPU6050 加薄硅胶减振垫或把 `MPU6050_DLPF_CFG` 从 `2 (98 Hz)` 降到 `3 (42 Hz)` 或 `4 (20 Hz)`。

### E. 灰度巡线、500 Hz 串级 LADRC/PD、满速前馈与高速圆弧逐级标定
- [ ] **16 路灰度扫线通断验证**：默认 `GRAY_INVERT_ENABLED = 0`（巡黑线，`1` 巡白线），目标线从左到右扫过通道 0→15，确认 `g_diagnostics.line_mask` 依次 **`0x0001 → 0x8000`**，`position` 由 **`-7 → +7`**，且 `gray_bus_healthy == true`、`gray_channel_count == 16`；若左右反向可置 `GRAY_CHANNEL_REVERSE = 1` 软件镜像无需改线。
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
  - 遇到全白（`0x00` 断线/虚线）、全黑（`0xFF` 十字）或多区域（斑马线 `0x66`/`0x55` 等）干扰，冻结外环 PD 切入 `LINE_GAP_HOLD`，通过 16 槽环形缓冲锁存**进入干扰前 20 ms 的历史干净陀螺航向**；纯巡线模式（`PRESET_ROUTE_ENABLED=0`）下，若完全失线前 `120 ms / 10 cm` 内记住了有效单边急弯（`|pos| >= 3.5` 或 `steer_corner_cue_direction` 单侧偏置线索），则自动进入 `pure_corner_searching` 沿动态收紧半径（`9.5 cm` 在转角 `1.0~1.6 rad` 线性收紧至 `6.0 cm`）与摩擦圆外轮限速有界搜线（边界 `40 cm / 1200 ms / 3.3 rad`，支持 120°~135° 锐角折弯并屏蔽反侧假边线），辅以 `PURE_CURVE_SLOWDOWN_MAX = 0.35` 弯道适度降速。
- **可移植物理抓地模型与三档速度配置（`SPEED_PROFILE=1/2/3`，赛道无关）**：[`include/motion_config.h`](include/motion_config.h) 内置 200 g 车重（`VEHICLE_MASS_KG=0.2`）、1~5 N 负压（`DOWNFORCE_MIN/MAX_N=1/5`）、静/动摩擦系数（`TIRE_MU_STATIC=0.75`、`TIRE_MU_KINETIC=0.55`）参数（均支持 `-D` 覆盖），提供三档编译期配置，不绑定特定赛道几何：
  - **`SPEED_PROFILE=1`（稳定版 `STABLE`，默认）**：按最差负压 `1.0 N` 与 `0.8×μ_k` 保守限速，无负压 `100/80 cm/s`、开负压 `120/100 cm/s`、`ESC=0.60`（`1600 µs`），稳定通过各类弯道与参数波动；
  - **`SPEED_PROFILE=2`（快速版 `FAST`）**：提速并按 `2.0 N / μ_k` 设定抓地，无负压 `125/100 cm/s`、开负压 `150/120 cm/s`、`ESC=0.70`（`1700 µs`）；
  - **`SPEED_PROFILE=3`（极速版 `EXTREME`）**：按 `3.5 N / 0.9×μ_s` 满负压（`ESC=0.80`，`1800 µs`）优化速度，无负压 `145/115 cm/s`、开负压 `165/140 cm/s`。
  - （注：全局负压油门硬上限 `ESC_MAX_THROTTLE = 0.80f`（单向 `1800 µs`），驱动层与控制层强制钳位；默认 `PRESET_ROUTE_ENABLED=1` 比赛路径模式下，`ESC_PRECHARGE_THROTTLE` / `ESC_CRUISE_THROTTLE` / `ESC_BRAKE_THROTTLE` 设为 `0.60f`（`1600 µs`），所有转弯与临近角点（含九宫格） `ESC_CORNER_THROTTLE` 设为 **`0.65f`（`1650 µs`）**；末段 `ROUTE_STOP_SPRINT` 出弯回正稳定且越过 `10 cm` 后锁存关闭负压至 `0.0f` 冲线。）
- **灰度总线运行时健康门控**：[`src/main.c`](src/main.c) 与 [`src/line_follow.c`](src/line_follow.c) 协同处理 `gray_driver_read()` 失败，不再静默喂给控制器缓存旧掩码：异常帧立即置 `GRAY_NONE`、禁止带总线故障 `START`，连续 `3` 帧且超过 `200 ms`（或超失线距离）直接触发保护停机（诊断 `gray_bus_healthy / gray_fault_streak / gray_fault_count`）。
- **陀螺仪满量程 `±2000 °/s` 软硬件对齐**：MPU6050 硬件配为 `±2000 °/s`（`0x18U`）+ DLPF `98 Hz (0x02U)`，软件合法角速度天花板 `MPU6050_MAX_YAW_RATE_RAD_S = 34.0 rad/s (~1948 °/s)`，消除急弯高角速度伪故障降级；[`platformio.ini`](platformio.ini) 禁用 `-flto` 避免 `SysTick_Handler` 被覆盖。
- **16 路 5-GPIO 多路复用与尺寸同步（2026-12-02）**：[`include/gray_bus_config.h`](include/gray_bus_config.h)、[`include/board_config.h`](include/board_config.h) 与 [`src/gray_driver.c`](src/gray_driver.c) 将默认 `GRAY_BUS_MODE` 切回 `GRAY_BUS_GPIO (0)` 并升级为 16 路方式二 5-GPIO 采集（`PA10=As [5V 耐压 FT]`, `PA1..PA4=S0..S3`，切道建立 `4 µs`，全帧约 `64 µs`），全链路掩码扩宽至 `uint16_t`；同步更新 [`include/motion_config.h`](include/motion_config.h) 几何尺寸：16 路传感器宽 **`12.0 cm`**（间距 `0.8 cm`、半跨 `6.0 cm`）、前伸距 `GRAY_FORWARD_OFFSET_CM = 17.0 cm`、轮距 `WHEEL_TRACK_CM = 12.0 cm`，并优化 16 路 135° 锐角线索门槛（`GRAY_CORNER_CUE_ASYM_CH = 2.5f`、`PURE_CORNER_CLEAR_CM = 5.0f`）。
- **2026 决赛正式赛道预设路径与通用过弯增强（2026-12-05）**：默认 `PRESET_ROUTE_ENABLED=1`（`ROUTE_TRACK_SIDE=0` 赛道 A · `ROUTE_GRID_MODE=138` 方案 1，Flash `62512 B / 95.4%`，RAM `7760 B / 37.9%`；`-DPRESET_ROUTE_ENABLED=0` 纯高速巡线为 Flash `35872 B / 54.7%`、RAM `7560 B / 36.9%`）；已彻底清除旧电子元器件特例，支持 `ROUTE_REPEAT_COUNT = 1U` 默认单圈于 `STOP` 停机、`15°–90°` `CUSTOM_TURN` 无岔路 `bend_gate` 过弯（覆盖五边形 `72°` 折角）、未折叠紧凑切点枢轴航向差（支持 `±180°` 发卡折返）、取消 `<= 70 cm` 短段 `60 cm/s` 强制截断、按转角检验滚动圆弧出弯腿长、切点枢轴平滑平方根收敛及 `HEXAGON` 统一使用 `ODOMETRY_HEADING_SCALE`。
- **无刷负压风扇与灰度多模总线**：[`src/esc.c`](src/esc.c)（`PA15 / TIM2_CH1`，`TIM2_PARTIAL_1` + `SWJ_NOJTAG` 保留 SWD `PA13/PA14`，适配 **8 位 BLHeli_S 固定单向电调**，信号线接 `PA15` / A15 载板 `J18` 含 `R5` `10 kΩ` 下拉、`GND` 共地，若带 BEC 红线不接，默认 `400 Hz` PWM、`ESC_BIDIRECTIONAL=0` 单向 `1000 µs` 解锁、`1000~2000 µs` 油门映射，`ESC_ENABLED` 默认 `1`，设 `0` 可关闭动态油门）START `3.0 s` 预启动建立负压后再发车、直道/过弯大偏角/制动动态调压；[`include/gray_bus_config.h`](include/gray_bus_config.h) 按 `GRAY_BUS_MODE` 四选一仅编译所选接口。
- **探头与机械初值**：探头前伸 `GRAY_FORWARD_OFFSET_CM = 17.0 cm`、16 路跨度 `12.0 cm`（半跨 `6.0 cm`）、轮距 `WHEEL_TRACK_CM = 12.0 cm`、局部 INS 滚动圆弧半径 `CORNER_ARC_RADIUS_CM = 11.5 cm`、25 mm 轮 + 1000 线 × 1:10 编码器（`PULSE_DIR` 默认 `10000` 计数/圈）、[`src/mpu6050.c`](src/mpu6050.c) / [`src/tilt_guard.c`](src/tilt_guard.c) 支持任意 3D 竖装轴映射与 3D 重力防拿起保护。

历史版本记录与原始证据见 [`CHANGELOG.md`](CHANGELOG.md) 与 [`docs/evidence/`](docs/evidence/README.md)。当前生效的工程规则见 [`AGENTS.md`](AGENTS.md)。

---

## 2. 构建与验证

```sh
pio run                                                                      # 默认构建：PRESET_ROUTE_ENABLED=1, 赛道A·九宫格138 (SCHEME=1)
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=0 -DROUTE_GRID_MODE=349" pio run  # 赛道A·九宫格349 (SCHEME=2)
PLATFORMIO_BUILD_FLAGS="-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248" pio run  # 赛道B(上下对称)·九宫格248 (SCHEME=6)
PLATFORMIO_BUILD_FLAGS="-DPRESET_ROUTE_ENABLED=0" pio run                    # 纯高速巡线模式 (SPEED_PROFILE=1/2/3)
PLATFORMIO_BUILD_FLAGS="-DSTEER_INNER_MODE=2" pio run                        # 备选：500 Hz 高速位置式 PID 内环
sh test/run_host_tests.sh                                                    # 主机回归：ASan/UBSan，全套通过
sh test/run_finals_routes_tests.sh                                           # 决赛 6 方案合法性、镜像与 72°/180° 专项回归
sh test/run_speed_profiles_tests.sh                                          # 三档速度配置与物理抓地限速回归
sh test/run_deepseek_issues_tests.sh                                         # DeepSeek #1-#14 专项回归
git diff --check                                                             # 空白检查
```

- 主机套件使用 C11/C99、`-Werror`、ASan/UBSan，覆盖两极性、三种控制模式、三档速度配置与物理抓地限速、500 Hz 串级 LADRC/PID 抗干扰、20 ms 历史航向保持、HAL 假件、真实 IMU 驱动与故障注入；**当前已端到端全绿通过**。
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
- **3D 姿态无关防拿起保护** `MPU6050_PITCH_STOP_ENABLED=1`：实时滤波重力向量相对静止基准偏角 `> 40°` 连续 `50 ms` → `LINE_STOP_TILT`（平装/倒装/竖装全自动适配）；加速度模长不在 `0.70g~1.30g` 的采样不计时。
- 编码器降级航向：`turn = (Δl − Δr)/WHEEL_TRACK_CM × 0.748`。
  重新标定：读 `turn_exit[i].handoff_turn_rad` + 量车体实际角 → `新系数 = 当前 × A/(handoff×180/π)`。
- 未实现运行期自动切回 IMU（见 §1）。

---

## 6. 采样与位置语义

```c
// include/control_config.h
#define GRAY_INVERT_ENABLED 0   // 0：巡黑线（line = raw，当前）；1：巡白线（line = 1 - raw）
#define FLOOR_SEAM_FILTER_ENABLED 0
#define LOST_LINE_STOP_ENABLED 1
```

| 配置 | GPIO → 目标线 | 目标线电平 | 背景电平 |
|---|---|---|---|
| `GRAY_INVERT_ENABLED=0`（巡黑线，当前） | `line[i] = raw[i]` | 黑色 1 | 白色 0 |
| `GRAY_INVERT_ENABLED=1`（巡白线） | `line[i] = 1 - raw[i]` | 白色 0 | 黑色 1 |

原始 `raw[i]` 白色 = 0、黑色 = 1（深蓝底预期为 1，须用真实材料确认）。极性只在传感器层转换，
之后统一以 **1 表示目标线**；`white_count` 字段名保留，含义是“目标线路数”。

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
单区域宽度上限：16 路下编码器模式 `12` 路、PWM 模式 `14` 路（8 路兼容模式下分别为 `6` 路 / `7` 路），超宽按歧义。**只有可靠单一区域**才进**外环二次项非线性 PD**（无积分项 `I=0`，默认参数下 `|e| > 3` 平滑接入边缘增强曲率 `OUTER_EDGE_KP2_RAD_S = 0.270f`）输出期望角速度 $\omega_{\text{ref}}$ 给 **500 Hz 内环 LADRC / 高速 PID**；全白（`0x0000`）/ 全黑（`0xFFFF`）/ 多区域斑马线立即冻结外环并切换**进入干扰前 20 ms 历史陀螺航向保持**（`LINE_GAP_HOLD`）笔直冲过，直至连续 `LINE_CONFIRM_SAMPLES=3` 帧稳定恢复窄线；纯巡线模式（`PRESET_ROUTE_ENABLED=0`）下若入白前记住了单边急弯，自动按动态收紧半径（`R = 9.5 → 6.0 cm`）与摩擦圆外轮限速有界圆弧搜线找回新直道。3 帧逐路 2-of-3 多数滤波后再做分类（500 Hz 下约 `4 ms` / 2 帧延迟）；若灰度总线读取失败，控制器立即屏蔽旧缓存掩码。

`LOST_LINE_STOP_ENABLED=0` 只影响非路径实验；`PRESET_ROUTE_ENABLED=1` 时路径模式强制有界停车。

---

## 7. 导航：授权、证据、几何（`PRESET_ROUTE_ENABLED=1` 时生效）

### 7.1 授权链路

- 门禁：`d + ROUTE_GATE_LOOKAHEAD_CM − origin ≥ segment_length_cm`，
  `ROUTE_GATE_LOOKAHEAD_CM = GRAY_FORWARD_OFFSET_CM(17.0) + GRAY_SENSOR_HALF_SPAN_CM(6.0) = 23.0 cm`（按 16 路探头最外通道计，不是轮轴里程；8 路模式为 `17.0 + 3.85 = 20.85 cm`）。
- 门禁未达的节点**只计数、直行通过**；`segment_length_cm == 0` 的行按 `junction_count` 授权且禁止位姿交棒；
  `junction_count == 0` 只看距离；两者同时 0 → 表非法。`15°–90°` `CUSTOM_TURN` 在段距门禁后支持 `bend_gate` / `bend_deflected` 无岔路纯弯触发（覆盖 `45°` 倒角与 `72°` 五边形折角）。
- 距离达到即置 `search_pending`，速度封到入口上限直到路口出现（不停车，但可能长距离低速爬行）。
- 授权后仍要过**实测入口轮速门禁**（≤ 表内 `turn_speed`，受 `WHEEL_TARGET_MAX_CM_S` 与 `route_init` `cruise_speed <= min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)` 保护）才起转；超速进 `ROUTE_BRAKING`（双轮 0）。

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

**已移除电子元件（电阻/三极管/电池极板）放行特例**：`JUNCTION_EVIDENCE_SEPARATED` 要求中心两路至少一路有效 `(line_mask & 0x18) != 0`，斑马线/双平行线不再计为路口；
`passing_junction = !route_target_ready(...) && !bar_marks_corner(...)`。

### 7.3 统一过弯几何

| 类型 | 识别 | 过弯方式 |
|---|---|---|
| **主模式：局部 INS 滚动圆弧** | `corner_arc_enabled = true` | 确认路口瞬间锁存局部 INS 锚点，按单步 `arc_radius_cm`（`0` 用全局 `CORNER_ARC_RADIUS_CM = 11.5 cm`，九宫格用 `CORNER_ARC_GRID_RADIUS_CM = 9.5 cm`）检查最小直道 `2·R·tan(|target|/2) + 4 cm`（后继为局部 INS `HEXAGON_R` 时豁免，不满足时置 `arc_disabled_reason`），滚动圆弧切入（含制动滑过 `E` 的重锚/降级枢轴处理、单调 `arc_progress_rad` 及小半径 `max_diff_ratio` 保护），内轮全程正转，统一通过 `route_corner_arc_settle_rad_r()` 收尾并回退下段原点 `extra_out` |
| **备用：紧凑切点枢轴** | `corner_arc_enabled = false` | 确认后直走表内 `turn_approach_cm`（默认 `5.5 cm`，起点 45° 倒角 `steps[0]=0.5 cm / steps[1]=3.5 cm`），由 500 Hz 枢轴角度 PID（`steer_pivot_pid_update()`：`KP=380 / KI=50 / KD=7.5` + `pivot_targets()` 零前冲收尾主动制动 + `15°~90°` 入弯前居中航向锚定）精准收敛到设定角，再切入带 `±1.4°` 双向对齐守卫的 `ROUTE_CLEARING` |

### 7.4 全排横线保持（`bar_hold`）与干扰穿越

滤波后 `line_mask == 0xFF`（或门禁前 ≥4 路分支）首帧锁航向+里程，暂停外环 PD，按本行 `turn_approach_cm` 直走（仅非圆弧行生效）；角点横杠封到 `turn_speed`，非角点中段保持只锁航向不封速。已删除旧赛道的虚线行/R25 宽线/短连接/搜口特例。

### 7.5 速度与包络

| 量 | 值（源码 `include/motion_config.h`） |
|---|---|
| 纯巡线三档速度配置（`SPEED_PROFILE=1/2/3`，`PRESET_ROUTE_ENABLED=0`） | **`1` 稳定版 (`STABLE`，默认)**：`ESC=0` `100/80`、`ESC=1` `120/100 cm/s`（`1.0 N / 0.8·μ_k / ESC=0.60 [1600 µs]`）；<br>**`2` 快速版 (`FAST`)**：`ESC=0` `125/100`、`ESC=1` `150/120 cm/s`（`2.0 N / μ_k / ESC=0.70 [1700 µs]`）；<br>**`3` 极速版 (`EXTREME`)**：`ESC=0` `145/115`、`ESC=1` `165/140 cm/s`（`3.5 N / 0.9·μ_s / ESC=0.80 [1800 µs]`） |
| 段内巡航（所有正段距行） | 直接按表内 `cruise_speed` 执行（已移除 `≤ 70 cm` 强制降到 `60 cm/s` 钳位） |
| 弯前包络 | `base ≤ sqrt(v_entry² + 2·350·d)`，末 `4 cm` 硬压到入口速度；进入包络/圆弧收尾时激活 `decel_engaged` 连续线性撤除共模前馈 |
| 入弯上限 / 转弯外轮 / 滚动圆弧 / 环岛圆弧轴速 | 表内 `turn_speed`（≤ `WHEEL_TARGET_MAX_CM_S`） |
| 出弯 CLEARING 与提速 | 非圆弧 `min(turn_speed, 70)`，滚动圆弧保持 `turn_speed`。圆弧离口后若仍未捕线，下一段 FOLLOW 继续用有效角点和出口航向纠正横偏，对准或开始下一动作时释放角点。对准前按 `280 cm/s²` 缓升，对准后按 `950 cm/s²` 提速 |
| 通过型节点 | 不再额外降速或置 `post_turn_slow` |
| 满速 / 前馈 | `VEHICLE_MAX_SPEED_CM_S = 240 cm/s`（初值，待 25 mm 轮实测）、`255/240` |
| 单轮天花板 | `WHEEL_TARGET_MAX_CM_S = 500 cm/s`（路径表 `cruise_speed` 校验 `<= min(240, 500)`） |

目标是规划值，不是实测值；降目标不等于已降速。

### 7.6 丢线与恢复

| 场景 | 界限 |
|---|---|
| 普通 FOLLOW / 未确认候选 | 400 ms / 15 cm（`INTERFERENCE_MAX_DISTANCE_CM = 15.0f`）→ `LINE_STOP_LOST` |
| 纯巡线单边脱线急弯搜索（`PRESET_ROUTE_ENABLED=0`） | `1200 ms / 40 cm / 3.3 rad`（半径 `9.5 → 6.0 cm` 渐进收紧） |
| 位姿模式直行 / `bar_hold` 期间 | 2000 ms / 30 cm；`line_mask==0` 无条件 arm |
| 灰度总线硬件故障 | 连续 3 帧且 `>= 200 ms` 或超失线距离 → `LINE_STOP_FAULT` |
| 普通 EXECUTING / CLEARING | 由阶段时距接管，转 `RECOVERING` |
| 图形单次恢复 | 12 cm / 1200 ms，每次动作一次 |
| `RECOVERING` | 从最后 3 帧可靠窄线起 1200 ms / 12 cm，≤16 cm/s |
| 离口边界 | 1500 ms / 20 cm |
| 动作超时 | 90° = 3000 ms；`STRAIGHT` = 4500 ms |

普通动作的 EXECUTING/CLEARING **不因失线直接停车**；到角无线不自动成功、不豁免角度与出口证据。
位姿模式 FOLLOW 由**外环非线性 PD + 500 Hz 陀螺内环**控向；`STOPPED` 不自动恢复；`ROUTE_AUTO_RESUME_ENABLED` 保留但始终拒绝。

### 7.7 硬保护（不放宽）

编码器计数跳变 / 堵转 / 确认反向 / 速度 PID / 输入非法 / 控制时序 / 俯仰锁存 / 看门狗。
反向反馈左右独立确认（50 ms 或 0.1 cm；-5 cm/s 立即锁存），确认期间只撤输出、不进 `STOPPED`。

---

## 8. 控制周期、编译标志与计时保护

固定 **2 ms（500 Hz）**（`CONTROL_PERIOD_MS = 2U`），控制律用实际 `dt`；单次间隔 `> 6 ms` 锁存停车。计算耗时用 DWT（1/64 µs）写入
`task_duration_us`：**单周期 `≥ 2000 µs` 只记录**，连续 2 周期超预算或单次 `>= 4000 µs` 才锁存 `LINE_STOP_FAULT`
（只在受控行驶时 arm；单次 2 ms I²C 重试超时不会误触发）。触发值写 `task_timing_fault_us`，IDLE/STOPPED 只留峰值 `task_overrun_peak_us`。
`platformio.ini` **禁用 `-flto`**（GCC 7.2.1 下 `-flto` 会导致 `SysTick_Handler` 等中断向量落入 `.weak Default_Handler`）。IWDG 只作卡死复位退路。

PC13 灯：`gyro_ok = imu.ready && heading_source == HEADING_IMU`；常亮 = 仍用 IMU，250 ms 闪烁 = 陀螺仪异常。
SysTick 只做 1 ms 计数 + 置标志，判定与相位在控制循环 `status_led_update()` 非阻塞推进，
**中断里不读 I²C、不驱动 GPIO**。

---

## 9. 路径表（默认 `PRESET_ROUTE_ENABLED=1`，2026 决赛正式赛道）

`src/route_table.c` 内置 **2026 决赛正式赛道（840 × 280 cm）** 上下对称 A/B 双赛道 × `138 / 349 / 248` 三种 45° 菱形 3×3 九宫格走法共 6 套 33 行路径表（外加方案 0 纯巡线占位表；起点倒角 `[0..1]` `100 cm/s`，第 2 行走 `ROUTE_STRAIGHT_GAP` 240 cm/s 直冲跨过 U 型阶梯 60 cm 缺口，三角形 `[3..5]` 采用负压快枢轴 `95 cm/s`（首处确认后 A 直走 0.5 cm、B 直走 2.5 cm，第二处均为 5.5 cm，末处均为 0.5 cm。三处均检查实测入口轮速，制动滑行计入接近距离），入格 `[6]` 100 cm/s、出格 `[23]` 90 cm/s，九宫格 `[7..22]` 16 行采用 `ROUTE_ARC_{LEFT,RIGHT}_R` `R = CORNER_ARC_GRID_RADIUS_CM = 9.5 cm` / `55 cm/s`，非九宫格直角弯 `[24..27]` 采用弯前不降速圆弧 （第 24 步 90 cm/s，第 25、26 步 120 cm/s，第 27 步旁虚线末段巡航与弯速均为 105 cm/s，第 25～27 步半径 14 cm），右侧 8 字环岛 `[28]` `95 cm/s`、`[29..30]` 采用双 `ROUTE_HEXAGON_R` `R = 28.5 cm / 150 cm/s` 连续纯惯导圆弧高速直穿 `U3` 与 `L5`、`[31]` 纯惯导直冲 `34 cm`（门禁 `19 cm`、`80 cm/s`）重锚终点长直道，末段 `[32]` `ROUTE_STOP_SPRINT` 出弯回正后关闭负压全速 240 cm/s 冲线）：

首圈起点连续同向 45° 倒角在位姿模式下均保持 100 cm/s 入口上限和外轮目标。首弯确认航向若向反侧偏离发车方向不超过 0.12 rad，用发车局部零航向作为转角基准。首弯到角后若已前进 0.4 cm 且同侧窄线偏差达到 4.5，可提前结束离口。该帧不算第二弯证据，第二弯仍需门禁后的同侧灰度多帧与位移确认，并检查实测轮速。全程无线不启动第二弯。

B 赛道三角形第 4 步（第二个右转 120°）在 16 路模式下可识别偏右顶点。连续 3 帧右偏窄线（2～4 路，位置权重 >2 且 ≤4.5）后，段距达到 15 cm 且门禁已开，右半排触及最外两路之一的双区（共 ≥4 路）或单区宽带（≥6 路）可作为候选。连续 4 帧且位移 ≥0.15 cm 才确认，仍检查双轮入口速度。单靠里程或失线不会授权。DAP 可读 `follow.route.apex_mask_by_cm[0..63]` 查看该段每厘米滤波掩码的按位或，未采样区间也为零，START 清空。

八字出口第 31 步设独立的灰度识别下限 `INS_RETURN_MIN_GATE_CM = 19 cm`，避免短横线误触发。门禁后识别空隙（含外侧窄残线），确认长直道后从确认点计 7 cm，制动滑行计入接近距离。未命中时在 34 cm 触发距离兜底，再计 0.5 cm，轮速达标后起转。该名义起转点参考历史命中位置 27.3 cm 加 7 cm，待实车复测。制动跨过段末不改变已锁存的触发方式。

停车后可读 `follow.route` 的 `ins_trigger_progress_cm`（触发段距）、`ins_trigger_mask`、`ins_trigger_gap_samples`、`ins_trigger_by_distance`（满距兜底）。`ins_mask_by_cm[i]` 记录直冲识别期间段距 [i, i+1) cm 内滤波目标线掩码的按位或，仅供诊断。零值也可能表示该区间未采样。下次 START 清零。

| 编译期宏 | 可选值 | 说明 |
|---|---|---|
| `ROUTE_TRACK_SIDE` | `ROUTE_TRACK_A (0)` / `ROUTE_TRACK_B (1)` | `0` = 赛道 A（原图/上赛道，起点朝北 `-π/2`）；`1` = 赛道 B（上下对称，起点朝南 `+π/2`，全路线左右镜像） |
| `ROUTE_GRID_MODE` | `138` / `349` / `248` | 45° 旋转 3×3 九宫格（40 cm/格）必经格序列 |
| `ROUTE_SCHEME_SELECT` | `0..6` | 自动由 `(ROUTE_TRACK_SIDE, ROUTE_GRID_MODE)` 映射（`1..3` = A-138/349/248，`4..6` = B-138/349/248），亦支持 `-DROUTE_SCHEME_SELECT=N` 直选 |

字段顺序：

```c
{segment_length_cm, junction_count, action, cruise_speed, turn_speed,
 angle_deg, corner_arc_enabled, turn_approach_cm, arc_radius_cm}
```

- 便捷宏（`include/route.h`）：`ROUTE_FORK_LEFT/RIGHT`、`ROUTE_ARC_LEFT/RIGHT`、`ROUTE_ARC_LEFT_R/RIGHT_R`、`ROUTE_ARC_LEFT_KEEP/RIGHT_KEEP`、`ROUTE_ARC_LEFT_KEEP_R/RIGHT_KEEP_R`、`ROUTE_PIVOT_LEFT/RIGHT`、`ROUTE_STRAIGHT`、`ROUTE_STRAIGHT_GAP`、`ROUTE_STOP`、`ROUTE_STOP_SPRINT`、`ROUTE_CUSTOM_TURN`、`ROUTE_HEXAGON`、`ROUTE_HEXAGON_R`。
- **低角度缓弯不单独建项**：直接将沿弯道/斜线的弧长并入 `segment_length_cm`，由高速串级巡线自然通过；段内已取消全局直线 `waypoint` 强绑，避免斜向行驶时被旧直线航向拉偏。
- **分叉路口（`FORK_LEFT` / `FORK_RIGHT`）**：到达段距门禁后自动靠左/靠右选边继续高速巡线（双区域选最左/最右分支，单区域加宽带选最左/最右 2 路），不触发急停、不做陀螺仪定点转向，过口回到单条窄线后切换下一段。
- **大角度急弯（`LEFT` / `RIGHT` / `CUSTOM_TURN`）**：在节点确认瞬间按当前实际斜向到达航向动态锚定局部 INS 滚动圆弧或切点枢轴。
- `segment_length_cm` = START / 上次动作完成点 → 目标灰度触发点的沿线弧长；`0` 表示仅按计数授权。末项必须 `STOP`，中途不得 `STOP`；`turn_speed ≤ cruise_speed ≤ min(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)`；`ROUTE_REPEAT_COUNT` 默认 `1U`（跑完 1 圈停机，且 `route_init()` 拒绝“仅 1 行 `STOP` 且 `repeat_count == 0U`”）；行数上限 `ROUTE_MAX_STEPS = 64`。
- **HEXAGON 通用 INS 圆弧绕环**：按当前入口航向动态锚定圆心（`R = HEXAGON_ARC_RADIUS_CM`），`turn_approach_cm == 0` 默认走 `HEXAGON_ARC_APPROACH_CM` 直行到切点，匀速绕环至满足转角/弧长条件交棒 `ROUTE_CLEARING`（曲率前馈统一按 `ODOMETRY_HEADING_SCALE` 缩放并使用零滞后陀螺角速度）。详见 [`docs/hexagon.md`](docs/hexagon.md)。

---

## 10. 换赛道与硬件移植清单

| 位置 | 常量 / 字段 | 说明 |
|---|---|---|
| `control_config.h` | `BLACKBOX_LOG_ENABLED` | 黑匣子日志开关：默认 `1`（开启 `navigation_trace`/`turn_trace`/`turn_exit`/`stop_snapshot`）；设 `0` 或 `-DBLACKBOX_LOG_ENABLED=0` 关闭后运行时不记录黑匣子数据并释放对应 RAM/Flash |
| `motion_config.h` | `PRESET_ROUTE_ENABLED` / `ROUTE_TRACK_SIDE` / `ROUTE_GRID_MODE` / `STEER_INNER_MODE` / `ESC_ENABLED` | 默认 `PRESET_ROUTE_ENABLED=1`（赛道 A · 九宫格 138，`-DPRESET_ROUTE_ENABLED=0` 切纯巡线）+ `1` 一阶 LADRC + `ESC_ENABLED=1` |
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

- `BLACKBOX_LOG_ENABLED`（[`include/control_config.h`](include/control_config.h)）：黑匣子日志总开关（默认 `1`）；设为 `0` 时编译期关闭 `stop_snapshot`、`turn_exit`、`turn_trace` 与 `navigation_trace` 记录，运行期可通过 `g_diagnostics.blackbox_log_enabled` 确认开关状态。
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
    GRAY[16路灰度 5-GPIO复用: 总线健康门控/极性/3帧多数滤波] --> OUTER[外环: C1边缘增强二次项PD I=0 -> omega_ref]
    GRAY --> HOLD[全白/全黑/斑马线: 冻结PD + 锁前20ms历史陀螺航向 / 纯巡线锐角搜索]
    GRAY --> EVID[可选路径: 中心历史/分支/倒角同侧边线]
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
    EVID -->|八字出口19cm后确认长直道或34cm兜底| ROUTE[可选路径状态机 / 滚动圆弧 / 环岛]
    ROUTE -->|圆弧出弯锚点与目标航向| HOLD
    ODO -->|相对出口轴的横偏| HOLD
    ROUTE --> MIX
    ODO --> SPEED[双轮速度环 + 弯前撤前馈]
    MIX --> SPEED
    SPEED --> MOTOR[TB6612 10kHz PWM]
    ROUTE --> FAN[可选无刷负压风扇 ESC PA15]
    OUTER --> FAN
    ODO --> GUARD[堵转 / 反向 / 跳变 / DWT时序]
    IMU --> GUARD2[3D重力防拿起]
    GUARD --> STOP[锁存快照 / STBY停车 / 风扇归零]
    GUARD2 --> STOP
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
    IDLE --> GAP_HOLD: 人工 START(校验灰度总线) + 5s延时 + 可选ESC预增压 (方框内未压线: 保持初始姿态直行捕线, 不计距、忽略方框边缘全白)
    IDLE --> TRACKING: 人工 START(校验灰度总线) + 5s延时 + 可选ESC预增压 + 已压连续有效线
    TRACKING --> GAP_HOLD: 全白0x00 / 全黑0xFF / 多区域斑马线 (锁20ms前历史航向或锐角搜线)
    GAP_HOLD --> TRACKING: 连续3帧可靠窄线恢复(方框发车捕线后起算距离)
    GAP_HOLD --> STOPPED: LOST_LINE_STOP_ENABLED=1且超400ms/15cm(位姿有界失线2000ms/30cm，方框捕线超3000ms/80cm; 纯巡线搜线超1200ms/40cm)
    TRACKING --> ROUTE_MANEUVER: PRESET_ROUTE_ENABLED=1 门禁+节点确认(制动/圆弧/枢轴/离口)
    ROUTE_MANEUVER --> ROUTE_MANEUVER: 起点第一弯到角且同侧窄线靠边时提前离口，重新确认第二弯
    ROUTE_MANEUVER --> GAP_HOLD: 圆弧离口未捕线，保留角点并按出口横偏纠正
    ROUTE_MANEUVER --> TRACKING: 过弯离口稳定解锁，八字出口按确认时的接近距回正
    ROUTE_MANEUVER --> STOPPED: 终点STOP完成或动作超时故障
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
