#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

#include "gray_bus_config.h"

/* ==================== 一、控制模式选择 ====================
 * 0：白线位置 PID 直接调节 PWM，电机速度保持开环，不使用编码器和厘米路径。
 * 1：启用编码器及位置/速度双环，需完成尺寸标定；路径由下面的独立开关选择。
 * 这是编译开关，修改后须重新构建；允许通过编译参数覆盖。
 * PlatformIO 只使用 genericSTM32F103C8 环境，编译和上传遵循本文件的开关。
 */
#ifndef ENCODER_CONTROL_ENABLED
#define ENCODER_CONTROL_ENABLED       1
#endif
#if ENCODER_CONTROL_ENABLED != 0 && ENCODER_CONTROL_ENABLED != 1
#error "ENCODER_CONTROL_ENABLED must be 0 or 1"
#endif

/* 禁止在非路口（纯直线）上提前打开转向门禁：
 * 1 = 在纯直线上（未到段距且无明确交叉/横杠路口特征时）禁止提前打开转向门禁与放宽候选门槛；
 * 0 = 允许按前瞻窗口提前打开转向门禁。 */
#ifndef ROUTE_NO_EARLY_STRAIGHT_GATE
#define ROUTE_NO_EARLY_STRAIGHT_GATE 1
#endif
#if ROUTE_NO_EARLY_STRAIGHT_GATE != 0 && ROUTE_NO_EARLY_STRAIGHT_GATE != 1
#error "ROUTE_NO_EARLY_STRAIGHT_GATE must be 0 or 1"
#endif

/* 预设路径开关：0 仅沿白线巡线，1 按 route_table.c 执行距离/路口/STOP。
 * 当前默认 1（2026 决赛正式赛道预设路径，可通过 -DPRESET_ROUTE_ENABLED=0 切回纯巡线）。
 * 路径使用厘米定位，置 1 时必须同时开启 ENCODER_CONTROL_ENABLED。
 * 编译环境不覆盖模式；修改本文件后使用同一个编译/上传入口。
 */
#ifndef PRESET_ROUTE_ENABLED
#define PRESET_ROUTE_ENABLED          1
#endif
#if PRESET_ROUTE_ENABLED != 0 && PRESET_ROUTE_ENABLED != 1
#error "PRESET_ROUTE_ENABLED must be 0 or 1"
#endif
#if PRESET_ROUTE_ENABLED && !ENCODER_CONTROL_ENABLED
#error "PRESET_ROUTE_ENABLED requires ENCODER_CONTROL_ENABLED=1"
#endif

/* ==================== 2026 决赛正式赛道与九宫格编译期选择 ====================
 * 通过二轴开关选择正式赛道与 45° 九宫格走法（也支持直接 -DROUTE_SCHEME_SELECT=0..8 覆盖）：
 *   ROUTE_TRACK_SIDE:
 *     ROUTE_TRACK_A (0) = 赛道A（原图/上赛道，起点朝北 -π/2）
 *     ROUTE_TRACK_B (1) = 赛道B（上下对称/下赛道，起点朝南 +π/2，全路线左右与转角镜像）
 *   ROUTE_GRID_MODE:
 *     138 / 349 / 248 / 468 = 3×3 九宫格指定必经格走法
 * 映射到统一方案号 ROUTE_SCHEME_SELECT：
 *   0 = 纯巡线模式占位表
 *   1 = 赛道A · 九宫格138           4 = 赛道B · 九宫格138
 *   2 = 赛道A · 九宫格349           5 = 赛道B · 九宫格349
 *   3 = 赛道A · 九宫格248           6 = 赛道B · 九宫格248
 *   7 = 赛道A · 九宫格468           8 = 赛道B · 九宫格468
 */
#define ROUTE_TRACK_A                 0
#define ROUTE_TRACK_B                 1
#ifndef ROUTE_TRACK_SIDE
#define ROUTE_TRACK_SIDE              ROUTE_TRACK_B
#endif
#if ROUTE_TRACK_SIDE != ROUTE_TRACK_A && ROUTE_TRACK_SIDE != ROUTE_TRACK_B
#error "ROUTE_TRACK_SIDE must be ROUTE_TRACK_A(0) or ROUTE_TRACK_B(1)"
#endif

#ifndef ROUTE_GRID_MODE
#define ROUTE_GRID_MODE               248
#endif
#if ROUTE_GRID_MODE != 138 && ROUTE_GRID_MODE != 349 && ROUTE_GRID_MODE != 248 && ROUTE_GRID_MODE != 468
#error "ROUTE_GRID_MODE must be 138, 349, 248, or 468"
#endif

#ifndef ROUTE_SCHEME_SELECT
#if ROUTE_TRACK_SIDE == ROUTE_TRACK_A
#if ROUTE_GRID_MODE == 138
#define ROUTE_SCHEME_SELECT           1
#elif ROUTE_GRID_MODE == 349
#define ROUTE_SCHEME_SELECT           2
#elif ROUTE_GRID_MODE == 248
#define ROUTE_SCHEME_SELECT           3
#else
#define ROUTE_SCHEME_SELECT           7
#endif
#else /* ROUTE_TRACK_B */
#if ROUTE_GRID_MODE == 138
#define ROUTE_SCHEME_SELECT           4
#elif ROUTE_GRID_MODE == 349
#define ROUTE_SCHEME_SELECT           5
#elif ROUTE_GRID_MODE == 248
#define ROUTE_SCHEME_SELECT           6
#else
#define ROUTE_SCHEME_SELECT           8
#endif
#endif
#endif
#if ROUTE_SCHEME_SELECT < 0 || ROUTE_SCHEME_SELECT > 8
#error "ROUTE_SCHEME_SELECT must be in 0..8"
#endif

/* 直选方案号时，起点位姿与闭合动作也必须使用该方案的赛道。 */
#define ROUTE_SCHEME_IS_B \
    ((ROUTE_SCHEME_SELECT >= 4 && ROUTE_SCHEME_SELECT <= 6) || ROUTE_SCHEME_SELECT == 8)

/* MPU6050 航向选择：0 编码器轮差估角；1 优先 IMU，失败锁定降级编码器。
 * 当前 1；初始化失败不阻塞 START，运行丢样从当前航向继续累计轮差。
 * 编码器仍负责里程和左右轮速度闭环；IMU 不提供绝对偏航或厘米位移。
 */
#ifndef MPU6050_ENABLED
#define MPU6050_ENABLED                1
#endif
#if MPU6050_ENABLED != 0 && MPU6050_ENABLED != 1
#error "MPU6050_ENABLED must be 0 or 1"
#endif
#if MPU6050_ENABLED && !ENCODER_CONTROL_ENABLED
#error "MPU6050_ENABLED requires ENCODER_CONTROL_ENABLED=1"
#endif

/* AD0 接 GND 时 7-bit 地址 0x68；若 AD0 接 3.3 V 则改为 0x69。 */
#define MPU6050_ADDRESS_7BIT           0x68U
/* 2026-11-29：现场已用位翻转扫描验证 PB8/PB9 总线在 400 kHz 下可正常 ACK，
 * 保持原始 400 kHz（15 字节运行期 burst 约 0.34 ms，占 2 ms 控制周期的一小部分）。
 * 若以后换长线/弱上拉模块导致 NACK，可临时降到 100000U 排障。 */
#ifndef MPU6050_I2C_CLOCK_HZ
#define MPU6050_I2C_CLOCK_HZ         400000U
#endif
#define MPU6050_POWER_SETTLE_MS         300U /* 模块电源启动后再探测，电机保持待机。 */
#define MPU6050_PROBE_ATTEMPTS            5U
#define MPU6050_PROBE_RETRY_MS           20U
#define MPU6050_INIT_ATTEMPTS             3U /* 通信/配置异常后复位 I2C 并完整重试。 */
#define MPU6050_INIT_RETRY_MS           100U
#define MPU6050_BUS_EDGE_MS               1U /* 仅启动总线恢复，开漏电平转换后等待。 */
#define MPU6050_BUS_WAIT_MS               3U /* SCL/SDA 电平确认有界，不在运动中执行。 */
/* ==================== MPU6050 安装轴映射（适配轻量化竖直安装） ====================
 * MPU6050 芯片 Z 轴始终垂直于 PCB 平面：
 *   - 旧版（水平倒置）：Z 轴竖直朝下 -> YAW_AXIS = Z(2), FWD_AXIS = X(0)
 *   - 新版（竖直立装，反面朝前、正面朝后）：Z 轴指向车体前后（用于测 Roll 与纵向加速度），
 *     竖直方向测水平偏航角（Yaw）的轴在 PCB 平面内（Y 轴或 X 轴，视丝印朝上方向而定）。
 * 上电后务必按 README 自查清单手持右转核对 g_diagnostics.imu_gyro_raw[0..2] 与 heading_rad！ */
#define MPU6050_AXIS_X                 0U
#define MPU6050_AXIS_Y                 1U
#define MPU6050_AXIS_Z                 2U
#ifndef MPU6050_YAW_AXIS
#define MPU6050_YAW_AXIS               MPU6050_AXIS_X /* 实车竖装重力沿 X 轴（~0.97g）；若 Y/Z 轴竖直请改此处 */
#endif
#ifndef MPU6050_YAW_SIGN
#define MPU6050_YAW_SIGN               -1             /* 右转为正；实车左转时 X 轴原始角速度为正，故取 -1 */
#endif
#ifndef MPU6050_FWD_AXIS
#define MPU6050_FWD_AXIS               MPU6050_AXIS_Z /* 竖装反面朝前/正面朝后时 Z 轴沿车体前后 */
#endif
#ifndef MPU6050_FWD_SIGN
#define MPU6050_FWD_SIGN               1
#endif
#if (MPU6050_YAW_AXIS > 2U) || (MPU6050_FWD_AXIS > 2U)
#error "MPU6050_YAW_AXIS and MPU6050_FWD_AXIS must be 0(X), 1(Y), or 2(Z)"
#endif
#define MPU6050_GYRO_SETTLE_MS         500U /* 唤醒/配置后等待，随后校验静止零偏（风扇停转）。 */
#define MPU6050_GYRO_BIAS_SAMPLES       32U /* 每窗名义 160 ms；静止质量门限不变。 */
#define MPU6050_GYRO_CALIBRATION_MS    5U
#define MPU6050_CALIBRATION_ATTEMPTS   5U /* 质量不合格时重采独立窗口，持续异常仍拒绝。 */
#define MPU6050_I2C_TIMEOUT_MS         2U
#define MPU6050_INIT_I2C_TIMEOUT_MS   25U /* 电机与风扇待机时允许更长初始化事务，运行期仍 2 ms。 */
/* 陀螺仪硬件配置：强制 ±2000 °/s 满量程（GYRO_CONFIG=0x18）防 200g 负压急弯数据饱和；
 * DLPF_CFG=2（98 Hz 带宽，内部 1 kHz 采样），相位滞后较 42 Hz 减半。 */
#ifndef MPU6050_DLPF_CFG
#define MPU6050_DLPF_CFG               2U
#endif
#define MPU6050_GYRO_CONFIG_2000DPS    0x18U
/* 运行期采样稳定性：1 kHz 陀螺输出与控制周期的相位竞争，DATA_RDY 偶发未置位保持上一帧。 */
#define MPU6050_RUNTIME_READ_RETRIES     1U
#define MPU6050_HEADING_FAULT_FRAMES     3U
#define MPU6050_STALE_TIMEOUT_MS       100U

/* MPU6050 俯仰防拿起保护：默认开启，只有 MPU6050_ENABLED=1 时生效。
 * 通过加速度计重力方向计算车体前后俯仰角的绝对值，超过 40° 连续
 * 50ms 后锁定停车；不参与原有水平面偏航导航。
 * 倒置安装仅改变符号，绝对值门槛保持不变。传感器 X 轴必须沿车体前后方向。
 */
#ifndef MPU6050_PITCH_STOP_ENABLED
#define MPU6050_PITCH_STOP_ENABLED     1
#endif
#if MPU6050_PITCH_STOP_ENABLED != 0 && MPU6050_PITCH_STOP_ENABLED != 1
#error "MPU6050_PITCH_STOP_ENABLED must be 0 or 1"
#endif
#define MPU6050_PITCH_STOP_DEG         40.0f
#define MPU6050_PITCH_CONFIRM_MS       50U
#define MPU6050_PITCH_FILTER_TAU_S     0.040f
/* 重力加速度偏离过大时姿态不可信（例如瞬态加速），不计入持续倾斜时间。 */
#define MPU6050_PITCH_MIN_G            0.70f
#define MPU6050_PITCH_MAX_G            1.30f

/* Historical retry switch retained for compatibility; route_resume always rejects. */
#ifndef ROUTE_AUTO_RESUME_ENABLED
#define ROUTE_AUTO_RESUME_ENABLED     1
#endif
#if ROUTE_AUTO_RESUME_ENABLED != 0 && ROUTE_AUTO_RESUME_ENABLED != 1
#error "ROUTE_AUTO_RESUME_ENABLED must be 0 or 1"
#endif

/* 预设路径执行轮数：1 单轮（末项 STOP 到点停车，默认），N 连续执行 N 轮，0 无限循环。
 * 当 repeat_count == 0 或尚未到达最后一轮时，末项 STOP 按 ROUTE_REPEAT_ACTION 转向通过，
 * 离口去重后返回第 0 项（须闭合赛道且路线表至少 2 行；1 行 STOP + repeat_count=0 将被 route_init 拒绝）。
 * 每次明确 START 清零已完成轮数；仅路径模式使用，赛道须能闭合回到首段。
 */
#ifndef ROUTE_REPEAT_COUNT
#define ROUTE_REPEAT_COUNT           1U
#endif
#if ROUTE_REPEAT_COUNT < 0 || ROUTE_REPEAT_COUNT > 4294967295ULL
#error "ROUTE_REPEAT_COUNT must be in 0..UINT32_MAX"
#endif

/* 多圈闭合动作（仅 ROUTE_REPEAT_COUNT != 1 时使用）：赛道A 左转 / 赛道B 右转。 */
#ifndef ROUTE_REPEAT_ACTION
#if ROUTE_SCHEME_IS_B
#define ROUTE_REPEAT_ACTION         RIGHT
#else
#define ROUTE_REPEAT_ACTION         LEFT
#endif
#endif

/* 两种控制模式共用的启动包络；按实际 dt 累计，不阻塞传感器与停车保护。 */
#ifndef STARTUP_RAMP_TIME_S
#define STARTUP_RAMP_TIME_S           0.30f /* 轻量化高推重比：0.3 s 快速爬升至巡航目标。 */
#endif

/* ==================== 无刷负压风扇启用开关与动态协同油门 ====================
 * 0：关闭负压风扇动态油门（PA15/TIM2_CH1 仍持续输出 ESC_IDLE_US 零油门脉宽
 *    [BLHeli_S 单向默认 1000 us / 双向 1500 us] 让已接电调解锁静音，
 *    强制锁定停转并跳过 START 后的预增压）；
 * 1：启用无刷负压风扇动态协同控制（可通过 -DESC_ENABLED=1 编译参数覆盖）。
 * 待机/停车/IMU 校准恒为 0；预增压计时结束即可起步，行驶中继续升至当前路段目标；
 * 行驶中随直道 / 弯前重刹 / 圆弧过弯动态调节负压，兼顾抓地力与电池压降。 */
#ifndef ESC_ENABLED
#define ESC_ENABLED                   1
#endif
#if ESC_ENABLED != 0 && ESC_ENABLED != 1
#error "ESC_ENABLED must be 0 or 1"
#endif
#define ESC_HARD_LIMIT                0.40f /* 单向 1400 us，编译参数只能进一步降低 */
#ifndef ESC_MAX_THROTTLE
#define ESC_MAX_THROTTLE              ESC_HARD_LIMIT
#endif
#ifndef ESC_PRECHARGE_THROTTLE
#define ESC_PRECHARGE_THROTTLE        0.10f /* 1100 us，起步后继续增压 */
#endif
#ifndef ESC_PRECHARGE_TIME_S
#define ESC_PRECHARGE_TIME_S          1.0f
#endif
#ifndef ESC_CRUISE_THROTTLE
#define ESC_CRUISE_THROTTLE           0.20f /* 1200 us，比赛路径直道 */
#endif
#ifndef ESC_BRAKE_THROTTLE
#define ESC_BRAKE_THROTTLE            0.30f /* 1300 us，入口制动 */
#endif
#ifndef ESC_CORNER_THROTTLE
#define ESC_CORNER_THROTTLE           0.30f /* 1300 us，转弯和临近角点 */
#endif
#ifndef ESC_PRECHARGE_SLEW_PER_S
#define ESC_PRECHARGE_SLEW_PER_S      0.10f
#endif
#ifndef ESC_SLEW_PER_S
#define ESC_SLEW_PER_S                0.60f /* 行驶油门变化率，STOP 仍直接归零 */
#endif
/* 末段长直线全速冲刺（ROUTE_STOP_SPRINT）关闭负压开关：
 * 出弯回正稳定且越过最小直道里程后将风扇油门平滑归零，降低裙边滚阻与电池压降。 */
#ifndef ESC_STOP_SPRINT_CUTOFF_ENABLED
#define ESC_STOP_SPRINT_CUTOFF_ENABLED 1
#endif
#if ESC_STOP_SPRINT_CUTOFF_ENABLED != 0 && ESC_STOP_SPRINT_CUTOFF_ENABLED != 1
#error "ESC_STOP_SPRINT_CUTOFF_ENABLED must be 0 or 1"
#endif
#ifndef ESC_STOP_SPRINT_CUTOFF_MIN_CM
#define ESC_STOP_SPRINT_CUTOFF_MIN_CM 10.0f
#endif
#ifndef ESC_STOP_SPRINT_MAX_YAW_RATE_RAD_S
#define ESC_STOP_SPRINT_MAX_YAW_RATE_RAD_S 1.5f
#endif
#ifndef ESC_NEAR_NODE_LOOKAHEAD_CM
#define ESC_NEAR_NODE_LOOKAHEAD_CM    (ROUTE_GATE_LOOKAHEAD_CM + 25.0f)
#endif

/* ==================== 二、普通 PWM 模式参数 ====================
 * 仅在开关为 0 时使用；以下指令采用 0～255 标尺，并受 MOTOR_PWM_LIMIT 限制。
 * PWM 用于调节平均驱动电压，不表示已知轮速；不得与 cm/s 参数混用。
 */
#define OPEN_LOOP_BASE_PWM          255.0f  /* 目标线居中时满占空比，按上升斜坡达到。 */
#define OPEN_LOOP_CORRECTION_MAX_PWM 127.5f /* 半差上限；外轮满输出时内轮最低为零。 */
#define OPEN_LOOP_HOLD_PWM           35.0f  /* 完全丢线期间的基础 PWM 上限，不主动加速；歧义沿用正常基准。 */
#define OPEN_LOOP_PWM_RISE_PER_S (OPEN_LOOP_BASE_PWM / STARTUP_RAMP_TIME_S)
#define OPEN_LOOP_POSITION_KP1        4.0f  /* 位置一次比例项（小偏差丝滑区）。 */
#define OPEN_LOOP_POSITION_KP2        1.2f  /* 位置二次项（大偏差急弯暴增拉回，无积分 I=0）。 */
#define OPEN_LOOP_POSITION_KD         0.08f /* 位置微分项，配合公共微分低通使用。 */

/* ==================== 三、轮径、计数比例与方向标定 ====================
 * 仅编码器模式要求这些尺寸有效且确认标志为 1；0 表示参数未知，禁止该模式启动。
 * 左右轮直径可独立标定，以补偿轮胎有效直径差异。
 * 每输出轮一圈计数必须已经包含减速比和 TI12 四倍频，不能重复乘入。
 * 若厂家只给电机轴单相每圈周期数，则输出轮计数约为该值 × 4 × 减速比。
 */
#define ODOMETRY_CALIBRATION_CONFIRMED 1    /* 沿用软件标定门禁确认；换轮后距离比例与转角仍待实测重标。 */
/* 历史：2026-10-23 独立 1 m 测试曾用 1.53 修正旧轮径；当前公共距离系数为 2.15。
 * 2026-11-02 更换 6.5 cm 轮后保留此系数和每圈计数 1560，均需按新轮重测。
 * 此系数只在每计数轮程处乘一次，里程、反馈轮速和编码器估计航向共用。
 * 2026-11-08 ST-Link 架空手转左轮 10 整圈实测：10641 计数（1064 计数/圈），
 * 而旧配置 780/1.5 等效 520 计数/圈，里程/轮速因此虚高 2.05 倍（表内 100 cm 实际只走 ~49 cm）。
 * 现改为计数 1064 + 系数 1.0：π×4.8/1064 = 0.01417 cm/计数，即每输出轮一圈 = 15.08 cm。
 * 轮径 4.8 cm 与贴地滚动周长仍需赛道实测复核。
 */
#define ODOMETRY_DISTANCE_SCALE       1.0f
/* 编码器轮差 → 车体转角的比例（打滑增益）。只用于 IMU 不可用时的降级估角；
 * IMU 可用时直接用实测航向，不乘此系数。
 *
 * 2026-11-10 实车差分实测（同一份固件、同一段赛道、同一条 90° CUSTOM_TURN 行）：
 *   IMU 初始化成功 → 车体实际正好 90°；IMU 初始化失败（编码器降级）→ 车体约 105°。
 * 两个分支控制律完全相同，唯一差别是 `turn` 的来源，因此 15° 全部来自估角偏小：
 * 估角 90° 时车体已经转了 105°，即 估计/真值 = 90/105。
 * 修正后的系数 = 旧值 × 实测/命令 = 0.641 × 105/90 ≈ 0.748。
 * （历史的 0.641 来自 2026-11-07 一次单点目测“估角 90.05°、实际约 75°”，
 *  与本次差分实测互相矛盾；差分实测只切换航向来源、其余全同，可信度更高，
 *  且与 2026-11-08 稳定性审计“0.641 使降级转向角系统性偏小”的判断一致。）
 *
 * 现场标定方法（下次可直接算出准确值，不必再目测）：
 *   1. 让车跑一条 90° 行并用 SWD 读 `follow.turn_exit[i].handoff_turn_rad`
 *      （进入 CLEARING 时的估角，单位 rad）；
 *   2. 量车体实际转角 A（度）；
 *   3. 新系数 = 当前系数 × A / (handoff_turn_rad × 180/π)。
 * 打滑随地面、胎压、电池电压变化，单点标定只保证量级；要求更高就每次换场地重标，
 * 或者让 IMU 保持健康（IMU 正常时本系数完全不参与）。
 * 允许的合理区间约 0.65~0.85；落在区间外先怀疑 WHEEL_TRACK_CM /
 * ODOMETRY_DISTANCE_SCALE 标定，而不是继续拧这个系数。 */
#ifndef ODOMETRY_HEADING_SCALE
#define ODOMETRY_HEADING_SCALE        0.748f
#endif
#ifndef LEFT_WHEEL_DIAMETER_CM
#define LEFT_WHEEL_DIAMETER_CM        2.5f  /* 轻量化新车轮胎直径 25 mm（2.5 cm），滚周 ~7.854 cm */
#endif
#ifndef RIGHT_WHEEL_DIAMETER_CM
#define RIGHT_WHEEL_DIAMETER_CM       2.5f  /* 右轮有效直径 25 mm，实车可独立微调补偿轮径差 */
#endif
/* 编码器接口模式：
 *   - ENCODER_MODE_PULSE_DIR (0, 默认)：步进 1000PPR 脉冲方波 + DIR 方向高低电平（WHEELTEC 6PIN 编码器）。
 *     A 脚（PA8 / PB6）接定时器 TI1 硬件外部时钟（上升沿 1 倍频计数，零中断开销），
 *     DIR 脚（PA9 / PB7）接普通 GPIO 输入在 1 kHz 控制周期读取方向并合成有符号 16 位计数。
 *     1000 PPR × 1:10 减速 = 10000 counts/rev。
 *   - ENCODER_MODE_QUADRATURE_X2 (1)：传统正交 AB 相 TI1 二倍频（20000 counts/rev）。
 *   - ENCODER_MODE_QUADRATURE_X4 (2)：传统正交 AB 相 TI12 四倍频（40000 counts/rev）。
 * 注意：STM32F103 硬件正交模式（TI1/TI12）对恒定 DIR 电平会在脉冲上升/下降沿正负抵消导致计数归零，
 * 因此 Pulse+DIR 编码器必须使用 ENCODER_MODE_PULSE_DIR！ */
#define ENCODER_MODE_PULSE_DIR        0U
#define ENCODER_MODE_QUADRATURE_X2    1U
#define ENCODER_MODE_QUADRATURE_X4    2U
#ifndef ENCODER_INPUT_MODE
#define ENCODER_INPUT_MODE            ENCODER_MODE_PULSE_DIR
#endif
#if ENCODER_INPUT_MODE != ENCODER_MODE_PULSE_DIR && \
    ENCODER_INPUT_MODE != ENCODER_MODE_QUADRATURE_X2 && \
    ENCODER_INPUT_MODE != ENCODER_MODE_QUADRATURE_X4
#error "ENCODER_INPUT_MODE must be PULSE_DIR(0), QUADRATURE_X2(1), or QUADRATURE_X4(2)"
#endif
#ifndef LEFT_COUNTS_PER_WHEEL_REV
#define LEFT_COUNTS_PER_WHEEL_REV   10000.0f /* 1000 PPR × 1:10 减速 × 上升沿 1x（须手转 10 圈实测校准） */
#endif
#ifndef RIGHT_COUNTS_PER_WHEEL_REV
#define RIGHT_COUNTS_PER_WHEEL_REV  10000.0f /* 右轮输出轴每整圈计数（须手转 10 圈实测校准） */
#endif
#ifndef WHEEL_TRACK_CM
#define WHEEL_TRACK_CM              12.0f    /* 两轮中心间距（12 cm） */
#endif
/* 16 路灰度传感器中心距驱动轮轴（枢轴）中心 17 cm。 */
#ifndef GRAY_FORWARD_OFFSET_CM
#define GRAY_FORWARD_OFFSET_CM       17.0f
#endif
/* 灰度传感器物理间距与半跨（最外通道到杆中心距）：
 * 16 路总长 12 cm（15 间隔 × 0.8 cm = 12.0 cm），半跨 GRAY_SENSOR_HALF_SPAN_CM = 6.0 cm。 */
#ifndef GRAY_SENSOR_PITCH_CM
#if GRAY_CHANNEL_COUNT == 16U
#define GRAY_SENSOR_PITCH_CM         (12.0f / 15.0f) /* 0.8f */
#else
#define GRAY_SENSOR_PITCH_CM         1.1f
#endif
#endif
#define GRAY_SENSOR_HALF_SPAN_CM     (0.5f * (float)(GRAY_CHANNEL_COUNT - 1U) * GRAY_SENSOR_PITCH_CM)
#define CORNER_RADIUS_CM             GRAY_FORWARD_OFFSET_CM
#define CORNER_MAX_HALF_RATIO         0.8f /* 圆弧航向修正有界，保证两轮目标均为正。 */
#define CORNER_HEADING_KP            8.0f /* 编码器轨迹航向误差到轮速半差。 */
#define ENCODER_LEFT_SIGN             1    /* 正转正计数，随电机极性同步翻转；新装底盘后须推车复核符号。 */
#define ENCODER_RIGHT_SIGN           -1    /* 正转正计数，随电机极性同步翻转；新装底盘后须推车复核符号。 */

/* ==================== 四、编码器采样与轮速量程 ====================
 * 1000 线高分辨率编码器量化噪声极低：硬件滤波降至 2 防高速丢脉冲，
 * 软件轮速低通时间常数由 30 ms 降至 10 ms，显著降低高速加减速与入弯滞后。 */
#ifndef ENCODER_INPUT_FILTER
#define ENCODER_INPUT_FILTER         2U     /* 适配 1000 线 × 1:10 高频脉冲，避免误滤 */
#endif
#ifndef VEHICLE_MAX_SPEED_CM_S
#define VEHICLE_MAX_SPEED_CM_S       240.0f /* 新底盘 25 mm 轮实测满 PWM 轮速初值，须实车标定！ */
#endif
#define ODOMETRY_MAX_SPEED_CM_S      650.0f /* 计数合理性检查轮速上界；超过按计数跳变故障。 */
#ifndef SPEED_FILTER_TAU_S
#define SPEED_FILTER_TAU_S           0.010f /* 1000 线高分辨率下 10 ms 轻滤波，延迟降为原来 1/3 */
#endif
#define WHEEL_TARGET_MAX_CM_S        500.0f /* 单轮瞬态目标速度天花板（供转向优先/差速压低内轮用）；路径表 cruise_speed 不得超过 VEHICLE_MAX_SPEED_CM_S。 */

/* 转向优先饱和开关：高速入弯/急纠偏外轮逼近满 PWM 时，压低共模油门以完整保留差模转向力矩，
 * 防止外轮饱和导致“推头”冲出弯道。 */
#ifndef SPEED_STEER_PRIORITY_ENABLED
#define SPEED_STEER_PRIORITY_ENABLED 1
#endif

/* ==================== 五、左右轮速度 PID 内环 ====================
 * 仅编码器模式使用；误差为目标速度减实测速度，单位 cm/s，最终输出为 PWM 指令。
 * 左右轮分别保存 PID 历史，前馈与 PID 相加后按 0～MOTOR_PWM_LIMIT 做抗饱和限幅。
 */
#define SPEED_KP                     1.8f  /* 速度比例系数。 */
#define SPEED_KI                     8.0f  /* 速度积分系数，实际积分使用 dt。 */
#define SPEED_KD                     0.0f  /* 速度微分系数初值，当前为 0。 */
#define SPEED_INTEGRAL_LIMIT         10.0f /* 速度误差积分的绝对值上限，积分单位为 cm。 */
/* 前馈 = 满 PWM 255 ÷ VEHICLE_MAX_SPEED_CM_S（25 mm 轮初值 255/240 ≈ 1.0625 PWM/(cm/s)；
 * 旧 48 mm 底盘曾实测 190 cm/s / 1.34，换新车模后须在直道实测 speed/(pwm/255) 外推校准）。 */
#define SPEED_FEEDFORWARD             (255.0f / VEHICLE_MAX_SPEED_CM_S)

/* ==================== 六、编码器反馈与堵转保护 ====================
 * 目标达到指定值而测得速度持续偏低时停车；反向反馈越过负阈值也会报故障。
 * 这些判断不能覆盖所有断线或打滑情况，阈值与超时须按编码器分辨率及启动特性标定。
 */
#define SPEED_STALL_TARGET_CM_S       3.0f  /* 目标至少达到此速度时才累计低速保护时间。 */
#define SPEED_STALL_MEASURED_CM_S     0.5f  /* 堵转低速判定阈值。 */
#define SPEED_STALL_TIMEOUT_S         0.350f /* 低速持续到此秒数即故障停车。 */
/* 单计数负反馈先撤去双轮驱动，持续/位移确认后锁定；零目标也检测。
 * 以下是未实测初值，待机不等同于已经验证的制动。 */
#define SPEED_REVERSE_THRESHOLD_CM_S  0.5f
#define SPEED_REVERSE_CONFIRM_S       0.050f
#define SPEED_REVERSE_CONFIRM_CM      0.10f
#define SPEED_REVERSE_IMMEDIATE_CM_S  5.0f

/* ==================== 七、串级转向外环（二次项非线性 PD）+ 内环（LADRC/PID）与速度规划 ====================
 * 外环（灰度位置偏差 -7..+7）输出期望偏航角速度 omega_ref (rad/s)，无积分项 I=0 防出弯甩尾；
 * 内环（500 Hz 陀螺仪角速度环，直连 1 kHz 零滞后角速度）输出左右轮目标半差（cm/s），正修正使左快右慢（右转）。
 */
#ifndef OUTER_KP1_RAD_S
#define OUTER_KP1_RAD_S               0.040f  /* 线性项：小偏差直道低增益，丝滑不画龙 */
#endif
#ifndef OUTER_KP2_RAD_S
#define OUTER_KP2_RAD_S               0.032f  /* 二次项：中小偏差温和拉回，保持直道稳态不放大 ±1 量化抖动 */
#endif
#ifndef OUTER_EDGE_KP2_RAD_S
#define OUTER_EDGE_KP2_RAD_S          0.270f  /* 外缘死区二次项（|e|>3 生效）：不干扰中内区直道稳态，平滑提升急弯曲率权限 */
#endif
#ifndef OUTER_KD_RAD_S
#define OUTER_KD_RAD_S                0.0014f /* 外环温和微分阻尼（防 ±1 离散灰度抖动放大，主阻尼由内环角速度承担） */
#endif
#ifndef OUTER_DERIVATIVE_TAU_S
#define OUTER_DERIVATIVE_TAU_S        0.012f
#endif
#ifndef OUTER_CURVE_SPEED_REF_CM_S
#define OUTER_CURVE_SPEED_REF_CM_S    90.0f   /* 速度增益参考：高速时按车速放大二次项保直道稳、急弯狠 */
#endif
#ifndef OUTER_CURVE_SPEED_MAX_SCALE
#define OUTER_CURVE_SPEED_MAX_SCALE   2.2f
#endif
#ifndef OUTER_MAX_YAW_RATE_RAD_S
#define OUTER_MAX_YAW_RATE_RAD_S      18.0f   /* 外环期望角速度饱和上限 (~1031 deg/s) */
#endif

/* 内环模式选择：1 = 一阶线性自抗扰 LADRC（默认首选）；2 = 高速位置式 PID（备选） */
#define STEER_INNER_LADRC             1U
#define STEER_INNER_PID               2U
#ifndef STEER_INNER_MODE
#define STEER_INNER_MODE              STEER_INNER_LADRC
#endif
#if STEER_INNER_MODE != STEER_INNER_LADRC && STEER_INNER_MODE != STEER_INNER_PID
#error "STEER_INNER_MODE must be STEER_INNER_LADRC(1) or STEER_INNER_PID(2)"
#endif

#define STEER_YAW_FF_CM_S_PER_RAD_S   (WHEEL_TRACK_CM / (2.0f * ODOMETRY_HEADING_SCALE))
#ifndef LADRC_B0
#define LADRC_B0                      6.0f    /* 系统控制增益估计 (rad/s²)/(cm/s)，约 1.5x 物理角加速度增益 */
#endif
#ifndef LADRC_WC_RAD_S
#define LADRC_WC_RAD_S                28.0f   /* 闭环带宽 ω_c (rad/s) */
#endif
#ifndef LADRC_WO_RAD_S
#define LADRC_WO_RAD_S                90.0f   /* 扩张状态观测器 ESO 带宽 ω_o (rad/s) */
#endif
#ifndef LADRC_Z2_LIMIT
#define LADRC_Z2_LIMIT                240.0f  /* 总扰动估计限幅 (rad/s²) */
#endif
#ifndef LADRC_Z2_LEAK_PER_S
#define LADRC_Z2_LEAK_PER_S           23.5f   /* 扰动泄漏阻尼，防低速静止或单边饱和漂移 */
#endif

#ifndef YAW_RATE_PID_KP
#define YAW_RATE_PID_KP               3.2f
#endif
#ifndef YAW_RATE_PID_KI
#define YAW_RATE_PID_KI               20.0f
#endif
#ifndef YAW_RATE_PID_KD
#define YAW_RATE_PID_KD               0.015f
#endif
#ifndef YAW_RATE_PID_INTEGRAL_LIMIT
#define YAW_RATE_PID_INTEGRAL_LIMIT   2.5f
#endif
#ifndef YAW_RATE_PID_DERIVATIVE_TAU_S
#define YAW_RATE_PID_DERIVATIVE_TAU_S 0.004f
#endif
#ifndef ENCODER_YAW_DAMPING_CM_S_PER_RAD_S
#define ENCODER_YAW_DAMPING_CM_S_PER_RAD_S 4.0f
#endif

#define POSITION_CURVE_SLOWDOWN       0.0f    /* 路径模式下最大位置偏差时的降速比例（保持 0，避免影响已标定包络）。 */
#ifndef PURE_CURVE_SLOWDOWN_MAX
#define PURE_CURVE_SLOWDOWN_MAX       0.35f   /* 纯巡线（PRESET_ROUTE_ENABLED=0）外缘大偏差(|pos|>3.5)最大降速比例。 */
#endif
#ifndef PURE_CORNER_MEMORY_MS
#define PURE_CORNER_MEMORY_MS         120U    /* 纯巡线急弯单边出线记忆时窗，供直角/45°盲区转向搜索使用。 */
#endif
#ifndef PURE_CORNER_MEMORY_CM
#define PURE_CORNER_MEMORY_CM         10.0f   /* 纯巡线急弯单边出线记忆距离窗（cm）。 */
#endif
#ifndef PURE_CORNER_CLEAR_CM
#define PURE_CORNER_CLEAR_CM          5.0f    /* 回到稳态居中直道后清除急弯记忆的距离阈值（cm）。 */
#endif
#ifndef PURE_CORNER_SEARCH_RADIUS_CM
#define PURE_CORNER_SEARCH_RADIUS_CM  9.5f    /* 纯巡线急弯转弯搜索半径（cm，保内轮正转扫线）。 */
#endif
#ifndef PURE_CORNER_SEARCH_MAX_CM
#define PURE_CORNER_SEARCH_MAX_CM     40.0f   /* 纯巡线急弯搜索最大弧长（cm），启用丢线停车时超限触发 LINE_STOP_LOST。 */
#endif
#ifndef PURE_CORNER_SEARCH_TIMEOUT_MS
#define PURE_CORNER_SEARCH_TIMEOUT_MS 1200U   /* 纯巡线急弯搜索最大时长（ms），启用丢线停车时超限触发 LINE_STOP_LOST。 */
#endif
#ifndef PURE_CORNER_SEARCH_MAX_TURN_RAD
#define PURE_CORNER_SEARCH_MAX_TURN_RAD 3.3f  /* 纯巡线急弯最大转角界限（支持 120°~135° 锐角折弯），启用丢线停车时超限触发 LINE_STOP_LOST。 */
#endif
#ifndef PURE_CORNER_TIGHTEN_START_RAD
#define PURE_CORNER_TIGHTEN_START_RAD 1.0f    /* 锐角折弯搜索：转角超过此值后半径线性收紧至枢轴半径。 */
#endif
#ifndef PURE_CORNER_TIGHTEN_END_RAD
#define PURE_CORNER_TIGHTEN_END_RAD   1.6f
#endif
#ifndef PURE_CORNER_PIVOT_RADIUS_CM
#define PURE_CORNER_PIVOT_RADIUS_CM   6.0f
#endif
#ifndef PURE_CORNER_MIN_SPEED_CM_S
#define PURE_CORNER_MIN_SPEED_CM_S    25.0f
#endif
/* 转弯速度功能独立开关：修改头文件后 pio run，不增加构建环境。 */
#ifndef TURN_APPROACH_SLOWDOWN_ENABLED
#define TURN_APPROACH_SLOWDOWN_ENABLED 1
#endif
#define JUNCTION_APPROACH_SPEED_CM_S 50.0f /* 未知长度末段总上限；转弯还受实际入弯慢速上限约束。 */
#define BRAKING_ACCEL_FILTER_TAU_S 0.080f /* 轮速差分/IMU 纵向加速度低通。 */
#define BRAKING_IMU_TILT_LIMIT_DEG 5.0f /* 相对静止基线超限则使用编码器差分。 */
#define BRAKING_REVERSE_MAX_MS 250U /* 每段累计反向力矩时间上限。 */
/* Only rows whose table cruise is at least this fast arm reverse braking, so the
 * normal-speed schemes keep the exact grey/decay behaviour while the fast twins
 * may use negative-PWM braking. */
#ifndef REVERSE_BRAKE_MIN_CRUISE_CM_S
#define REVERSE_BRAKE_MIN_CRUISE_CM_S 200
#endif
#define BRAKING_REVERSE_MIN_SPEED_CM_S 8.0f /* 低速前切断反向输出，禁止倒车。 */
#define BRAKING_REVERSE_GUARD_CM 3.0f /* 预留反向作用期间的距离/反应余量。 */
/* IMU X 正向和反向力矩需架空/低速核对后分别启用。未确认时仍以编码器差分规划，
 * 若被动减速不能满足距离约束，路径入口继续停车，不假定反转有效。 */
#ifndef BRAKING_IMU_ACCEL_SIGN_CONFIRMED
#define BRAKING_IMU_ACCEL_SIGN_CONFIRMED 0
#endif
#define BRAKING_IMU_ACCEL_SIGN 1
#ifndef BRAKING_REVERSE_HARDWARE_CONFIRMED
#define BRAKING_REVERSE_HARDWARE_CONFIRMED 0
#endif
#if (BRAKING_IMU_ACCEL_SIGN_CONFIRMED != 0 && BRAKING_IMU_ACCEL_SIGN_CONFIRMED != 1) || \
    (BRAKING_REVERSE_HARDWARE_CONFIRMED != 0 && BRAKING_REVERSE_HARDWARE_CONFIRMED != 1)
#error "Braking hardware confirmation flags must be 0 or 1"
#endif
#ifndef TURN_EXIT_ACCEL_ENABLED
#define TURN_EXIT_ACCEL_ENABLED        1
#endif
#ifndef MOTOR_REVERSE_BRAKE_ENABLED
#define MOTOR_REVERSE_BRAKE_ENABLED    0
#endif
#if BRAKING_REVERSE_HARDWARE_CONFIRMED && (!MOTOR_REVERSE_BRAKE_ENABLED || !PRESET_ROUTE_ENABLED)
#error "Reverse approach braking requires route and reverse motor control"
#endif
#if (TURN_APPROACH_SLOWDOWN_ENABLED != 0 && TURN_APPROACH_SLOWDOWN_ENABLED != 1) || \
    (TURN_EXIT_ACCEL_ENABLED != 0 && TURN_EXIT_ACCEL_ENABLED != 1) || \
    (MOTOR_REVERSE_BRAKE_ENABLED != 0 && MOTOR_REVERSE_BRAKE_ENABLED != 1)
#error "Turn speed switches must be 0 or 1"
#endif
#ifndef TURN_EXIT_ACCEL_CM_S2
#define TURN_EXIT_ACCEL_CM_S2        950.0f /* 轻量化+负压：出口确认对齐后全油门弹射提速斜率（匹配 0.60 负压抓地极限）。 */
#endif
/* 出弯对准缓冲：未完全对齐前保持稳健提速，避免出弯未回正即猛加速甩出赛道。 */
#ifndef POST_TURN_SLOW_ACCEL_CM_S2
#define POST_TURN_SLOW_ACCEL_CM_S2       280.0f
#endif
#ifndef POST_TURN_UNALIGNED_SPEED_CM_S
#define POST_TURN_UNALIGNED_SPEED_CM_S   95.0f
#endif
#ifndef POST_TURN_CENTER_LIMIT
#define POST_TURN_CENTER_LIMIT            1.5f
#endif
#ifndef POST_TURN_ALIGNED_HEADING_RAD
#define POST_TURN_ALIGNED_HEADING_RAD     0.06f /* ~3.4° */
#endif
#ifndef POST_TURN_ALIGNED_YAW_RATE_RAD_S
#define POST_TURN_ALIGNED_YAW_RATE_RAD_S  0.50f
#endif
#define REVERSE_BRAKE_MARGIN_CM_S      3.0f /* 实测高于目标此值才施加反向力矩。 */
#define REVERSE_BRAKE_KP              4.0f /* 超速差映射到反向PWM，非倒车目标。 */
#define REVERSE_BRAKE_MAX_PWM        80.0f /* 255标尺下的反向指令上限（实车核对后启用）。 */

/* 正常巡线外轮目标最多领先较快实测轮速 45 cm/s：释放 200g 轻量化高推重比直道爆发力。 */
#ifndef TRACKING_SPEED_LEAD_CM_S
#define TRACKING_SPEED_LEAD_CM_S     45.0f
#endif
#ifndef TARGET_RISE_CM_S2
#define TARGET_RISE_CM_S2           950.0f
#endif
/* ==================== 物理抓地模型与三档速度配置（可移植、赛道无关） ====================
 * 设计期物理参数（均可通过 -D 编译宏覆盖）：200 g 车重、1~5 N 负压、静摩擦 0.75 / 动摩擦 0.55。
 * SPEED_PROFILE:
 *   1 = 稳定版 (STABLE)  ：按最差负压(1 N)与动摩擦保守限速，稳定通过各类弯道与参数波动；
 *   2 = 快速版 (FAST)    ：提速并适度信任抓地，不追求 100% 盲过极锐角折弯；
 *   3 = 极速版 (EXTREME) ：尽可能优化直道/圆弧速度并满负压运行。 */
#ifndef VEHICLE_MASS_KG
#define VEHICLE_MASS_KG               0.2f
#endif
#ifndef GRAVITY_CM_S2
#define GRAVITY_CM_S2                 981.0f
#endif
#ifndef DOWNFORCE_MIN_N
#define DOWNFORCE_MIN_N               1.0f
#endif
#ifndef DOWNFORCE_MAX_N
#define DOWNFORCE_MAX_N               5.0f
#endif
#ifndef TIRE_MU_STATIC
#define TIRE_MU_STATIC                0.75f
#endif
#ifndef TIRE_MU_KINETIC
#define TIRE_MU_KINETIC               0.55f
#endif
#ifndef TRACTION_REAR_LOAD_SHARE
#define TRACTION_REAR_LOAD_SHARE      0.75f
#endif
#ifndef CURVE_GOVERNOR_MIN_SPEED_CM_S
#define CURVE_GOVERNOR_MIN_SPEED_CM_S 30.0f
#endif
#ifndef CURVE_GOVERNOR_SPEED_FLOOR_CM_S
#define CURVE_GOVERNOR_SPEED_FLOOR_CM_S 20.0f
#endif

#define SPEED_PROFILE_STABLE          1
#define SPEED_PROFILE_FAST            2
#define SPEED_PROFILE_EXTREME         3
#ifndef SPEED_PROFILE
#define SPEED_PROFILE                 SPEED_PROFILE_STABLE
#endif
#if SPEED_PROFILE != SPEED_PROFILE_STABLE && \
    SPEED_PROFILE != SPEED_PROFILE_FAST && \
    SPEED_PROFILE != SPEED_PROFILE_EXTREME
#error "SPEED_PROFILE must be SPEED_PROFILE_STABLE(1), SPEED_PROFILE_FAST(2), or SPEED_PROFILE_EXTREME(3)"
#endif

#define PROFILE_ESC_CRUISE_THROTTLE    ESC_MAX_THROTTLE
#if SPEED_PROFILE == SPEED_PROFILE_STABLE
#define PROFILE_LINE_SPEED_ESC_CM_S    120.0f
#define PROFILE_LINE_SPEED_NO_ESC_CM_S 100.0f
#define PROFILE_HOLD_SPEED_ESC_CM_S    100.0f
#define PROFILE_HOLD_SPEED_NO_ESC_CM_S  80.0f
#define PROFILE_DOWNFORCE_ASSUMED_N    DOWNFORCE_MIN_N
#define PROFILE_GRIP_MU                (0.8f * TIRE_MU_KINETIC)
#define PROFILE_TRACTION_MU            (0.85f * TIRE_MU_STATIC)
#elif SPEED_PROFILE == SPEED_PROFILE_FAST
#define PROFILE_LINE_SPEED_ESC_CM_S    150.0f
#define PROFILE_LINE_SPEED_NO_ESC_CM_S 125.0f
#define PROFILE_HOLD_SPEED_ESC_CM_S    120.0f
#define PROFILE_HOLD_SPEED_NO_ESC_CM_S 100.0f
#define PROFILE_DOWNFORCE_ASSUMED_N    2.0f
#define PROFILE_GRIP_MU                TIRE_MU_KINETIC
#define PROFILE_TRACTION_MU            (0.5f * (TIRE_MU_KINETIC + TIRE_MU_STATIC))
#else /* SPEED_PROFILE_EXTREME */
#define PROFILE_LINE_SPEED_ESC_CM_S    165.0f
#define PROFILE_LINE_SPEED_NO_ESC_CM_S 145.0f
#define PROFILE_HOLD_SPEED_ESC_CM_S    140.0f
#define PROFILE_HOLD_SPEED_NO_ESC_CM_S 115.0f
#define PROFILE_DOWNFORCE_ASSUMED_N    3.5f
#define PROFILE_GRIP_MU                (0.9f * TIRE_MU_STATIC)
#define PROFILE_TRACTION_MU            TIRE_MU_STATIC
#endif

#if ESC_ENABLED
#define PROFILE_ACTIVE_DOWNFORCE_N     PROFILE_DOWNFORCE_ASSUMED_N
#else
#define PROFILE_ACTIVE_DOWNFORCE_N     0.0f
#endif
#define PROFILE_GRIP_GRAVITY_CM_S2     (GRAVITY_CM_S2 * (1.0f + PROFILE_ACTIVE_DOWNFORCE_N / (VEHICLE_MASS_KG * 9.81f)))
#define PROFILE_LAT_ACCEL_CM_S2        (PROFILE_GRIP_MU * PROFILE_GRIP_GRAVITY_CM_S2)
#define PROFILE_TRACTION_ACCEL_CM_S2   (TRACTION_REAR_LOAD_SHARE * PROFILE_TRACTION_MU * PROFILE_GRIP_GRAVITY_CM_S2)

#ifndef LINE_FOLLOW_SPEED_CM_S
#if ESC_ENABLED
#define LINE_FOLLOW_SPEED_CM_S         PROFILE_LINE_SPEED_ESC_CM_S
#else
#define LINE_FOLLOW_SPEED_CM_S         PROFILE_LINE_SPEED_NO_ESC_CM_S
#endif
#endif

/* ==================== 八、丢线、全白/全黑/斑马线干扰与 20ms 历史航向保持 ====================
 * 全白(0x00)、全黑(0xFF)及多区域斑马线立即冻结灰度外环，锁定干扰前 20 ms 历史陀螺航向角，
 * 送入角速度内环保持笔直冲过干扰区；仅当采样明确返回可靠单线后再切回外环。
 */
#ifndef HOLD_SPEED_CM_S
#if ESC_ENABLED
#define HOLD_SPEED_CM_S                PROFILE_HOLD_SPEED_ESC_CM_S
#else
#define HOLD_SPEED_CM_S                PROFILE_HOLD_SPEED_NO_ESC_CM_S
#endif
#endif
#ifndef AMBIGUOUS_SPEED_CM_S
#define AMBIGUOUS_SPEED_CM_S           LINE_FOLLOW_SPEED_CM_S
#endif
#define HEADING_HOLD_LOOKBACK_MS     20U     /* 锁定进入干扰前 20 ms 的历史航向角，避开边沿畸变 */
#define HEADING_HOLD_KP_RAD_S_PER_RAD 4.5f   /* 航向保持外环比例：航向误差 -> 期望角速度 (rad/s) */
#define HEADING_HOLD_MAX_YAW_RATE_RAD_S 6.0f
/* 旁侧虚线并线时允许短暂保速。超窗后仍按普通失线时距保护。 */
#define DASH_BRIDGE_MS                 60U
#define DASH_BRIDGE_CM                 8.0f
#define APPROACH_HEADING_MEMORY_CM     8.0f /* 直线末端航向仅供近距离转角参考。 */
#define DASH_TRACK_RAD_PER_UNIT        0.10f /* 实线质心修正，受出口轴限幅 */
#define DASH_EXIT_WINDOW_CM            20.0f /* 只在出弯初段允许偏心重捕 */
#define DASH_EXIT_MATCH_CM             3.1f  /* 投影与观测横偏的最大残差 */
#define DASH_TIP_WINDOW_CM             28.0f /* 外侧末路只提供转向提示，不刷新失线计时 */
#define DASH_EXIT_MAX_RAD              0.42f /* 以出口轴为基准，最多偏约 24° */
#define DASH_GAP_RAD_PER_UNIT          0.08f /* 按最后可靠偏移回线，受 DASH_EXIT_MAX_RAD 限幅 */
#define DASH_EXIT_POSITION_LIMIT       4.2f  /* 出弯初期允许向虚线侧偏约 3.6 cm */
#define HEADING_KP_CM_S_PER_RAD       12.0f  /* 兼容动作/直行保持增益 (cm/s)/rad。 */
#define INTERFERENCE_TIMEOUT_MS     400U   /* 两模式共用：最后稳定观测起的异常总时限，单位 ms。 */
#ifndef INTERFERENCE_MAX_DISTANCE_CM
#define INTERFERENCE_MAX_DISTANCE_CM 15.0f /* 仅编码器模式：进入异常后允许的里程偏移上限，单位 cm。 */
#endif
/* 方框内发车直行捕线（比赛规则禁止压线发车）：
 * 收到 START 后立即保持初始姿态直行，忽略方框内无白线与方框边缘全白（不作为歧义处理），
 * 直到捕到连续 LINE_CONFIRM_SAMPLES 帧可靠窄线后才归零里程/路径原点并开始巡线。 */
#ifndef START_LINE_SEEK_SPEED_CM_S
#define START_LINE_SEEK_SPEED_CM_S  HOLD_SPEED_CM_S
#endif
#ifndef START_LINE_SEEK_TIMEOUT_MS
#define START_LINE_SEEK_TIMEOUT_MS  3000U
#endif
#ifndef START_LINE_SEEK_MAX_CM
#define START_LINE_SEEK_MAX_CM      80.0f
#endif

/* ==================== 九、方向无关路口候选与动作 ====================
 * 近期中心历史 + 任意侧分支，连续帧/位移联合确认。失线与单帧骤变不触发。
 */
#define JUNCTION_CONFIRM_SAMPLES       3U
#define JUNCTION_CONFIRM_DISTANCE_CM   0.10f
#define JUNCTION_EARLY_CONFIRM_SAMPLES  2U /* 仅目标普通左右转、同侧强中心分支提前确认。 */
#define JUNCTION_EARLY_CONFIRM_CM       0.05f
#define JUNCTION_EDGE_CONFIRM_SAMPLES    4U /* 弱证据：边缘L形或分离分支，不与强候选共用三帧门槛。 */
#define JUNCTION_EDGE_CONFIRM_CM        0.15f
#ifndef JUNCTION_EDGE_MAX_WIDTH
#if GRAY_CHANNEL_COUNT == 16U
#define JUNCTION_EDGE_MAX_WIDTH           4U /* 16 路 0.8 cm 间距下单条 2.0~2.5 cm 线宽为 2~4 路，>=5 路为真实分支，避免九宫格横移误杀。 */
#else
#define JUNCTION_EDGE_MAX_WIDTH           3U
#endif
#endif
#define JUNCTION_SMOOTH_POSITION_STEP    2.0f /* 重叠单线逐步横移，不能单凭移到边缘计数。 */
#define JUNCTION_CONFIRM_TIMEOUT_MS    100U
#define JUNCTION_CENTER_MEMORY_MS      250U
#define JUNCTION_CENTER_MEMORY_CM      1.5f
#define JUNCTION_ACTION_TIMEOUT_MS     3000U /* 90 degrees; larger custom angles scale proportionally. */
#define JUNCTION_STRAIGHT_TIMEOUT_MS   4500U
#define JUNCTION_CLEAR_TIMEOUT_MS      1500U
#define JUNCTION_TURN_MIN_RAD          1.35f /* Threshold scaling helper reference; exit requires actual target. */
#define JUNCTION_EXIT_CONFIRM_MS       50U
#define JUNCTION_EXIT_CONFIRM_CM       0.25f
/* 角度余量只配合加倍出口证据（100 ms / 0.5 cm）生效；
 * 余量 = 目标角 5%（直角 4.5°），满角度只需连续中心线帧数。
 * 动作超时仍不能豁免角度；错向/过转/超时保护不变。 */
#define JUNCTION_EXIT_ANGLE_MARGIN_RATIO 0.05f
#define JUNCTION_PASS_SPEED_CM_S       60.0f /* 非目标路口直行通过速度上限初值；仍受路段 cruise 封顶。 */
#define JUNCTION_TURN_MAX_RAD          2.1f
#define JUNCTION_WRONG_WAY_RAD         0.35f
#define JUNCTION_CENTER_LIMIT          2.0f
#define JUNCTION_CAPTURE_MIN_RAD       0.70f
#define JUNCTION_EXIT_ALIGNMENT_RAD    0.15f /* Capture alone does not certify a completed 90-degree turn. */
/* 旧表（turn_approach_cm==0）的 ±90° 轮轴接近距离（默认取探头前伸距）。 */
#define TURN_PIVOT_APPROACH_CM         GRAY_FORWARD_OFFSET_CM
/* 局部惯导滚动圆弧转弯（轻量化 + 负压默认主过弯方式）：
 * 半径 R=11.5 cm 与 12.5 cm 探头前伸高度匹配（确认角点即刻入弧）。 */
#ifndef CORNER_ARC_RADIUS_CM
#define CORNER_ARC_RADIUS_CM        11.5f
#endif
#ifndef CORNER_ARC_GRID_RADIUS_CM
#define CORNER_ARC_GRID_RADIUS_CM   10.0f
#endif
#ifndef CORNER_ARC_SPEED_CM_S
#define CORNER_ARC_SPEED_CM_S       80.0f
#endif
#ifndef CORNER_ARC_HEADING_KP
#define CORNER_ARC_HEADING_KP       28.0f
#endif
#ifndef CORNER_ARC_RADIAL_KP
#define CORNER_ARC_RADIAL_KP        0.16f
#endif
#ifndef CORNER_ARC_RADIAL_MAX_RAD
#define CORNER_ARC_RADIAL_MAX_RAD   0.45f
#endif
#ifndef CORNER_ARC_EXIT_DAMPING
#define CORNER_ARC_EXIT_DAMPING     4.5f
#endif
#ifndef CORNER_ARC_DIFF_SLEW_CM_S2
#define CORNER_ARC_DIFF_SLEW_CM_S2  2400.0f
#endif
#ifndef CORNER_ARC_ENTER_TOL_CM
#define CORNER_ARC_ENTER_TOL_CM     2.0f
#endif
#ifndef CORNER_ARC_ENTRY_LEAD_S
#define CORNER_ARC_ENTRY_LEAD_S     0.045f /* 500 Hz + 轻量化低滞后，前瞻时间减半 */
#endif
#define ARC_CLEAR_HALF_LIMIT_RATIO  0.35f /* 圆弧离口窄线纠偏时内轮保留至少 30% 外轮目标。 */
/* 九宫格入口仅用同向实测角速度预测差速收尾，完成判据仍看实测转角。 */
#define GRID_AXIS_TOL_RAD           0.25f /* 格内确认航向偏离设计来向过大时按实测重锚。 */
#define GRID_ENTRY_YAW_LEAD_S       0.050f
#define GRID_ENTRY_MAX_YAW_LEAD_RATIO 0.85f /* 至少保留 15% 实测余角用于收尾差速。 */
#define GRID_ENTRY_SPLIT_LAG_CM     2.5f /* 45° 两臂分开至外区时，探头已越过尖端。 */
#ifndef CORNER_ARC_CONFIRM_LAG_CM
#define CORNER_ARC_CONFIRM_LAG_CM   1.0f /* 500 Hz 下 2~3 帧确认滞后更短 */
#endif
#ifndef CORNER_ARC_NO_BRAKE_ENTRY_TOL_CM_S
#define CORNER_ARC_NO_BRAKE_ENTRY_TOL_CM_S 6.0f /* 弯前不降速圆弧（turn==cruise）允许微小 PID 超调，防误触 ROUTE_BRAKING */
#endif
#ifndef CORNER_ARC_NO_BRAKE_ENTRY_TOL_RATIO
#define CORNER_ARC_NO_BRAKE_ENTRY_TOL_RATIO 0.05f
#endif
#ifndef CORNER_ARC_MIN_LEG_MARGIN_CM
#define CORNER_ARC_MIN_LEG_MARGIN_CM 4.0f
#endif
#ifndef CORNER_ARC_MAX_DIFF_RATIO
#define CORNER_ARC_MAX_DIFF_RATIO   0.86f /* 最大差速占轴速比，保证内轮目标 >= 0.14*axle > 0。 */
#endif
#ifndef CORNER_ARC_MAX_EXTRA_DIFF_CM_S
#define CORNER_ARC_MAX_EXTRA_DIFF_CM_S 18.0f /* 允许相对名义曲率前馈的最大正超调差速，防外轮失控拉高。 */
#endif
#ifndef CORNER_ARC_SETTLE_RAD
#define CORNER_ARC_SETTLE_RAD       0.20f /* 收尾带下限，实际按角速度平方包络自适应扩展。 */
#endif
#ifndef CORNER_ARC_SETTLE_ACCEL_RAD_S2
#define CORNER_ARC_SETTLE_ACCEL_RAD_S2 32.0f /* 轻量化底盘收尾段角减速度包络基准（rad/s²），防止 35° 即提前拉扁圆弧冲深。 */
#endif
#ifndef CORNER_ARC_SETTLE_DAMPING
#define CORNER_ARC_SETTLE_DAMPING   4.5f /* 收尾段横摆角速度阻尼，防止到达设定角后惯性过冲。 */
#endif
#ifndef CORNER_ARC_SETTLE_MIN_DIFF_CM_S
#define CORNER_ARC_SETTLE_MIN_DIFF_CM_S 3.5f /* 收尾段到达设定角前的最小转向半差（cm/s）。 */
#endif
#ifndef CORNER_ARC_EXIT_TOL_RAD
#define CORNER_ARC_EXIT_TOL_RAD     0.02f /* 陀螺仪达到设定角的完成容差（~1.15°）。 */
#endif
#ifndef CORNER_ARC_MIN_PROGRESS_RATIO
#define CORNER_ARC_MIN_PROGRESS_RATIO 0.55f /* 判完成前的最小弧长进度比例，防入口噪声误触发。 */
#endif
#ifndef CORNER_ARC_EXIT_LEAD_S
#define CORNER_ARC_EXIT_LEAD_S      0.05f /* 兼容保留常量（现由陀螺仪达到设定角退出）。 */
#endif
#ifndef CORNER_ARC_EXIT_ANGLE_RAD
#define CORNER_ARC_EXIT_ANGLE_RAD   0.05f /* 兼容保留常量（现使用 CORNER_ARC_EXIT_TOL_RAD）。 */
#endif
/* 兼容保留常量：供旧夹具/仿真参考。 */
#ifndef CORNER_ARC_EXIT_TOL_CM
#define CORNER_ARC_EXIT_TOL_CM      6.0f
#endif
#ifndef CORNER_ARC_EXIT_ALONG_TOL_CM
#define CORNER_ARC_EXIT_ALONG_TOL_CM 6.0f
#endif

#define JUNCTION_APPROACH_TIMEOUT_MS   3000U
#define JUNCTION_CLEAR_MAX_CM          20.0f
#define STEERING_FEEDBACK_MIN_CM_S     5.0f
#define STEERING_FEEDBACK_MIN_HALF_CM_S 0.1f
#define JUNCTION_CAPTURE_MIN_TURN_CM_S  0.8f
#define JUNCTION_CAPTURE_CENTER_BIAS_CM_S 1.2f
#define JUNCTION_CAPTURE_HEADING_KP    8.0f
#define JUNCTION_TURN_TARGET_RAD       1.570796327f
/* 未标定的转弯初值：动作开始即限外轮目标，近目标角切换航向增益；阻尼不是物理制动。 */
#define JUNCTION_SETTLE_BAND_RAD       0.60f /* 临近目标角时切换到收敛航向增益。 */
#define JUNCTION_PASS_ALIGNED_RAD      0.10f /* 连续中心且回正至出口轴约5.7°后，释放临时过口航向。 */
#define JUNCTION_PASS_SETTLED_YAW_RAD_S 0.15f /* 稳定中心且低角速度也可释放，避免累积角误差保留旧轴。 */
#ifndef JUNCTION_SETTLE_SPEED_CM_S
#define JUNCTION_SETTLE_SPEED_CM_S    WHEEL_TARGET_MAX_CM_S /* 已解锁：转弯入弯门禁与动作外轮目标直接按表内 turn_speed 执行；保留常量供旧夹具/仿真同名对照。 */
#endif
#define JUNCTION_SETTLE_HEADING_KP    24.0f /* 近角度半差比例，受外轮上限约束。 */
#define JUNCTION_SETTLE_MAX_ERR_RAD    0.06f /* 误差大于它仍按满差速转，不进入比例尾段 */
#define JUNCTION_SETTLE_MIN_DIFF_CM_S   6.0f /* 比例尾段的最小轮速差，保证最后几度能转完 */
#define JUNCTION_YAW_DAMPING           2.5f /* (cm/s)/(rad/s)，输出轮速半差。 */
#define JUNCTION_YAW_FILTER_TAU_S      0.030f
#define JUNCTION_EXIT_SPEED_CM_S      70.0f /* 轻量化非圆弧转弯 CLEARING 上限 */

/* 紧凑切点枢轴角度 PID 控制器（位置式角度误差 + 近目标积分消除摩擦静差 + 500 Hz 零滞后陀螺角速度阻尼）：
 * 大角度误差饱和至 ±0.5*outer（外轮满速、内轮 0 紧凑定轴枢轴），临近目标角围绕常值轴速 base=0.5*outer
 * 对称差速主动制动外轮（允许反向半差刹停旋转惯性且不抬高轴心前冲速度），并在 ROUTE_CLEARING
 * 未确认居中出口窄线前持续闭环保持精确目标航向。 */
#ifndef PIVOT_ANGLE_PID_KP
#define PIVOT_ANGLE_PID_KP                380.0f /* (cm/s)/rad：角度误差比例增益 */
#endif
#ifndef PIVOT_ANGLE_PID_KI
#define PIVOT_ANGLE_PID_KI                 50.0f /* (cm/s)/(rad·s)：收尾带内积分增益，消除低速摩擦死区 */
#endif
#ifndef PIVOT_ANGLE_PID_KD
#define PIVOT_ANGLE_PID_KD                  7.5f /* (cm/s)/(rad/s)：直接角速度测量微分阻尼（匹配 0.60 负压实车旋转阻尼，消除末段 60 ms 爬行） */
#endif
#ifndef PIVOT_ANGLE_PID_INTEGRAL_BAND_RAD
#define PIVOT_ANGLE_PID_INTEGRAL_BAND_RAD  0.25f /* 仅在 |err| < ~14.3° 收尾区内开启积分，防大转角积分饱和过转 */
#endif
#ifndef PIVOT_ANGLE_PID_INTEGRAL_LIMIT
#define PIVOT_ANGLE_PID_INTEGRAL_LIMIT     12.0f /* 积分项输出贡献幅值上限 (cm/s) */
#endif
#ifndef PIVOT_CLEAR_MAX_YAW_RATE_RAD_S
#define PIVOT_CLEAR_MAX_YAW_RATE_RAD_S      1.6f /* ROUTE_CLEARING 允许交回灰度巡线的最大角速度 (rad/s) */
#endif
#ifndef PIVOT_CLEAR_MAX_OVERSHOOT_RAD
#define PIVOT_CLEAR_MAX_OVERSHOOT_RAD     0.025f /* ROUTE_CLEARING 允许灰度跟线的最大超调角 (~1.4°)，超限立即由角度 PID 锁回目标角 */
#endif

/* Count-navigation braking: measured calibration required before setting lengths. */
#ifndef BRAKING_CALIBRATION_CONFIRMED
#define BRAKING_CALIBRATION_CONFIRMED 1
#endif
#ifndef BRAKING_SAFE_DECEL_CM_S2
/* 轻量化 (<200g) + 0.60 无刷负压起调安全减速度（cm/s²）：
 * 滑行减速度在 200->100 cm/s 区间约 570->314 cm/s²，取 300 cm/s² + 6 cm 余量确保 240->70 cm/s 在锐角前稳妥降速。 */
#define BRAKING_SAFE_DECEL_CM_S2 300.0f
#endif
#define BRAKING_DISTANCE_MARGIN_CM 6.0f
#define BRAKING_TARGET_JERK_CM_S3 12000.0f /* 包络加速度爬升率：0.08 s 内达 1000 cm/s² 满斜率。 */
/* 高速直行弯前减速前馈：实测滑行减速度（145~168 cm/s²）是在零正向驱动下标定的；
 * 当实测轮速贴近弯前减速包络（领先量 4 cm/s 覆盖 30 ms 轮速滤波滞后）时，
 * 在 overspeed ∈ [0, fade_band] 内连续线性撤除共模前馈，overspeed <= 0 时保持 100% 稳态前馈
 * （避免降速到 turn_speed 后在路口前发生阶跃/极限环抖动），并仅在超速超过死区时清正向积分。 */
#define BRAKING_DECEL_ENGAGE_LEAD_CM_S    4.0f
#define BRAKING_DECEL_FF_SCALE            0.22f /* 兼容保留常量（现采用 [0, fade_band] 连续线性衰减）。 */
#define BRAKING_DECEL_STEER_MIN_CM_S      1.2f
#define BRAKING_DECEL_FADE_BAND_MIN_CM_S  3.0f
#define BRAKING_DECEL_FADE_BAND_RATIO     0.04f
#define BRAKING_DECEL_INTEGRAL_CLEAR_CM_S 1.5f
#define MPU6050_CALIBRATION_MAX_BIAS_LSB 328.0f
#define MPU6050_CALIBRATION_MAX_CENTRAL_SPAN_LSB 64.0f
/* ±2000 °/s 满量程上限 ≈ 34.9 rad/s；设 34.0 rad/s (~1948 °/s) 允许极速急弯，同时拦截满量程溢出。 */
#define MPU6050_MAX_YAW_RATE_RAD_S 34.0f
#define JUNCTION_SEARCH_TIMEOUT_MS 2000U
#define JUNCTION_SEARCH_MAX_CM 12.0f
#define JUNCTION_ENTRY_BRAKE_TIMEOUT_MS 2000U /* 入口滑行降速时限。 */
#define JUNCTION_ENTRY_BRAKE_MAX_CM 24.0f     /* 入口滑行降速距离。 */
#define JUNCTION_COUNT_CLEAR_MS 50U
#define JUNCTION_COUNT_CLEAR_CM 2.0f /* 离口重新武装距离：防同一路口尾缘重复计数；路口间距须大于此值。 */
#ifndef JUNCTION_STRAIGHT_EXIT_MAX_WIDTH
#if GRAY_CHANNEL_COUNT == 16U
#define JUNCTION_STRAIGHT_EXIT_MAX_WIDTH 6U /* 16 路直行/分叉出口：窄线居中且至多 6 路，侧边/宽图形不解锁。 */
#else
#define JUNCTION_STRAIGHT_EXIT_MAX_WIDTH 3U /* 直行/分叉出口：窄线居中且至多3路，侧边/宽图形不解锁。 */
#endif
#endif
#define JUNCTION_ADJACENT_EXIT_MS 20U /* 已确认转弯出口后，短中心走廊与新分离分支联合交接。 */
#define JUNCTION_ADJACENT_EXIT_CM 0.30f
#ifndef FORK_PASS_MIN_CM
#define FORK_PASS_MIN_CM 4.0f /* 分叉选边高速巡线：至少走过交汇点 4 cm 后再判单线离口。 */
#endif
#ifndef FORK_PASS_MAX_CM
#define FORK_PASS_MAX_CM 45.0f /* 分叉选边最大弧长界限，超限转有界恢复。 */
#endif

/* ==================== HEXAGON: generic INS circular-arc roundabout bounds ====================
 * Signed angle is net unwrapped yaw since action entry.
 */
#define HEXAGON_MAX_ANGLE_DEG          720.0f
#define HEXAGON_ACTION_TIMEOUT_MS    30000U /* Separate from ordinary 3000/4500 ms turns. */
#define HEXAGON_ACTION_MAX_CM         400.0f
#define HEXAGON_OVERANGLE_RAD           2.0943951f /* at most 120 deg after minimum yaw */

/* 兼容保留常量：route_cruise_speed() 不再以 70 cm / 60 cm/s 覆盖路径表内的 cruise_speed。 */
#ifndef ROUTE_SHORT_SPEED_CM_S
#define ROUTE_SHORT_SPEED_CM_S 60.0f
#endif
#define ROUTE_LONG_SEGMENT_CM 70.0f
/* RECOVERING: sustained loss since last confirmed narrow line, not phase duration. */
#define NAVIGATION_RECOVERY_MS 1200U
#define NAVIGATION_RECOVERY_CM 12.0f
#define NAVIGATION_RECOVERY_SPEED_CM_S 16.0f

/* ==================== 2026-11-07 pose (encoder/IMU) route navigation ====================
 * Mirrors /Users/zhendong/Documents/stm32car_simulator src/sim/config.ts.
 * The route table stores geometry lengths reduced by the 5 cm distance margin;
 * the absolute corner waypoint is recovered from the start pose plus the
 * cumulative (length, angle) chain. Ordinary positive-count rows require the
 * configured number of confirmed grey nodes; distance only plans speed and
 * drifting pose cannot authorize or veto these turns. Explicit short links,
 * HEXAGON and count-zero geometric rows retain their waypoint entry.
 * Straight symbol passage requires a confirmed narrow
 * exit before unlocking the count, including when pose navigation is enabled.
 * Host regression builds pass -DPOSE_NAV_ENABLED=0 to keep the legacy
 * grey-only contract; production keeps 1. */
#ifndef POSE_NAV_ENABLED
#define POSE_NAV_ENABLED 1
#endif
/* 表内行数上限。路线表是绝对几何：位姿导航（滚动圆弧、弯前包络、环岛校验）
 * 只在 count<=ROUTE_MAX_STEPS 时启用，超限的行数会被 route_init 判定为非法，
 * 而不是静默退化成纯灰度。2026-11-10 由 32 提到 64（方案 1 已用 30 行）。 */
#define ROUTE_MAX_STEPS 64U
/* 2026 决赛正式赛道起点位姿锚点（840×280 cm 场地；赛道A 朝北 -π/2，赛道B 朝南 +π/2）。 */
#ifndef ROUTE_START_X_CM
#define ROUTE_START_X_CM 51.8128f
#endif
#ifndef ROUTE_START_Y_CM
#if ROUTE_SCHEME_IS_B
#define ROUTE_START_Y_CM 121.7934f
#else
#define ROUTE_START_Y_CM 158.2066f
#endif
#endif
#ifndef ROUTE_START_HEADING_RAD
#if ROUTE_SCHEME_IS_B
#define ROUTE_START_HEADING_RAD 1.57079633f
#else
#define ROUTE_START_HEADING_RAD -1.57079633f
#endif
#endif
#define ROUTE_WAYPOINT_MARGIN_CM          5.0f
#ifndef ROUTE_GATE_LOOKAHEAD_CM
#define ROUTE_GATE_LOOKAHEAD_CM           (GRAY_FORWARD_OFFSET_CM + GRAY_SENSOR_HALF_SPAN_CM)
#endif
/* 15 cm 斜边投影到入弯方向为 10.61 cm。探头见斜边时已过第一个折点。 */
#define START_CORNER_SPEED_CM_S (ESC_ENABLED ? 110 : 80)
#define START_CORNER_RADIUS_CM (ESC_ENABLED ? 14.0f : 17.0f)
#define START_CORNER_LEAD_CM (ESC_ENABLED ? 22.0f : (GRAY_MASK_DISABLED ? 23.0f : 24.0f))
#define GAP_CROSS_SPEED_CM_S (ESC_ENABLED ? 240 : 200)
#define GAP_CROSS_RISE_CM_S2 (1.5f * (ESC_ENABLED ? TARGET_RISE_CM_S2 : 550.0f))
/* 三角形直道预接管。仅用于比赛路径的两段小半径惯导弧。 */
/* 从估计或校正后的 X 到首弧起点。屏蔽 S9 后横臂可能到 X 后半段才被识别。 */
#define TRIANGLE_APPROACH_CM (ESC_ENABLED ? 39.5f : (GRAY_MASK_DISABLED ? 38.5f : 38.0f))
#define TRIANGLE_X_LATE_CM 1.5f
#define TRIANGLE_RADIUS_CM (ESC_ENABLED ? 14.9f : 15.2f)
#define TRIANGLE_HEADING_KP (ESC_ENABLED ? 26.0f : 20.0f)
#define TRIANGLE_X_FROM_GAP_CM 144.4f
#define TRIANGLE_SPEED_CM_S (ESC_ENABLED ? 105 : 71)
#ifndef ESC_FAST_ARC_THROTTLE
#define ESC_FAST_ARC_THROTTLE ESC_MAX_THROTTLE /* 三角形及连续 KEEP 的后两段，沿用风扇斜坡 */
#endif
#define TRIANGLE_FAN_OFF_ENTRY_CM_S 68.0f
#define TRIANGLE_ARC_SPEED_SCALE 1.4f
#define TRIANGLE_DIFF_SLEW_CM_S2 (ESC_ENABLED ? 600.0f : 220.0f)
#define TRIANGLE_YAW_DAMPING (ESC_ENABLED ? 7.0f : 5.0f)
#define TRIANGLE_SETTLE_RAD (ESC_ENABLED ? 0.9f : 0.65f)
/* 减少离弧时的轮速余量，给弧间斜线纠偏和第二弧入口制动留出距离。 */
#define TRIANGLE_ARC_RISE_CM_S2 (ESC_ENABLED ? 260.0f : 350.0f)
#define TRIANGLE_ACCEL_START_RATIO (ESC_ENABLED ? 0.55f : 0.75f)
#define TRIANGLE_LINK_CM (ESC_ENABLED ? 22.5f : 24.0f)
#define TRIANGLE_LINK_TRIM_RAD (ESC_ENABLED ? 0.05f : 0.03f) /* 弧间斜线每单位位置的航向修正 */
/* 三角形与八字出口只按半轮距内的横偏修正航向，偏差为零时直行。 */
#define INS_EXIT_HALF_TRACK_CM (WHEEL_TRACK_CM * 0.5f)
#define TRIANGLE_EXIT_OFFSET_CM 27.4f /* 出口与来线平行，偏移方向与首弧转向相反 */

/* 直线与圆弧独立限速。短段的峰值取决于实测轮速、弯前包络和牵引力。 */
/* 八字沿来向整体前移，反向冲刺到同一终点的距离同步缩短。 */
#define EIGHT_ADVANCE_CM            5.0f
#define EIGHT_ENTRY_APPROACH_CM     ((ESC_ENABLED ? 12.0f : 11.0f) - EIGHT_ADVANCE_CM)
#define GRID_ENTRY_SPEED_CM_S       (ESC_ENABLED ? 110 : 94)
#define GRID_SPEED_CM_S             (ESC_ENABLED ? 100 : 67)
#define GRID_EXIT_SPEED_CM_S        (ESC_ENABLED ? 95 : 80)
#define JOG_ENTRY_SPEED_CM_S        (ESC_ENABLED ? 100 : 80)
/* [24] → [25] 两角间距 80 cm，上一弯原点已扣半轮距。按 R14 切点触发，
 * 无横臂时留 1.6 cm 里程余量，开扇另提前 2 cm。与灰度前置距、枢轴接近距独立。 */
#define DASH_FIRST_SEGMENT_CM       53.0f /* 提前规划减速，16 路扣前瞻后 30 cm 开窗 */
#define DASH_FIRST_NORMAL_CM        40.0f /* 此前需近期中心线和四帧横臂 */
#define DASH_FIRST_UNARMED_MAX_CM   69.0f /* 未建立原点时沿用原灰度找口上限 */
#define DASH_INS_TRIGGER_CM         (80.0f - WHEEL_TRACK_CM * 0.5f - 14.0f + 1.6f - (ESC_ENABLED ? 2.0f : 0.0f))
/* 末段探头到角的标称段距为 140 - 6 - 17 = 117 cm。灰度先确认，里程兜底。 */
#define DASH_INS_MIDDLE_CM          66.0f
#define DASH_LAST_ARM_CM            110.0f
#define DASH_INS_LAST_MIN_CM        117.0f
#define DASH_INS_LAST_CM            126.0f
#define DASH_INS_WINDOW_CM          2.0f
#define DASH_FIRST_SPEED_CM_S       (ESC_ENABLED ? 115 : 73)
#define DASH_LATE_CRUISE_CM_S       234
#define DASH_CORNER_SPEED_CM_S      (ESC_ENABLED ? 135 : 96)
#define DASH_EXIT_SPEED_CM_S        (ESC_ENABLED ? 135 : 96)
#define EIGHT_FORK_MIN_CM          57.0f
#define EIGHT_UPPER_SPEED_CM_S      (ESC_ENABLED ? 160 : 106)
#define EIGHT_LOWER_SPEED_CM_S      (ESC_ENABLED ? 155 : 106)
#define EIGHT_SPEED_CM_S            (ESC_ENABLED ? 150 : 106)
#define EIGHT_ENTRY_SPEED_CM_S      (ESC_ENABLED ? 100 : 75)
#define EIGHT_UPPER_RADIUS_CM       (ESC_ENABLED ? 29.0f : 26.0f)
#define EIGHT_CROSS_CM              (ESC_ENABLED ? 32.0f : 37.0f)
#define EIGHT_LOWER_RADIUS_CM       (ESC_ENABLED ? 29.0f : 30.0f)
#define EIGHT_RETURN_RADIUS_CM      30.0f
#define EIGHT_RETURN_CM             36.0f
/* 关扇实测外扩时同步收紧里程兜底，避免入口投影低估后继续直冲。 */
#define EIGHT_LINK_BASE_GAIN        2.25f
#define EIGHT_LINK_LEAD_GAIN        4.5f
#define EIGHT_LINK_MIN_CM           14.3f
#define EIGHT_LINK_MIN_PROJ_CM      140.0f
#define EIGHT_RETURN_PROJECTION_CM  (ESC_ENABLED ? 150.0f : 152.5f)
#define EIGHT_RETURN_LEAD_GAIN      (ESC_ENABLED ? 0.8f : 1.25f)
/* 启扇下环外扩且余下直线很短时，把末弧切点和半径一起往内收。 */
#define EIGHT_TIGHT_LEAD_CM         4.5f
#define EIGHT_TIGHT_LINK_PROJ_CM    18.0f
#define EIGHT_TIGHT_MAX_CM          6.0f
#define EIGHT_TIGHT_SEARCH_CM       3.0f
#define EIGHT_TIGHT_ADVANCE_GAIN    1.30f
#define EIGHT_TIGHT_SLEW_CM_S2      1500.0f
#define EIGHT_TIGHT_LOOK_S          0.048f
#define EIGHT_ALIGN_CM              12.0f
#define EIGHT_ACCEL_CM_S2           (ESC_ENABLED ? 660.0f : 340.0f)
#define EIGHT_DIFF_SLEW_CM_S2       480.0f
#define EIGHT_YAW_SCALE             0.92f
/* A/B 启扇共用，以陀螺反馈补偿偏航迟滞，保持原轴速。 */
#define EIGHT_ESC_YAW_DAMPING      12.0f
#define EIGHT_ESC_DIFF_SLEW_CM_S2  900.0f
#define EIGHT_ESC_SETTLE_RAD       0.22f
#define EIGHT_RETURN_AXIS_CM         168.884f /* 两环高度加 15 cm 短接线 */
#define EIGHT_RETURN_CAPTURE_MAX_CM 32.0f
#define EIGHT_RETURN_VISIBLE_MAX_CM 56.0f
#define EIGHT_RETURN_STEER_MIN_CM    1.0f
#define EIGHT_RETURN_LINE_INSIDE_CM  11.0f /* 估计的白线位置，留出与 15 cm 短边的间隔 */
#define EIGHT_RETURN_LINE_OUTSIDE_CM 8.0f
#define EIGHT_RETURN_LOOK_ANGLE_RAD  0.40f
#define EIGHT_RETURN_EDGE_MIN_CM     20.0f
#define EIGHT_RETURN_EDGE_INSIDE_CM  16.0f
#define EIGHT_RETURN_LINE_HOLD_CM    8.0f
#define EIGHT_RETURN_LINE_HOLD_MS    80U
#define EIGHT_RETURN_SWEEP_START_CM  2.0f
#define EIGHT_RETURN_SWEEP_INSIDE_CM 22.0f
#define EIGHT_RETURN_SWEEP_ALIGN_CM 100.0f
#define EIGHT_RETURN_TRIM_RAD        0.34f
/* 屏蔽 S9 时居中质心可能偏移，交接前多留航向余量。 */
#define EIGHT_RETURN_CAPTURE_ANGLE_RAD (!ESC_ENABLED ? 0.075f : GRAY_IGNORE_S9 ? 0.10f : 0.12f)
/* 弧间制动滑过切点时禁止迟起弧。 */
#define INS_NODE_OVERRUN_CM 10.0f
/* 八字出口纯惯导投影触发的最短段距。 */
#define EIGHT_RETURN_MIN_CM 9.0f
#ifndef ROUTE_FORK_ENABLED
#define ROUTE_FORK_ENABLED 1
#endif
#define INS_RETURN_MIN_GATE_CM 19.0f /* 旧表 CUSTOM_TURN 直冲 */
#define ROUTE_WAYPOINT_GATE_CM 12.0f /* 位姿横偏超过此值即改信灰度，且用于丢线窗口 arm */
#define ROUTE_WAYPOINT_EXIT_CM 14.0f /* pose turn hand-off distance from the corner */
#define ROUTE_WAYPOINT_EXIT_ANGLE_RAD 0.12f /* looser hand-off covers a faster pivot's residual */
#define BRAKING_ENVELOPE_MARGIN_CM 4.0f
#define ROUTE_CLEAR_POSE_CM 2.0f /* pose-mode clearance travel before the next row */
#define JUNCTION_CROSS_KP 2.0f /* (cm/s) differential per cm of pose cross-track */
#define POSE_PURSUIT_LOOKAHEAD_CM 30.0f
#ifndef STRAIGHT_YAW_DAMPING
#define STRAIGHT_YAW_DAMPING 2.8f /* 兼容保留常量（现由 500 Hz LADRC/PID 内环闭环控制角速度） */
#endif
/* Generic INS circular-arc roundabout parameters (dynamically anchored at entry). */
#define HEXAGON_ARC_RADIUS_CM          32.5f
#define HEXAGON_ARC_APPROACH_CM        (GRAY_FORWARD_OFFSET_CM + 6.0f)
#define HEXAGON_ARC_HEADING_KP         24.0f /* (cm/s)/rad wheel half-diff per rad tangent heading error */
#define HEXAGON_ARC_RADIAL_KP          0.04f /* rad tangent heading trim per cm of (r - R) radial error */
#define HEXAGON_ARC_RADIAL_MAX_RAD     0.25f /* max radial heading trim (rad) */
#define HEXAGON_ARC_YAW_DAMPING         1.5f /* (cm/s)/(rad/s) on yaw-rate error (yaw_rate - omega_ref) */
#define HEXAGON_ARC_EXIT_TOL_RAD       0.05f /* unwrapped angle completion tolerance (~2.9 deg) */
#define HEXAGON_ARC_MIN_PROGRESS_RATIO 0.75f /* min axle arc travel ratio before exit can complete */

#endif
