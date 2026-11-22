#ifndef MOTION_CONFIG_H
#define MOTION_CONFIG_H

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

/* 预设路径开关：0 仅沿白线巡线，1 按 route_table.c 执行距离/路口/STOP。
 * 当前为 1；设 0 可单独测试巡线，仍保留明确启动、丢线及故障停车。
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
#define MPU6050_POWER_SETTLE_MS         100U /* 模块电源启动后再探测，电机保持待机。 */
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
#define MPU6050_YAW_AXIS               MPU6050_AXIS_Y /* 竖装默认 Y 轴竖直；若 X/Z 轴竖直请改此处 */
#endif
#ifndef MPU6050_YAW_SIGN
#define MPU6050_YAW_SIGN               1              /* 右转为正，符号相反时改为 -1 */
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
/* 运行期采样稳定性：1 kHz 陀螺输出 vs 500 Hz 控制周期，DATA_RDY 偶发相位竞争保持上一帧。 */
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

/* 预设路径执行轮数：0 无限循环，1 单轮，N 连续执行 N 轮。
 * 非最后一轮的末项 STOP 按 ROUTE_REPEAT_ACTION 转向通过，离口去重后返回第 0 项。
 * 每次明确 START 清零已完成轮数；仅路径模式使用，赛道须能闭合回到首段。
 */
#ifndef ROUTE_REPEAT_COUNT
#define ROUTE_REPEAT_COUNT           0U
#endif
#if ROUTE_REPEAT_COUNT < 0 || ROUTE_REPEAT_COUNT > 4294967295ULL
#error "ROUTE_REPEAT_COUNT must be in 0..UINT32_MAX"
#endif

/* 当前闭合赛道末项需要左转；可选 LEFT / RIGHT / STRAIGHT。 */
#define ROUTE_REPEAT_ACTION         LEFT

/* 两种控制模式共用的启动包络；按实际 dt 累计，不阻塞传感器与停车保护。 */
#ifndef STARTUP_RAMP_TIME_S
#define STARTUP_RAMP_TIME_S           0.30f /* 轻量化高推重比：0.3 s 快速爬升至巡航目标。 */
#endif

/* ==================== 无刷负压风扇动态协同油门 ====================
 * 待机/停车/IMU 校准恒为 0；START 后先按 ESC_PRECHARGE_THROTTLE 预建立负压再放车轮起步；
 * 行驶中随直道 / 弯前重刹 / 圆弧过弯动态调节负压，兼顾抓地力与电池压降。 */
#ifndef ESC_PRECHARGE_THROTTLE
#define ESC_PRECHARGE_THROTTLE        0.45f
#endif
#ifndef ESC_PRECHARGE_TIME_S
#define ESC_PRECHARGE_TIME_S          0.25f
#endif
#ifndef ESC_CRUISE_THROTTLE
#define ESC_CRUISE_THROTTLE           0.40f
#endif
#ifndef ESC_BRAKE_THROTTLE
#define ESC_BRAKE_THROTTLE            0.85f
#endif
#ifndef ESC_CORNER_THROTTLE
#define ESC_CORNER_THROTTLE           0.85f
#endif
#ifndef ESC_SLEW_PER_S
#define ESC_SLEW_PER_S                3.5f
#endif

/* ==================== 二、普通 PWM 模式参数 ====================
 * 仅在开关为 0 时使用；以下指令采用 0～255 标尺，并受 MOTOR_PWM_LIMIT 限制。
 * PWM 用于调节平均驱动电压，不表示已知轮速；不得与 cm/s 参数混用。
 */
#define OPEN_LOOP_BASE_PWM          255.0f  /* 目标线居中时满占空比，按上升斜坡达到。 */
#define OPEN_LOOP_CORRECTION_MAX_PWM 127.5f /* 半差上限；外轮满输出时内轮最低为零。 */
#define OPEN_LOOP_HOLD_PWM           35.0f  /* 完全丢线期间的基础 PWM 上限，不主动加速；歧义沿用正常基准。 */
#define OPEN_LOOP_PWM_RISE_PER_S (OPEN_LOOP_BASE_PWM / STARTUP_RAMP_TIME_S)
#define OPEN_LOOP_POSITION_KP         8.0f  /* 位置比例项，输出左右 PWM 的半差。 */
#define OPEN_LOOP_POSITION_KI         0.0f  /* 位置积分项初值，未标定前暂不启用。 */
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
/* 编码器倍频模式：1000 线 × 1:10 减速箱在 TI12 四倍频下高达 40000 counts/rev，
 * 在 16 位定时器高速/最长间隔下容易逼近 32768 半量程溢出。
 * 默认使用 TI1 二倍频（20000 counts/rev，单计 3.9 um 精度已远超机械公差）；
 * 若 1000 线实测装在输出轮轴（4000 counts/rev），可改为 ENCODER_QUADRATURE_X4 并填入实测计数。 */
#define ENCODER_QUADRATURE_X2         1U
#define ENCODER_QUADRATURE_X4         2U
#ifndef ENCODER_QUADRATURE_MODE
#define ENCODER_QUADRATURE_MODE       ENCODER_QUADRATURE_X2
#endif
#ifndef LEFT_COUNTS_PER_WHEEL_REV
#define LEFT_COUNTS_PER_WHEEL_REV   20000.0f /* 1000 线 × 1:10 减速 × TI1 二倍频（须手转 10 圈实测校准） */
#endif
#ifndef RIGHT_COUNTS_PER_WHEEL_REV
#define RIGHT_COUNTS_PER_WHEEL_REV  20000.0f /* 右轮输出轴每整圈计数（须手转 10 圈实测校准） */
#endif
#ifndef WHEEL_TRACK_CM
#define WHEEL_TRACK_CM              14.0f    /* 两轮中心间距（cm），按新车实测修改 */
#endif
/* 轻量化前伸优化：从 24 cm 缩短至 12.5 cm（推荐 11~14 cm 黄金区间）：
 *   1) 与 R=11.5 cm 高速圆弧切点完美对齐，确认路口即刻丝滑切入圆弧；
 *   2) 30 cm 短段留出 ~13.6 cm 直线余量，彻底解决短连接被探头跨过问题；
 *   3) 相对 24 cm 前伸件转动惯量 mL² 暴降 ~72%，出弯偏角 10° 仍不丢线。 */
#ifndef GRAY_FORWARD_OFFSET_CM
#define GRAY_FORWARD_OFFSET_CM       12.5f
#endif
/* 8 路杆的半跨：权重 -7～+7 共 3.5 个单位，通道间距 1.1 cm，最外通道距杆中心 3.85 cm。 */
#define GRAY_SENSOR_PITCH_CM         1.1f
#define GRAY_SENSOR_HALF_SPAN_CM     (3.5f * GRAY_SENSOR_PITCH_CM)
#define CORNER_RADIUS_CM             GRAY_FORWARD_OFFSET_CM
#define CORNER_MAX_HALF_RATIO         0.8f /* 圆弧航向修正有界，保证两轮目标均为正。 */
#define CORNER_HEADING_KP            8.0f /* 编码器轨迹航向误差到轮速半差。 */
#define ENCODER_LEFT_SIGN            -1    /* 正转正计数，新装底盘后须推车复核符号。 */
#define ENCODER_RIGHT_SIGN            1    /* 正转正计数，新装底盘后须推车复核符号。 */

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
#define WHEEL_TARGET_MAX_CM_S        500.0f /* 单轮目标速度天花板；路径表 cruise/turn 均不得超过。 */

/* 转向优先饱和开关：高速入弯/急纠偏外轮逼近满 PWM 时，压低共模油门以完整保留差模转向力矩，
 * 防止外轮饱和导致“推头”冲出弯道。 */
#ifndef SPEED_STEER_PRIORITY_ENABLED
#define SPEED_STEER_PRIORITY_ENABLED 1
#endif
/* 速度调度外环增益：高速直道按 speed 自动柔和灰度离散阶跃增益，配合加强的陀螺仪角速度内环
 * （STRAIGHT_YAW_DAMPING）消除 <200g 车身高频画龙。 */
#ifndef STEER_SPEED_SCHED_REF_CM_S
#define STEER_SPEED_SCHED_REF_CM_S   120.0f
#endif
#ifndef STEER_SPEED_SCHED_MIN_GAIN
#define STEER_SPEED_SCHED_MIN_GAIN   0.55f
#endif

/* ==================== 五、左右轮速度 PID 内环 ====================
 * 仅编码器模式使用；误差为目标速度减实测速度，单位 cm/s，最终输出为 PWM 指令。
 * 左右轮分别保存 PID 历史，前馈与 PID 相加后按 0～MOTOR_PWM_LIMIT 做抗饱和限幅。
 */
#define SPEED_KP                     1.2f  /* 速度比例系数。 */
#define SPEED_KI                     8.0f  /* 速度积分系数，实际积分使用 dt。 */
#define SPEED_KD                     0.0f  /* 速度微分系数初值，当前为 0。 */
#define SPEED_INTEGRAL_LIMIT         10.0f /* 速度误差积分的绝对值上限，积分单位为 cm。 */
/* 前馈 = 满 PWM 255 ÷ VEHICLE_MAX_SPEED_CM_S = 255/190 ≈ 1.34 PWM/(cm/s)。
 * 2026-11-08 实测断驱点 pwm/v ≈ 1.33，与此一致；旧的 255/500=0.51 只有实际
 * 需要的 40%，目标 160 时前馈 82 + Kp 23 + 积分上限 80 卡在 185，实测只能到 140。 */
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

/* ==================== 七、白线位置外环与目标速度规划 ====================
 * 仅编码器模式使用；位置误差来自 -7～+7 权重，PID 输出为两轮目标速度的半差（cm/s）。
 * 正修正使左目标速度大、右目标速度小，期望向右转；普通 PWM 模式使用上方独立参数。
 */
#define POSITION_KP_CM_S              2.0f   /* 白线位置比例系数。 */
#define POSITION_KI_CM_S              0.0f   /* 白线位置积分系数初值。 */
#define POSITION_KD_CM_S              0.025f /* 白线位置微分系数。 */
#define POSITION_CURVE_SLOWDOWN       0.0f  /* 最大位置偏差时，相对路段基础速度的降速比例。 */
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
#define TURN_EXIT_ACCEL_CM_S2        1000.0f /* 轻量化+负压：出口确认对齐后全油门弹射提速斜率。 */
#endif
/* 出弯对准缓冲：轻量化车身回正极快，提高未完全对齐前的下限避免出弯拖泥带水。 */
#ifndef POST_TURN_SLOW_ACCEL_CM_S2
#define POST_TURN_SLOW_ACCEL_CM_S2       250.0f
#endif
#ifndef POST_TURN_UNALIGNED_SPEED_CM_S
#define POST_TURN_UNALIGNED_SPEED_CM_S   90.0f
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
#define TARGET_RISE_CM_S2           1000.0f
#endif
#define LINE_FOLLOW_SPEED_CM_S        50.0f /* 编码器仅巡线时的基础速度；路径模式改用表中 cruise_speed。 */

/* ==================== 八、丢线、图形干扰与航向保持 ====================
 * 两模式均冻结普通位置 PID，并从最后稳定白线起计时；孤立有效帧不刷新预算。
 * 歧义按 AMBIGUOUS_SPEED_CM_S 限速；完全丢线按 HOLD_SPEED_CM_S 保持。编码器纠正估计航向并检查厘米距离；PWM 衰减历史差值。
 */
#define HOLD_SPEED_CM_S              40.0f   /* 编码器模式完全丢线保持的基础速度上限，单位 cm/s。 */
#define AMBIGUOUS_SPEED_CM_S         80.0f   /* 宽线/多区域歧义期间的基础速度上限，单位 cm/s。 */
#define HEADING_KP_CM_S_PER_RAD       12.0f /* 每 rad 航向误差产生的目标速度半差，单位 (cm/s)/rad。 */
#define INTERFERENCE_TIMEOUT_MS     400U   /* 两模式共用：最后稳定观测起的异常总时限，单位 ms。 */
#define INTERFERENCE_MAX_DISTANCE_CM 8.0f  /* 仅编码器模式：进入异常后允许的里程偏移上限，单位 cm。 */

/* ==================== 九、方向无关路口候选与动作 ====================
 * 近期中心历史 + 任意侧分支，连续帧/位移联合确认。失线与单帧骤变不触发。
 */
#define JUNCTION_CONFIRM_SAMPLES       3U
#define JUNCTION_CONFIRM_DISTANCE_CM   0.10f
#define JUNCTION_EARLY_CONFIRM_SAMPLES  2U /* 仅目标普通左右转、同侧强中心分支提前确认。 */
#define JUNCTION_EARLY_CONFIRM_CM       0.05f
#define JUNCTION_EDGE_CONFIRM_SAMPLES    4U /* 弱证据：边缘L形或分离分支，不与强候选共用三帧门槛。 */
#define JUNCTION_EDGE_CONFIRM_CM        0.15f
#define JUNCTION_EDGE_MAX_WIDTH           3U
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
/* 显式短连接到角找线：位置权重±3约为探头观测中心偏移±1.65 cm。
 * 仍须单区至多3路、连续3帧、出口航向合格；普通出口保留±2。 */
#define JUNCTION_SHORT_LINK_EXIT_POSITION_LIMIT 3.0f
/* 2026-11-11 Q13: 三路偏边出口只在截止前约55 ms可见。短连接另需
 * 同侧连续采样、逐帧出口轴航向合格与实际前进，不能把单帧扫线当出口。 */
#define JUNCTION_SHORT_LINK_EXIT_EDGE_STABLE_MS 50U
#define JUNCTION_SHORT_LINK_EXIT_EDGE_STABLE_CM 0.5f
#define JUNCTION_CAPTURE_MIN_RAD       0.70f
#define JUNCTION_EXIT_ALIGNMENT_RAD    0.15f /* Capture alone does not certify a completed 90-degree turn. */
/* 旧表（turn_approach_cm==0）的 ±90° 轮轴接近距离。
 * 当前路径表的正值由 route_table.c 两个宏直接配置：普通直角 4 cm、三极管 6 cm，
 * 不叠加本常量。以下为旧几何依据：节点由 8 路杆先看到（杆在轮轴前 GRAY_FORWARD_OFFSET_CM=24 cm），
 * 而原地枢轴是绕轮轴旋转、轮轴本身不前进，所以“探头到角点”就等于“轮轴到角点”：
 * 从灰度确认路口到起转应走满 24 cm。该值与仿真器 TURN_PIVOT_APPROACH_CM 同步。
 * 2026-11-10 实车：取 24 - track/2 = 17 cm 时，枢轴在角点前 6.5 cm 起转，转完轮轴
 * 停在出弯线外侧 6.5 cm，24 cm 前伸的探头看不到线 → 盲行、与线平行、丢线停车。
 * 另：旧记录“用户要求检测到路口再走 10 cm”已被用户明确否认，不要再采用 10 cm。 */
#define TURN_PIVOT_APPROACH_CM         GRAY_FORWARD_OFFSET_CM
/* 2026-11-12 用户实车要求：三极管角点再提前几厘米起转，让枢轴中心落在角点
 * （三极管中心），而不是“晚一口”在角点之后。几何枢轴行本来已按“角点前半
 * 个轮距”起转；本常量把它们再沿入口方向前移这么多，直接抵消实车残余的
 * 提前/滞后。三极管 V 形斜臂沿导线提前约 3.5~4.9 cm，故取 4 cm 为初值。
 * 只作用于三极管角点行（表内第 9 列 = TURN_TRANSISTOR_STRAIGHT_CM），
 * 普通直角行与 R17 95 cm 行不变。0 关闭。 */
/* 三极管角点的枢轴按“确认点”定位，而不是只靠累积里程的角点估计：
 * 探头在车轴前 24 cm，8 路杆半跨 3.85 cm，三极管 V 形斜臂沿导线提前约 4 cm，
 * 因此从确认到起转应为 24 + 3.85 − 7(半个轮距) − 4 ≈ 16.85 cm。累积里程
 * 每行会有几厘米误差，用固定提前量补偿会“修好这行、弄坏上一行”
 * （2026-11-12 实车：+6 cm 提前量把 Q18 变成提前转）。 */
/* 三极管角点枢轴最大前伸：随 GRAY_FORWARD_OFFSET_CM 自动联动，不再硬编码旧 24 cm 数值。 */
#ifndef TRANSISTOR_NODE_APPROACH_MAX_CM
#define TRANSISTOR_NODE_APPROACH_MAX_CM \
    (GRAY_FORWARD_OFFSET_CM + GRAY_SENSOR_HALF_SPAN_CM - 0.5f * WHEEL_TRACK_CM - 2.0f)
#endif
/* 虚线行（x=55 的 5/5 cm 虚线）特殊处理：转弯进入虚线后，24 cm 前伸杆经常正好
 * 落在两个短划之间的空白上，被误判成丢线。虚线行（以及进入它的那一行）放宽
 * 有界丢线窗口，按位姿航向直行捕线，而不是 2000 ms/30 cm 就停车。 */
#ifndef DASHED_HOLD_LOSS_MS
#define DASHED_HOLD_LOSS_MS 3200U
#endif
#ifndef DASHED_HOLD_LOSS_CM
#define DASHED_HOLD_LOSS_CM 50.0f
#endif
/* 虚线行内的路口判据（用户 2026-11-12）：短划只有窄窄一条，不能当路口；
 * 只有末端那一条“一排光电管全检测到”的实线才算。车身与实线有夹角时可能有
 * 几个通道漏检，所以按覆盖 8 路中的至少 6 路计，短划（1~3 路）一律不计数。 */
/* 虚线行盲行余量（超出整行长度后仍允许的距离，cm）。 */
#ifndef DASHED_HOLD_EXTRA_CM
#define DASHED_HOLD_EXTRA_CM 15.0f
#endif
#ifndef DASHED_NODE_MIN_WHITE
#define DASHED_NODE_MIN_WHITE 6U
#endif
/* 转弯进入虚线行时的惯导角度完成容差（rad）：虚线行冻结位置 PID 且不补横偏，
 * 不能沿用普通直角 0.12 rad (~6.9°) 的提前交棒余量，必须按陀螺仪转到位再进虚线。 */
#ifndef DASHED_ENTRY_EXIT_ANGLE_RAD
#define DASHED_ENTRY_EXIT_ANGLE_RAD 0.02f
#endif
/* 用户 2026-11-12 实车（R25）：短连接转弯再提前 1 cm 起转，让出弯后探头
 * 落在电阻图形之前，出弯线更容易捕到。0 = 保持“半个轮距”几何。 */
#ifndef SHORT_LINK_TURN_EARLY_CM
#define SHORT_LINK_TURN_EARLY_CM 1.0f
#endif
/* 宽线（空心电阻/极板）不是歧义：出口搜索在图形下允许额外延长一次
 * （COMPONENT_CROSS_MS / MAX_CM），不再把 R25 这类元件当丢线停车。 */
#ifndef EXIT_COMPONENT_EXTEND_ENABLED
#define EXIT_COMPONENT_EXTEND_ENABLED 1
#endif
/* 保留的微调量：在按确认点定位的基础上再提前/延后（0 = 按上面的几何值）。 */
#ifndef TRANSISTOR_PIVOT_LEAD_CM
#define TRANSISTOR_PIVOT_LEAD_CM       0.0f
#endif
/* 表内第 9 列达到该值即视为三极管角点（与 route_table.c TURN_TRANSISTOR_STRAIGHT_CM 同步）。 */
#ifndef TRANSISTOR_PIVOT_APPROACH_MIN_CM
#define TRANSISTOR_PIVOT_APPROACH_MIN_CM 8.0f
#endif
/* 局部惯导滚动圆弧转弯（轻量化 + 负压默认主过弯方式）：
 * 半径 R=11.5 cm 与 12.5 cm 探头前伸高度匹配（确认角点即刻入弧）。 */
#ifndef CORNER_ARC_RADIUS_CM
#define CORNER_ARC_RADIUS_CM        11.5f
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
#ifndef CORNER_ARC_CONFIRM_LAG_CM
#define CORNER_ARC_CONFIRM_LAG_CM   1.0f /* 500 Hz 下 2~3 帧确认滞后更短 */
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
#define CORNER_ARC_SETTLE_RAD       0.45f /* 收尾带下限，实际按角速度平方包络自适应扩展。 */
#endif
#ifndef CORNER_ARC_SETTLE_ACCEL_RAD_S2
#define CORNER_ARC_SETTLE_ACCEL_RAD_S2 16.0f /* 收尾段角减速度包络基准（rad/s²）。 */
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

/* 转弯已确认出口后再次丢线时，把保持航向向弯内侧回一点：枢轴可能早于真实
 * 转角数厘米，出口线会落在 8 路杆半跨之外。与仿真器 JUNCTION_EXIT_REWIND_RAD 同步。 */
#define JUNCTION_EXIT_REWIND_RAD       0.17f

#define JUNCTION_APPROACH_TIMEOUT_MS   3000U
#define JUNCTION_CLEAR_MAX_CM          20.0f
#define STEERING_FEEDBACK_MIN_CM_S     5.0f
#define STEERING_FEEDBACK_MIN_HALF_CM_S 0.1f
#define JUNCTION_CAPTURE_MIN_TURN_CM_S  0.8f
#define JUNCTION_CAPTURE_CENTER_BIAS_CM_S 1.2f /* 仅居中且PID近零时补角；不覆盖非零位置纠偏。 */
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
/* 2026-11-10 现场：枢轴最后 1–2° 时比例项趋零，turn_targets 的混速器把两轮都放到
 * 外轮速度（mean=outer-|corr|），车变成“边直行边慢慢拧”，最后几度要跑十几厘米，
 * 转弯点被推过线、出弯后与导线平行（turn_trace: 末尾 left/right 目标 20/19.6）。
 * 尾段必须保留一个能继续转的轮速差。 */
#define JUNCTION_SETTLE_MAX_ERR_RAD    0.06f /* 误差大于它仍按满差速转，不进入比例尾段 */
#define JUNCTION_SETTLE_MIN_DIFF_CM_S   6.0f /* 比例尾段的最小轮速差，保证最后几度能转完 */
#define JUNCTION_YAW_DAMPING           2.5f /* (cm/s)/(rad/s)，输出轮速半差。 */
#define JUNCTION_YAW_FILTER_TAU_S      0.030f
/* 满角后尚无出口线：独立低速搜索预算，不因居中噪声或轻微欠角续期。 */
#define JUNCTION_EXIT_SEARCH_SPEED_CM_S 16.0f
#define JUNCTION_EXIT_SEARCH_MAX_CM 12.0f
#define JUNCTION_EXIT_SEARCH_TIMEOUT_MS 1200U
/* 搜索期间灰度 PID 冻结、只按出口航向直行，枢轴留下的横向残差不会自己回中。
 * 2026-11-10 实车（索引 9，Q13 左转 90° 后去环岛）：出口线一直以 0x03 两路单区域
 * 停在探头最外侧（position=-6），旧的“连续3帧居中 ±2”永远不成立，直行 12 cm 后
 * EXIT_RECAPTURE 停车，车停在环岛斜边与 x=345 线的交点之前。可见的窄单区域线本身
 * 就是出口证据，交给离口位置 PID 拉回中心即可；但仍要求它**持续**可见，避免把
 * 单帧笔画/扫线残影当成出口。 */
/* 2026-11-11 右上角：偏边出口在搜索截止前只剩165 ms / 2.59 cm可见。
 * 同侧连续窄线100 ms且0.5 cm、逐帧出口航向差<=0.30，才交离口PID回中。 */
#define JUNCTION_EXIT_SEARCH_EDGE_STABLE_MS  100U
#define JUNCTION_EXIT_SEARCH_EDGE_STABLE_CM  0.5f
#define JUNCTION_EXIT_SEARCH_EDGE_HEADING_RAD 0.30f
#define JUNCTION_EXIT_SPEED_CM_S      60.0f /* 轻量化非圆弧转弯 CLEARING 上限，告别 20 cm/s 龟速 */
/* 通过型节点（已计数但不是本段目标）不再把目标压到 16 cm/s 爬行：16 会让每个
 * 被计数的电阻/节点吃掉 ~1 s；60 与 JUNCTION_PASS_SPEED 一致，仍低于任何转弯
 * 入弯速度，节点确认（3 样本/0.1 cm）在 60 cm/s 下仍成立。
 * 竞速规则（opt/speed）：junction_count >= ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS 的长直行段
 * 遇到中间元件/路口干扰保持本段巡航速度不降速；junction_count < 3 的路段保持原行为。 */
#define COMPONENT_RECOVERY_SPEED_CM_S 60.0f
#define ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS 3U
#define COMPONENT_RECOVERY_MAX_CM     12.0f
#define COMPONENT_RECOVERY_TIMEOUT_MS 1200U

/* Count-navigation braking: measured calibration required before setting lengths. */
#ifndef BRAKING_CALIBRATION_CONFIRMED
#define BRAKING_CALIBRATION_CONFIRMED 1
#endif
#ifndef BRAKING_SAFE_DECEL_CM_S2
/* 轻量化 (<200g) + 无刷负压起调安全减速度（cm/s²）：
 * 实车按 g_diagnostics.braking_accel_min_cm_s2 实测标定后取 0.8×min（启用反刹后可上探 500~700）。 */
#define BRAKING_SAFE_DECEL_CM_S2 350.0f
#endif
#define BRAKING_DISTANCE_MARGIN_CM 2.0f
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
#define MPU6050_MAX_YAW_RATE_RAD_S 12.0f
#define JUNCTION_SEARCH_TIMEOUT_MS 2000U
#define JUNCTION_SEARCH_MAX_CM 12.0f
/* 2026-11-06 新版赛道：印刷元件符号（空心电阻/三极管/电池）在节点附近遮住导线，
 * 节点确认可能晚于几何路口，入口降速预算相应放宽；仍为有界保护，超限进入恢复停车。 */
#define JUNCTION_ENTRY_BRAKE_TIMEOUT_MS 2000U /* 入口滑行降速时限。 */
#define JUNCTION_ENTRY_BRAKE_MAX_CM 24.0f     /* 入口滑行降速距离。 */
#define JUNCTION_COUNT_CLEAR_MS 50U
#define JUNCTION_COUNT_CLEAR_CM 2.0f /* 离口重新武装距离：防同一路口尾缘重复计数；路口间距须大于此值。 */
#define JUNCTION_STRAIGHT_EXIT_MAX_WIDTH 3U /* 直行过图形的出口：居中且至多3路，侧边/宽图形不解锁。 */
#define JUNCTION_ADJACENT_EXIT_MS 20U /* 已确认转弯出口后，短中心走廊与新分离分支联合交接。 */
#define JUNCTION_ADJACENT_EXIT_CM 0.30f
#define OPPORTUNISTIC_FALLBACK_ENABLED 0

/* ==================== HEXAGON: all values are uncalibrated bounds ====================
 * Signed angle is net unwrapped yaw since action entry, NOT polygon vertex count.
 * Entry/exit guides assume tangent straight exit with an opposite-side branch.
 */
#define HEXAGON_MAX_ANGLE_DEG          720.0f
/* 2026-11-09 环岛提速：顶点枢轴 24→28；直边单独用 HEXAGON_LEG_SPEED_CM_S，
 * 因为 6 条 35 cm 直边原本只跑 24 cm/s、占环岛时间 ~70%（约 13.4 s 中的 9 s）。
 * 直边用 a_safe 向下一顶点做减速包络，枢轴仍从切点起步；顶点目标角精度靠
 * HEXAGON_TURN_KP/DAMPING（40 / 2.0，原 24 / 2.5 在高速时 settle 太慢）。 */
#define HEXAGON_SPEED_CM_S             28.0f /* 历史环岛枢轴参考值；实际入环与顶点枢轴速度直接读取本行 turn_speed。 */
#define HEXAGON_LEG_SPEED_CM_S         45.0f
#define HEXAGON_PIVOT_LEAD_CM           4.0f /* 顶点切点提前量：track/2·tan(30°)≈4 cm */
#define HEXAGON_TURN_KP                40.0f
#define HEXAGON_TURN_DAMPING            2.0f
#define HEXAGON_ENTRY_MIN_RAD           0.35f
#define HEXAGON_ENTRY_TIMEOUT_MS     3000U
#define HEXAGON_ENTRY_MAX_CM           30.0f
#define HEXAGON_ACTION_TIMEOUT_MS    30000U /* Separate from ordinary 3000/4500 ms turns. */
#define HEXAGON_ACTION_MAX_CM         400.0f
#define HEXAGON_EXIT_TIMEOUT_MS       3000U
#define HEXAGON_EXIT_MAX_CM            30.0f
#define HEXAGON_OVERANGLE_RAD           2.0943951f /* at most 120 deg after minimum yaw */
#define HEXAGON_EXIT_CONFIRM_MS        100U
#define HEXAGON_EXIT_CONFIRM_CM          0.5f
/* Entry may need to cross the branch before seeing the ring. Bounded blind guide. */
#define HEXAGON_ENTRY_LOST_MS         1200U
#define HEXAGON_ENTRY_LOST_CM           12.0f
/* Once ring line is captured, use existing 400 ms/8 cm bounds plus one graphic recovery. */

/* 2026-11-19: total-segment planning; table cruise applies above 70 cm (covers 85 cm rows). */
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
/* 生产赛道的默认位姿锚点 P(0,110) 朝北。路线表可用强定义
 * route_scenario_start_pose() 覆盖（方案 8 环岛测试锚在 (345,110) 朝南），
 * 见 src/route_table.c；调试/回归仍可用这三个宏。 */
#define ROUTE_START_X_CM 0.0f
#define ROUTE_START_Y_CM 110.0f
#define ROUTE_START_HEADING_RAD (-1.570796327f) /* track frame: 0=+x east, +pi/2=+y south */
#define ROUTE_WAYPOINT_MARGIN_CM          5.0f
#define ROUTE_WAYPOINT_CONFIRM_CM         2.5f /* 已停用：普通行动作只由“段距+灰度节点”授权，配置保留供旧夹具/仿真对照 */
/* 2026-11-10：普通行的段距门禁按「探头位置」计，而不是轮轴里程。
 * 8 路杆在轮轴前 GRAY_FORWARD_OFFSET_CM(24 cm)，路口总是由探头先看到：如果门禁
 * 只按轮轴里程，目标角点会在门禁前约 24 cm 就被确认，并按“通过型节点”计数丢弃，
 * 动作永远授权不了（实车：方案 1 第 0 行 105 cm 行完全不转弯，角点在 d=86.7 被当过口）。
 * 只加 24 cm 时余量只有约 1 cm：2026-11-10 20:xx 实车方案 1 第 2 行（135 cm、-90°）
 * 角点节点在 d=620.28 确认、门禁在 621.65，差 1.37 cm 被判“通过型”丢弃，
 * 之后 30 cm 无任何线 → LINE_STOP_LOST，动作从未授权。
 * 角点横杠由杆的最外通道先看到（最多提前 GRAY_SENSOR_HALF_SPAN_CM），加上枢轴蠕行
 * （每 90° 约 10 cm，计入 origin）造成的表长误差，所以门禁额外加半跨作为余量。
 * 设 0.0f 恢复纯轮轴判据（旧夹具对照）。 */
#ifndef ROUTE_GATE_LOOKAHEAD_CM
#define ROUTE_GATE_LOOKAHEAD_CM           (GRAY_FORWARD_OFFSET_CM + GRAY_SENSOR_HALF_SPAN_CM)
#endif
/* 2026-11-08：位姿“已过角点”的最大滞后。超过该值说明位姿与表格不再一致（例如
 * 上电后旋转过车体、或表内该行段长为 0 导致 waypoint 退化），此时必须由灰度节点
 * 决定，禁止在 d≈0 就把第一行动作交出去（现场表现：一按 START 就左转）。 */
#define ROUTE_WAYPOINT_MAX_PASSED_LAG_CM 30.0f /* 已停用：位姿不再交棒（同上） */
#define ROUTE_WAYPOINT_FALLBACK_CM 18.0f /* 已停用：里程超限不再单独交棒（同上） */
#define ROUTE_WAYPOINT_RING_CONFIRM_CM 6.0f /* 已停用：环岛入口只按灰度节点授权（同上） */
#define ROUTE_WAYPOINT_GATE_CM 12.0f /* 位姿横偏超过此值即改信灰度，且用于丢线窗口 arm */
#define ROUTE_WAYPOINT_EXIT_CM 14.0f /* pose turn hand-off distance from the corner */
#define ROUTE_WAYPOINT_EXIT_ANGLE_RAD 0.12f /* looser hand-off covers a faster pivot's residual */
/* 连续弯前减速包络的收尾余量：包络在 d=0 时正好等于入弯速度，实测轮速还有
 * 滞后/超调，留 4 cm 让车提前一点到 vt，保证 entry_speed_ready() 过门。
 * （原 ROUTE_WAYPOINT_SLOW_CM=30 的“提前窗口”已删除：它会把目标提前压到 vt 并保持。） */
#define BRAKING_ENVELOPE_MARGIN_CM 4.0f
#define ROUTE_CLEAR_POSE_CM 2.0f /* pose-mode clearance travel before the next row */
/* 已停用：2026-11-10 起单区域窄线一律可信，位姿只否决印刷图形/宽线/多区域，
 * 不再按“与位姿期望位置的权重差”否决窄线（该规则会挡住表内没有动作的折线）。
 * 常量保留仅为与仿真器同名参数一一对应。 */
#define JUNCTION_POSE_GRAY_SPREAD 4.0f
#define JUNCTION_CROSS_KP 2.0f /* (cm/s) differential per cm of pose cross-track */
#define POSE_PURSUIT_LOOKAHEAD_CM 30.0f
#define POSE_GRAY_TRIM 0.25f /* 遗留常量：直行段已改由灰度位置 PID 主导，位姿不再按此权重微调。 */
/* 直行段横摆角速度阻尼内环：轻量化 <200g 车身转动惯量骤降，强化陀螺仪阻尼至 2.8 以压制高速摆尾。 */
#ifndef STRAIGHT_YAW_DAMPING
#define STRAIGHT_YAW_DAMPING 2.8f /* (cm/s)/(rad/s)，输出轮速半差 */
#endif
/* Hexagon ring geometry: regular hexagon, side 35 cm, right vertex (345,165).
 * Pose polygon: entry turn 30 deg at V0, five 60 deg vertices, exit turn 30 deg. */
#define HEXAGON_CENTER_X_CM 310.0f
#define HEXAGON_CENTER_Y_CM 165.0f
#define HEXAGON_SIDE_CM 35.0f
#define HEXAGON_TURN_RAD 1.047197551f
#define HEXAGON_ENTRY_TURN_RAD 0.523598776f
#define HEXAGON_TURN_TOL_RAD 0.06f
#define HEXAGON_ENTRY_APPROACH_MAX_CM  35.0f
#define HEXAGON_LEG_CROSS_MAX_CM       10.0f
/* INS circular-arc hexagon traversal (2026-11-15): constant-speed circle of
 * radius R = 32.5 cm tangent to V0(345,165), gray PID paused throughout. */
#define HEXAGON_ARC_RADIUS_CM          32.5f
#define HEXAGON_ARC_APPROACH_CM        (GRAY_FORWARD_OFFSET_CM + 6.0f) /* 30.0 cm: 24 cm sensor offset + ~6 cm 30-deg fork lead to V0 */
#define HEXAGON_ARC_HEADING_KP         24.0f /* (cm/s)/rad wheel half-diff per rad tangent heading error */
#define HEXAGON_ARC_RADIAL_KP          0.04f /* rad tangent heading trim per cm of (r - R) radial error */
#define HEXAGON_ARC_RADIAL_MAX_RAD     0.25f /* max radial heading trim (rad) */
#define HEXAGON_ARC_YAW_DAMPING         1.5f /* (cm/s)/(rad/s) on yaw-rate error (yaw_rate - omega_ref) */
#define HEXAGON_ARC_EXIT_TOL_RAD       0.05f /* unwrapped angle completion tolerance (~2.9 deg) */
#define HEXAGON_ARC_MIN_PROGRESS_RATIO 0.75f /* min axle arc travel ratio before exit can complete */

#endif
