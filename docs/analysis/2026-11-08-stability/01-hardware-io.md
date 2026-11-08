# 固件底层与鲁棒性审计（硬件 I/O / 调度 / 故障处理）

- 审计范围（仅这些文件）：`src/main.c`、`src/motor.c`、`src/motor_command.c`、`src/encoder.c`、`src/odometry.c`、
  `src/mpu6050.c`、`src/gray_sensor.c`、`src/speed_control.c`、`src/pid.c`、`src/timing_guard.c`、`src/tilt_guard.c`、
  `src/braking_planner.c`、`include/board_config.h`、`include/control_config.h`、`include/motion_config.h`、
  `include/main.h`、`include/timing_guard.h`。`line_follow.c`/`route.c` 的 FSM 只读引用其调用点，不做 FSM 审计。
- 审计方式：只读源码 + 只读 HAL/CMSIS 依赖源码 + `pio run` 编译验证。**未烧录、未接硬件、未操作电机、未改任何 src/include/test 文件。**
- 基线构建（本次实跑）：`pio run` SUCCESS，Flash 51188 B / 65536（78.1%），RAM 10888 B / 20480（53.2%）。
- 标注约定：**【已核实】**=直接读到的代码事实/构建输出/HAL 源码；**【推断】**=由代码事实推导的物理后果，未经实车测量。
- 赛道语义前提（本报告沿用）：`GRAY_INVERT_ENABLED=0`（`control_config.h:7`）→ 目标线 = 黑色（raw 1），
  地板为白色；`LOST_LINE_STOP_ENABLED=0`（`control_config.h:22`）→ 丢线不自动停车，但路径模式仍强制有界停车。

---

## 结论摘要（按对完赛成功率影响排序）

1. **航向源单向锁存，且 IDLE 待机期间也会触发**：任何**一个**控制周期 IMU 读取失败（I²C 抖动、DATA_RDY 缺失、
   角速度越界），`heading_source` 就从 IMU 永久切到编码器，**直到断电复位都不再尝试 IMU**；同一条路径同时
   **静默关闭俯仰保护**（`main.c:271-272` 要求 `imu_valid && heading_source==HEADING_IMU`）。车停在起跑线上
   等按钮的几十秒里每 5 ms 都在轮询 IMU，所以“还没发车就降级”的概率并不低。后果：位姿 x/y 由 0.641 单点目测
   标定的编码器航向推算 → 位姿横偏漂移 → 路径 waypoint 闸门/`gray_plausible()` 判据被污染 → 误判“已过角点”或
   “线不可信” → 跑偏/丢线。**【已核实：`line_follow.c:417-421`（唯一写入点，见 `:76/:78` 之外的 grep 结果）、
   `main.c:227-228`、`main.c:271-272`】**
2. **故障锁存不可恢复 + START 一律 `REJECTED_FAULT`**：`locked()`（`line_follow.c:33-36`）把 `FAULT / ENCODER /
   IMU / TILT` 全部视为“只能复位解除”。而触发这些锁存的事件几乎都是**瞬态**：单周期 ≥10 ms（timing_guard 硬限）、
   连续 2 周期 ≥5 ms、单周期 `dt>15 ms`（`line_follow.c:397-401`）、任意速度故障（堵转/反向/interval/input/PID，
   `line_follow.c:1141-1142`）、里程跳变（`:422-435`）。比赛现场一次瞬态 = 直接 DNF，且按键“按了没反应”
   （只更新 `start_result`，电机永远不动）。**【已核实】**
3. **5 ms 内最坏阻塞不是 2 ms 而是最长约 25 ms/次事务**：运行期 IMU 每周期做 **2 次** I²C 事务
   （INT_STATUS 1 B + 14 B burst，`mpu6050.c:285-296`），调用方超时是 2 ms（`motion_config.h:63`），
   但 `HAL_I2C_Mem_Read()` 内部**先用硬编码 `I2C_TIMEOUT_BUSY_FLAG=25 ms` 等 BUSY 标志，完全忽略传入的 2 ms**
   （HAL `stm32f1xx_hal_i2c.c:338`、`:2696`）→ 总线卡死时单周期阻塞可达 ~50 ms，同时触发第 2 条的
   `dt>15 ms` 与 timing_guard 硬限，双重锁死；而 `recover_bus()` 明确是 **startup only**（`mpu6050.c:58-60`），
   运行期没有任何总线恢复。正常情况 2 次事务约 0.55 ms（约 11% 周期预算）。**【已核实：HAL 源码 + 调用点】**
4. **速度故障检测在“起步弱输出 + 单计数噪声”下过敏感，且不可恢复**：`SPEED_FEEDFORWARD=255/500=0.51`
   （`motion_config.h:187`）＋死区 0（`control_config.h:67-68`）→ 目标 40 cm/s 时前馈只有 20/255≈8% 占空比，
   起步全靠 PI 攒；堵转判据是“目标 ≥3 cm/s 且实测 <0.5 cm/s 持续 350 ms 即锁存”
   （`speed_control.c:47-49`）。反向判据在 5 ms 周期下**单个反向计数就等效 −2.83 cm/s**（0.01417 cm/计数），
   远超 −0.5 阈值，50 ms 或 0.1 cm 即锁存（`speed_control.c:72-83`）。AGENTS 记录的两次现场
   “START 后 10 ms / 815 ms 右轮 REVERSE 锁存”正是这条路径。**【已核实：代码 + 历史现场记录】**
5. **所有停车/急停都是“滑行”，没有主动制动路径**：`motor_stop()` = STBY 低 + IN1/IN2=00（`motor.c:33-44`），
   `motor_apply()` 在 `enabled=false` 或双轮为 0 时直接走 `motor_stop()`（`motor.c:112-123`）；
   `motor_short_brake()`（`motor.c:48-56`）**全工程零调用**（grep 仅头文件声明）。反向制动被两个开关关死
   （`MOTOR_REVERSE_BRAKE_ENABLED=0` `motion_config.h:243`、`BRAKING_REVERSE_HARDWARE_CONFIRMED=0` `:233`）。
   后果：终点 STOP 确认后的停车距离、故障停车距离全部只靠地面摩擦，而制动规划用的
   `BRAKING_SAFE_DECEL_CM_S2=250` 是**未实测估值**却已 `BRAKING_CALIBRATION_CONFIRMED=1` 被启用
   （`motion_config.h:384-392`、`braking_planner.c:12-14`）。**【已核实】**
6. **距离/速度标定链仍是“半标定”**：`COUNTS_PER_WHEEL_REV=1064` 是 2026-11-08 架空手转 10 圈实测（可信），
   但 `ODOMETRY_DISTANCE_SCALE=1.0`（`motion_config.h:136`）**丢掉了 2026-10-23 在实车直线上测到的 1.53 倍滚动/打滑
   修正**，且轮径 4.8 cm 仍是假定值（`:144-145`）。若实际滚动周长比 π×4.8 大 10%，里程与所有“表内 cm”判据同步偏小
   10% → 减速点/waypoint/离口去重全部偏晚。**【已核实：数值与注释；后果推断】**
7. **感知层没有任何自适应/自检**：8 路是纯 GPIO 数字量（`board_config.h:7-9`），阈值在模块电位器上（固件不可见），
   极性是编译期常量，**无逐通道标定、无环境光/电压补偿、无通道失效检测**；滤波是 3 样本逐位多数
   （`gray_sensor.c:102-119`，附加 5–10 ms 滞后）。**全工程无 ADC、无电池电压监测、无 UART/遥测**
   （grep `ADC|UART|USART|printf` 无命中）。电池下跌会同时造成：IR 对比度下降（误判宽线/多区域→GAP_HOLD）与
   电机扭矩下降（→第 4 条堵转锁存），而固件对此**完全无感知**。**【已核实】**
8. **复位/看门狗语义对“取证与恢复”不友好**：IWDG 名义 640 ms（`main.c:115-116`，LSI 30–60 kHz → 实际
   0.43–0.85 s），只在控制块末尾喂狗（`main.c:362`）；`__HAL_DBGMCU_UNFREEZE_IWDG()`（`main.c:118`）意味着
   **调试器 halt 超过约 0.43 s 就会复位整板**（现场只读取证流程的天敌）；且**没有任何复位原因记录**
   （无 `RCC_CSR` 读取、无备份寄存器、无 noinit），`g_diagnostics` 在 .bss，复位即清零 → 复位后既不知道
   为什么复位，也丢了 `stop_snapshot`。**【已核实】**

---

## 逐项发现

### 1. 实时性与调度

#### 1.1 控制周期是“主循环轮询 + `__WFI()`”，不是定时器中断驱动 【已核实】
- 证据：`main.c:198-365` 主循环；`main.c:212-213` `interval = now_ms - last_control_ms; if (interval >= CONTROL_PERIOD_MS)`；
  `main.c:364` `__WFI();`；`src/stm32f1xx_it.c:6` `SysTick_Handler()` **只做 `HAL_IncTick()`**，中断里没有任何控制代码。
  `TICK_INT_PRIORITY=0x0F`（`include/stm32f1xx_hal_conf.h:21`，最低优先级）。
- 事实后果：周期由“上一次控制开始时刻 + 1 ms tick 量化”决定，**实际周期 = 5 ms + 本轮耗时/相位抖动**，不是硬实时；
  一次长阻塞会直接推迟下一周期（没有补偿机制）。`dt` 是 1 ms 量化值（`main.c:258` `(float)interval/1000.0f`），
  正常稳态恒为 0.005。
- 为什么这不是最严重的问题：`dt` 与被量测的 tick 同源，PID 自洽；见 1.6 的量化副作用。

#### 1.2 5 ms 内最坏阻塞：MPU6050 两次 I²C，最坏 ~25–50 ms 【已核实，物理后果推断】
- 证据链：
  - 运行期每周期 2 次事务：`mpu6050.c:285-286` 读 `INT_STATUS`（1 B）、`mpu6050.c:290-291` 读 14 B burst
    （`MPU6050_PITCH_STOP_ENABLED=1` 时；若为 0 则 `:306` 只读 2 B gyro_z）。
  - 超时值：`mpu6050.c:28` `imu->ready ? MPU6050_I2C_TIMEOUT_MS : MPU6050_INIT_I2C_TIMEOUT_MS`；
    `motion_config.h:63-64` → 运行期 **2 ms**，初始化 **25 ms**。
  - **HAL 漏洞**：`HAL_I2C_Mem_Read()` 在真正发起传输前先用
    `I2C_WaitOnFlagUntilTimeout(hi2c, I2C_FLAG_BUSY, SET, I2C_TIMEOUT_BUSY_FLAG, tickstart)`
    等 BUSY 清零（`~/.platformio/packages/framework-stm32cubef1/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_i2c.c:2696`），
    而 `I2C_TIMEOUT_BUSY_FLAG` 是**文件内硬编码 25 ms**（同文件 `:338`）→ **调用方传入的 2 ms 对这个等待无效**。
  - 总线卡死（SDA 被从机拉住 / 从机复位后卡在时钟拉伸）时：单事务可阻塞 25 ms，两事务 ≈ 50 ms。
- 正常耗时估算【推断，基于 400 kHz（`mpu6050.c:132`）与协议字节数】：
  INT_STATUS ≈ 5 字节×9 bit ≈ 113 µs；14 B burst ≈ 20 字节×9 bit ≈ 450 µs → **合计 ≈ 0.55 ms ≈ 11% 周期预算**。
  这已经大于灰度采样、编码器、PID 全部计算耗时之和。
- 触发条件：I²C 线长/上拉不足、MPU6050 供电跌落复位、总线被干扰拉低、连接器接触不良。
- 后果：单周期 ≥10 ms 命中 timing_guard 硬限 → 锁存 `LINE_STOP_FAULT`（不可恢复，见 4.1）；同时下一周期
  `interval>15 ms` 命中 `line_follow.c:397-401` 的 `dt>CONTROL_MAX_INTERVAL_MS` 同样锁 `LINE_STOP_FAULT`。
  即“一次 I²C 卡死”= 本轮 DNF。
- 建议改法（按性价比排序）：
  1. `mpu6050.c:read_reg()` 把 `HAL_I2C_Mem_Read` 换成自写的**有界轮询传输**，或至少在调用前后用 DWT 检查耗时；
     更简单可靠的做法是把两次事务合并成**一次 15 字节 burst**（`ACCEL_XOUT_H` 起 14 B 已含 gyro_z，再取
     `INT_STATUS` 可省略：直接用 burst 的 `DATA_RDY` 语义换成“每周期必读”，`mpu6050.c:285-291` 合并）。
  2. 运行期把 `MPU6050_I2C_TIMEOUT_MS` 从 2 保持，但在 `main.c:227` 前后用 `DWT->CYCCNT` 包一层，
     若单次 I²C 耗时 >1 ms 就置一个诊断位（`g_diagnostics.imu_slow_count`），便于现场判因。
  3. 增加**运行期总线恢复**：把 `recover_bus()` 从 startup-only 改为“连续 N 次 I²C 失败后、且车速为 0 或
     `state==LINE_STOPPED` 时”调用一次（运动中进行总线恢复会拉低 SCL 影响其他器件，需谨慎）。
- 预期收益：把最坏阻塞从 ~50 ms 降到 ~0.3–4 ms，消除“一次抖动锁死整车”。
- 风险：合并 burst 会改变 `INT_STATUS` 语义（丢帧检测），需保留一个“burst 值与前值完全相同 → 视为陈旧”的判据。
- 验证方式：主机单测里用一个会返回 `HAL_TIMEOUT` 的 I²C 桩，断言 `timing_guard_update()` 不会因为一次
  超时就把车锁死；上板后读 `task_duration_us/task_overrun_peak_us`。

#### 1.3 传感器快照与电机指令之间隔着 I²C，构成固定作动延迟 【已核实】
- 证据：`main.c:220`（encoder）→ `:222-223`（`gray_sensor_update`，**采样点在此**）→ `:227-228`（I²C）→
  `:257-259`（控制）→ `:279`（`motor_apply`，**输出点在此**）。IMU 事务在采样与输出之间。
- 后果：即使一切正常，从“看到线”到“轮子收到新指令”也固定多出 ≈0.55 ms；220 cm/s 时约 1.2 cm 的额外相位滞后
  （在 24 cm 前视 + 3 样本滤波之上叠加）。
- 建议：把 IMU 读取移到 `motor_apply()` 之后（IMU 数据只用于航向，允许晚一个周期生效），或在
  `gray_sensor_update()` 之前完成 IMU 读取。**零成本**，只改 `main.c` 内的调用顺序。
- 预期收益：去掉 ~0.5 ms 作动滞后；风险：IMU 航向晚一周期（5 ms），对 90°/s 转弯 ≈0.45° 误差，可接受。
- 验证：主机时序测试断言 `observation.raw_mask` 的采样时刻早于 `motor_apply` 且中间无 I²C 调用。

#### 1.4 灰度采样：有去抖（3 样本逐位多数），但有 5–10 ms 附加滞后且首两周期单样本直通 【已核实】
- 证据：`control_config.h:41` `SENSOR_FILTER_SAMPLES 3`；`gray_sensor.c:111-119` 环形历史 + 逐位多数
  （`votes > count/2`）。注意 `sensor->count` 从 1 开始增长：`count==1` 时 `votes>0` 即通过 →
  **上电后前 2 个周期是单样本直通，没有去抖**。
- 后果：稳态下位置信息相对真实线位滞后 1–2 个周期（5–10 ms；220 cm/s ≈ 1.1–2.2 cm），与 24 cm 前视叠加后
  相位裕度下降；首两周期噪声可直接进入分类器（影响 START 门禁的 `single_line_count` 判据，见 3.1）。
- 建议：`gray_sensor.c:118` 改为 `votes * 2 >= sensor->count`（等票也算通过）并在 `count<SENSOR_FILTER_SAMPLES`
  时返回 `GRAY_AMBIGUOUS` 或保持上一帧，而不是单样本直通；若实车抖动不大，可评估 `SENSOR_FILTER_SAMPLES=2`。
- 预期收益：去掉上电前 10 ms 的单样本误判；风险：阈值改动会影响既有路口证据夹具，需同步主机测试。

#### 1.5 DWT 计时与超预算处理：arm 条件已核实，START 周期**没有豁免** 【已核实】
- 证据：`main.c:99-110`（`CoreDebug->DEMCR |= TRCENA`、`DWT->CYCCNT`，`cycle_microseconds()` 除以
  `BOARD_SYSCLK_HZ/1e6`=64）；`main.c:190` `timing_guard_init(&timing_guard, 5000, 10000)`；
  `main.c:294-296` `driving = TRACKING || GAP_HOLD || LINE_JUNCTION`；`timing_guard.c:21-45`：
  单周期 ≥`budget` 只累加 streak、连续 2 次才锁存；单次 ≥`hard_limit`(10 ms) 立即锁存；`!armed` 只记峰值。
- 关键细节：`main.c:262` 在**测量之前**对“被接受的 START 周期”调用 `timing_guard_reset()`，随后
  `main.c:291-296` 仍然用 `armed=true` 测量该周期 → **START 周期要同时满足 10 ms 硬限**（注释
  `main.c:260-261` 明确“不做首周期豁免”）。`route_start()` 只做 27 行三角函数，实测应为几十 µs 量级，
  所以这条路径当前风险低，但一旦有人在 START 周期里加阻塞操作（例如读 Flash 参数），会立刻变成
  “一按 START 就永久 FAULT”，即 2026-11-08 现场那个故障的同一形态。
- 后果：硬限 10 ms 在**单次**事件上就锁存，且不可恢复（见 4.1）。这是“单点故障 → 整车报废”的放大器。
- 建议：把 `timing_guard.c:30-33` 的硬限语义从“立即锁存”改为“立即停车但**允许按键重新 START**”
  （即锁存原因用 `LINE_STOP_FAULT` 之外的、可清除的码，或给 `locked()` 增加“短按两次解锁”的显式恢复），
  同时保留 `fault_us` 诊断值不清零。
- 预期收益：把“瞬态超时”从 DNF 变成“可重试”。风险：放宽恢复会掩盖真实的持续失控，因此必须保留
  “同一原因连续 N 次 → 不再允许重试”的计数。
- 验证：`test/test_timing_guard.c` 增补“锁存后按 START 的行为”断言；上板读 `task_timing_fault_us`。

#### 1.6 `dt` 的 1 ms 量化 + 0.01417 cm/计数 → 低速速度反馈量化台阶 2.83 cm/s 【已核实（算术）】
- 证据：`odometry.c:98-100` `alpha = dt/(SPEED_FILTER_TAU_S+dt)`、`l/dt`；`motion_config.h:174` `SPEED_FILTER_TAU_S=0.030`；
  `motion_config.h:152-153` 1064 counts/rev、`:144` 轮径 4.8 cm → `π×4.8/1064 = 0.014172 cm/count`。
- 算术：一个计数在 5 ms 内 = 0.014172/0.005 = **2.83 cm/s**。转弯段目标 20–28 cm/s 时每周期只有 7–10 个计数，
  量化台阶 10–14%（30 ms 低通只能平滑，不能提高分辨率）。220 cm/s 时每周期 77 个计数（1.3%），无问题。
- 后果：低速段（转弯/离口）速度环看到的反馈是台阶状 → 可能形成小幅极限环（车身低速抖动），
  并直接影响堵转（阈值 0.5 cm/s）与反向（阈值 −0.5 cm/s）两个保护判据的噪声底。
- 建议：低速段把 `SPEED_FILTER_TAU_S` 增大到 0.05–0.06（代价：响应变慢），或对 `l/dt` 用“跨周期累计计数/累计时间”
  而不是逐周期差分；堵转判据改成“累计里程 < 阈值”（`speed_control.c:47` 已经是时间判据，可加距离判据）。
- 验证：主机用 20 cm/s 恒定输入跑 200 周期，统计 PWM 输出的峰峰值抖动。

#### 1.7 航向角不做 wrap，长圈后三角函数走慢路径（次要） 【已核实 + 推断】
- 证据：`odometry.c:95` `o->heading_rad = ...` 只累加；`:90-91`、`:96-97` 用 `cosf/sinf`。全工程无 `fmodf`/wrap。
- objdump 证据：`arm-none-eabi-objdump -d firmware.elf` 中最大栈帧 `sub sp, #372` 出现在
  `__kernel_rem_pio2f`（newlib 大参数三角归约），控制路径自身最大栈帧为 `route_update_pose` 188 B、
  `line_follow_update_heading` 164 B、`main` 148 B。newlib 的 `sinf/cosf` 在 |x| 较大时才走
  `__kernel_rem_pio2f`（约 >100 rad ≈ 16 整圈）。
- 后果：多圈（`ROUTE_REPEAT_COUNT=0` = 无限循环）跑到第二三圈后，`odometry` 的三角函数进入慢路径（多几十周期，
  可忽略）且大参数归约精度略降（可忽略）。**不是完赛瓶颈**，但顺手可修。
- 建议：`odometry.c:90-97` 用 `float h = fmodf(o->heading_rad, 6.2831853f)` 的局部变量喂 `cosf/sinf`，
  不要 wrap `heading_rad` 本身（`route.c` 用航向差值比较，wrap 会破坏 2π 环岛判据）。

#### 1.8 栈与 RAM 余量 【已核实】
- 证据：`pio run` RAM 10888/20480 B；链接脚本 `_Min_Stack_Size=0x400`(1 KB)、`_Min_Heap_Size=0x200`；
  objdump 扫描全部 `sub sp, #N`，控制路径最大 188 B。
- 结论：栈溢出**不是**当前主要风险（1 KB 预留对 <200 B 的帧深足够），但 RAM 已用 53%，
  `LineFollow`（含 128 帧 `navigation_trace` + `turn_trace`）与 `ControlDiagnostics` 都是静态大对象，
  后续加遥测缓冲区要注意。无 `malloc` 使用（`grep malloc` 无命中）。

---

### 2. 看门狗

#### 2.1 启动时机与超时值 【已核实】
- 证据：`main.c:112-120`：`Prescaler=IWDG_PRESCALER_64`、`Reload=399`；`main.c:194` 在
  `motor_init/gray_sensor_init/line_follow_init/timing_guard_init` **之后**才 `watchdog_init()`。
- 算术：`(4×64)×(399+1)/f_LSI` → f_LSI=40 kHz 时 **0.64 s**；`stm32f1xx_hal_conf.h:17` `LSI_VALUE=40000U`
  （HAL 仅用于自算，不改变真实 LSI）；F103 的 LSI 实际 30–60 kHz → **真实超时 0.43–0.85 s**。
- 覆盖缺口（可接受）：`mpu6050_init()` 之前的 IMU 校准最长可达
  `100(POWER_SETTLE) + 500(GYRO_SETTLE) + 5×160(5 窗×32 样本×5 ms) ≈ 1.4 s`，×3 次 init 尝试 ≈ 4 s+，
  这段**无看门狗**（`motion_config.h:48-62`）。此时电机在 STBY 待机，风险可接受，但意味着
  “上电后 1.4–4 s 内卡死不会自动复位”。

#### 2.2 喂狗位置：单点，但不会被长任务绕过 【已核实】
- 证据：唯一喂狗点 `main.c:362`，位于控制块内、`interval>=5 ms` 分支里。任何一次控制块内阻塞
  >0.43–0.85 s 都会复位；`Error_Handler()`（`main.c:143-151`）先 `motor_stop()` 再 `__disable_irq()` 死循环 →
  靠 IWDG 复位。硬/总线/用法异常入口都指向 `Error_Handler`（`stm32f1xx_it.c:8-25`）。
- 结论：喂狗点设计是“控制循环活着 = 喂狗”，这是正确的；**不会**被长任务绕过。

#### 2.3 `__HAL_DBGMCU_UNFREEZE_IWDG()` 的副作用：调试 halt 会复位整板 【已核实】
- 证据：`main.c:117-118`；HAL 宏语义 `CLEAR_BIT(DBGMCU->CR, DBGMCU_CR_DBG_IWDG_STOP)`
  （`stm32f1xx_hal.h:162`），即**清掉“halt 时冻结 IWDG”位** → halt 期间看门狗继续计数。
- 后果（对项目流程的真实影响）：本项目所有现场取证都是“halt → 读 RAM → resume”。halt 超过 ~0.43 s
  就会 IWDG 复位，**读到的快照会丢失、车被复位**（复位后 `g_diagnostics` 清零、`stop_snapshot` 丢失）。
  这也解释了为什么历史证据里强调“短暂停核读取”。
- 建议：保留该行为（安全优先），但在 `docs/` 里写明“halt 上限 ≈0.4 s”；若要长读，先
  `DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP`（freeze）再 halt，读完 resume 后恢复 unfreeze。

#### 2.4 复位后无法区分原因 【已核实】
- 证据：全工程 grep `RCC_CSR|__HAL_RCC_GET_FLAG|BKP|backup|IWDGRST|PINRST` → **无命中**；
  `g_diagnostics` 是 .bss 普通全局（`main.c:12`），复位即清零；`stop_snapshot` 只在 RAM（`main.h:37`）。
- 后果：IWDG 复位 / 掉电 / 手动复位 / 烧录复位 在车上完全不可区分；复位后车停在 `IDLE` 等按键，
  如果发生在比赛中段，等于静默 DNF，而且现场无法判因。
- 建议：`main()` 开头读 `RCC->CSR` 的 `IWDGRSTF/PORRSTF/PINRSTF/SFTRSTF`，写入一个
  **`.noinit` 段的小结构**（`__attribute__((section(".noinit")))`），保存
  `{reset_flags, last_stop_reason, last_stop_ms, last_route_index, task_timing_fault_us}`；
  再 `__HAL_RCC_CLEAR_RESET_FLAGS()`。这样复位后 `g_diagnostics.reset_flags/last_stop_*` 可读。
- 预期收益：把“神秘重启”变成可诊断；零运行期成本（~40 B RAM）。
- 风险：`.noinit` 需要改链接脚本或加 section 属性；上电时内容随机，需 magic 校验。

---

### 3. 启动流程

#### 3.1 START 门禁清单与“按了没反应”的全部路径 【已核实】
门禁（全部满足才接受）：
1. `locked(stop_reason)` 为假 —— 即 `FAULT/ENCODER/IMU/TILT` 未锁存（`line_follow.c:52-56`）；
2. `single_line_count >= LINE_CONFIRM_SAMPLES(3)` —— 连续 3 个周期（15 ms）为“单一区域窄线”
   （`line_follow.c:445-450`、门禁调用 `:452`；窄线定义 `route.c:38-42`：`GRAY_VALID && region_count==1 &&
   1..SENSOR_MAX_REGION_WIDTH(6)` 路）；
3. `odometry.ready` —— 标定门禁（`line_follow.c:405-412`：`ODOMETRY_CALIBRATION_CONFIRMED=1`、
   轮径/计数/轮距/符号全正、且 `650 cm/s × 15 ms` 不超过半圈计数）；
4. `route.valid`（`line_follow.c:454-458`，仅 `PRESET_ROUTE_ENABLED`）；
5. 上一周期观测合法（`line_follow.c:397-402` 的 `dt/observation` 检查，否则直接锁 `LINE_STOP_FAULT`）。

“按了没反应”的可达路径（按现场概率排序）：
- (a) **故障已锁存**（最常见）：`start_result=REJECTED_FAULT`，电机永远不动，只有诊断变量变化。
  2026-11-08 现场 `start_result=REJECTED_FAULT` + `button_press_count=start_request_count=3` 即此。
- (b) **灰度不满足**：`REJECTED_LINE`。此时**没有** `stop_snapshot`，只有 `start_observation/start_valid_count`
  （`main.c:263-267`、`main.h:72-73`）—— 诊断能力是够的，但需要 SWD 读。
- (c) **标定门禁**：`REJECTED_CALIBRATION`（只在 `start_request` 时 `line_follow_stop(LINE_STOP_CALIBRATION)`，
  注意该原因**不在** `locked()` 里，可重试）。
- (d) **按键本身**：20 ms 去抖（`control_config.h:71`）、边沿触发（`main.c:74-94`）；按住超过 20 ms 才算一次，
  按住不放只算一次（无长按/无重复）；**上电时按住 = 被忽略**（`main.c:79-84`），必须先松开再按。

建议：把 `start_result` 用板上可观察量表达（例如 STBY 引脚“闪 N 下”= N 号拒绝原因），或在按键按下时
若 `locked()` 为真则用 `motor_short_brake` 之类的**无害引脚脉冲**编码故障号，免去必须接 SWD 才能判因。

#### 3.2 IMU 校准失败降级路径 【已核实】
- 证据：`main.c:159-164` 上电只做一次有界 `mpu6050_init()`，失败也继续；`main.c:226-228` 仅在
  `imu.ready && heading_source==HEADING_IMU` 时轮询；`line_follow.c:417-421` 首帧无效即切编码器航向
  （`HEADING_FALLBACK_STARTUP`）。**不阻塞 START**（符合 2026-10-30 用户授权）。
- 缺失：降级后**俯仰保护静默失效**（`main.c:271-272` 的 `pitch_monitor_available=false`），
  `imu.pitch_guard.tripped` 保持旧值；若之前在 IMU 正常时锁存过 TILT，之后 I²C 坏掉 →
  `main.c:238-239` 的确认路径要求 `imu_valid` → **TILT 永远无法确认解除**（见 4.5）。
- 校准质量门限：`motion_config.h:396-397` `MAX_BIAS_LSB=328`（=20 dps！）、`MAX_CENTRAL_SPAN_LSB=64`（=3.9 dps）。
  静止窗口 32 样本×5 ms=160 ms、最多 5 窗（`:60-62`）。**若上电后 1.4 s 内有人动车，零偏会被污染**；
  中央跨度门限 64 LSB 只能拦住 >3.9 dps 的扰动，缓慢转动（<3.9 dps 跨度）可以通过 → 残余零偏
  可达 1–2 dps → 60 s 积分产生 60–120° 航向漂移【推断】。
- 建议：① 上电后**先按一次键才开始校准**（或在 `mpu6050_init` 前用 `HAL_Delay` 等待按键，让用户有明确
  “别动车”的时序）；② 增加“运行期静止再标零”（车在 `STOPPED` 且 |gyro|<阈值 连续 200 ms 时更新零偏）。
  ③ 把 `MPU6050_CALIBRATION_MAX_BIAS_LSB` 收紧到 ~100 LSB（6 dps）并把失败后的 `imu_init_failure_stage`
  以引脚脉冲方式暴露。

#### 3.3 启动后能否重试 【已核实】
- 可以：非 `locked()` 的拒绝（`REJECTED_LINE/CALIBRATION/ROUTE/ALREADY_RUNNING`）都只是记录，
  松开再按即可重试（`main.c:196`、`:210`、`:278` “one-shot，不排队”）。
- 不可以：任何 `locked()` 原因。**没有**“按键清除故障”的路径（唯一例外是 TILT 的
  `tilt_guard_acknowledge`，且需要 IMU 当前有效）。

---

### 4. 故障处理

#### 4.1 不可恢复锁存一览（`locked()`） 【已核实】
| 原因 | 触发点 | 恢复手段 |
|---|---|---|
| `LINE_STOP_FAULT` | `line_follow.c:350`（观测/dt 非法）、`:401`、`:752/:789/:825/:867/:960/:993/:1028`（内部一致性）、`main.c:297`（timing_guard） | 仅复位 |
| `LINE_STOP_ENCODER` | `line_follow.c:433`（里程更新失败/跳变）、`:1142`（速度故障） | 仅复位 |
| `LINE_STOP_IMU` | **从未被赋值**（grep 只有枚举与 `locked()`）→ 死码 | — |
| `LINE_STOP_TILT` | `main.c:276`（`imu.pitch_guard.tripped`） | 按键 + `imu_valid` + `can_restart`（`main.c:237-243`），否则仅复位 |

- 快照：`line_follow_stop()` 首次进入时写 `stop_snapshot`（`line_follow.c:108-157`），字段覆盖阶段/原因/
  灰度/计数/转角/目标与实测轮速/速度子码/航向来源/降级原因；START 被接受时清零（`:488`）。**只存 RAM**。
- 结论：**所有“硬”故障都只有断电复位一条恢复路径**，且复位后证据全丢（2.4）。这是完赛成功率的最大结构性风险。

#### 4.2 航向源单向锁存（含 IDLE 期间） 【已核实】
- 证据：`line_follow.c:417-421` 是 `heading_source` 唯一的运行期写入；`main.c:227` 无条件在**每个控制周期**
  轮询 IMU（不看 `follow.state`）→ 车在起跑线上等待按键期间，任何一次 I²C/数据异常都会把整轮降级。
- 触发条件（任一）：`HAL_I2C_Mem_Read` 返回非 OK（最常见）；`INT_STATUS` 的 DATA_RDY 未置位
  （`mpu6050.c:285-286`，1 kHz 采样对 200 Hz 控制通常不会缺，属兜底）；14 B burst 读失败（`:290-291`）；
  `tilt_guard_update` 返回 false（`:296`，加速度非有限；注意 `dt>0.015` 虽然也会让它返回 false，
  但同一周期在 `line_follow.c:397-401` 已被更早的 dt 检查判成 `LINE_STOP_FAULT` 并 return，
  所以那种情况不会走到降级分支）；角速度非有限或 `|rate|>12 rad/s`（`:311`，`motion_config.h:398`）。
- 后果：整轮改用编码器航向 `ODOMETRY_HEADING_SCALE=0.641`（`motion_config.h:141-143`，注释明写“目测修正，
  非精密标定”）→ 90° 转弯系统性误差 4–9°、位姿 x/y 漂移 → 位姿闸门误判 → 跑偏/丢线；同时俯仰保护关闭。
- 建议：① 改为“连续 N（如 5）个周期无效才降级，且降级后每 500 ms 允许一次重新探测 IMU”
  （`mpu6050_update` 有 `imu->ready` 与 2 ms 超时，探测成本可控；但**不要**在运动中做 `recover_bus`）；
  ② 只在 `state==TRACKING/GAP_HOLD/JUNCTION` 时轮询 IMU 并允许降级，IDLE/STOPPED 期间读取失败只记诊断；
  ③ 降级时把 `stop_snapshot`/`navigation_trace` 之外再置一个 `g_diagnostics.heading_degraded` 计数。
- 预期收益：把“一次抖动 = 整轮降级”变成“连续抖动才降级 + 可恢复”，显著提升完赛率。
- 风险：放宽降级会让真正坏掉的 IMU 继续被使用（错误的航向比编码器航向更糟）；必须保留
  “连续 20 次失败 → 永久降级”的上限。
- 验证：主机 `test/test_imu_heading.c` 增补“单次失败不降级/连续失败降级/降级后可恢复”三组；上板看
  `heading_source/heading_fallback_ms`。

#### 4.3 速度故障：判据、误触发风险与不可恢复性 【已核实】
- 证据：`speed_control.c` 全部判据：
  - `INTERVAL`：`dt` 非有限 / ≤0 / >15 ms（`:97-100`）；
  - `INPUT`：目标非有限/负/超 500 cm/s、实测非有限（`:103-106`、`:40-41`）；
  - `REVERSE`：实测 < −0.5 cm/s，且（≤−5 cm/s 立即 / 持续 50 ms / 累计 0.1 cm）（`:72-83`、`motion_config.h:198-201`）；
  - `STALL`：目标 ≥3 cm/s 且实测 <0.5 cm/s 持续 350 ms（`:47-49`、`motion_config.h:193-195`）；
  - `PID`：`pid_update_bounded` 返回 false（参数/非有限）。
  任一非 NONE → `speed_control_reset()` + 返回 false → `line_follow_stop(LINE_STOP_ENCODER)`（`line_follow.c:1142`）→ 锁存。
- 误触发风险（按证据强度排序）：
  1. **REVERSE 单计数**：`0.014172 cm/count ÷ 0.005 s = 2.83 cm/s`，一个反向计数就 −2.83 cm/s > 阈值 0.5；
     30 ms 滤波后仍有 −0.59 cm/s 量级（`speed_control.c:69-71` 注释里的 −0.594 是旧标定 0.0295 cm/count 的值，
     当前标定下是 −2.83 的 1/… 实际滤波后约 −0.6～−2.8）。**任何一次编码器抖动/回弹/反向符号错误都会锁存。**
     2026-10-30 两次现场正是右轮 REVERSE 锁存（AGENTS 记录）。
  2. **STALL 起步**：目标从 0 按 1 s 包络爬升（`motion_config.h:107`），t≈75 ms 时目标才到 3 cm/s；此时
     PWM ≈ 前馈 1.5 + KP·3 ≈ 5/255（2%），轮子不动是正常的；只要在 t≈425 ms 前实测仍 <0.5 cm/s 就锁存。
     重车/新胎/低电压时这是真实可达的误触发【推断】。
  3. `PID` 故障实际上不可达（参数都是编译期常量且非负），但它是“静默变成停车”的路径。
- 建议：① `speed_control.c:72-83` 增加“仅在 `target>0` 或整车有正向运动证据时才累计反向”，并提高确认到
  “累计反向距离 ≥0.3 cm 或持续 100 ms”；② 堵转判据改为“累计里程 <0.5 cm 且目标 ≥3 cm/s 持续 500 ms”，
  避免低速量化噪声主导；③ 把 `LINE_STOP_ENCODER` 从 `locked()` 中移出、改为“停车 + 允许按键重试
  （重试时 `speed_control_reset()` 已清状态）”，但保留“同一轮内第 3 次 → 不再允许”。
- 预期收益：消除历史现场出现过的两类误停车（这是“按了没反应/一起步就停”的根因之一）。
- 风险：放宽后真实的编码器断线/电机堵死会晚 100–150 ms 才停（40 cm/s 下约 4–6 cm 位移），可接受。
- 验证：主机已有反向/堵转夹具（`test/test_*` 系列）扩展“单计数抖动不锁存”“静止起步 400 ms 不锁存”。

#### 4.4 编码器跳变与里程合理性 【已核实】
- 证据：`odometry.c:76-77`：`|l| > ODOMETRY_MAX_SPEED_CM_S(650)×dt + 4×cm_per_count` 即返回 false；
  `:71` 半圈差 `-32768` 视为不可判向；`odometry.c:56-58` `dt` 必须 ∈(0, 15 ms]。
- 数值：dt=5 ms 时阈值 = 3.25 cm + 0.057 cm ≈ 3.3 cm/周期 → 约 233 个计数/5 ms → 对应 660 cm/s。
  当前最高目标 220 cm/s（快速组），余量 3×，不会误触发；但**打滑/轮子空转**（离地、过坑）不会触发该保护
  （空转计数在阈值内），只会污染里程。
- 后果：跳变保护是“防计数爆炸”，不是“防打滑”。真正影响完赛的是打滑造成的里程偏小（见 6/7 标定项）。

#### 4.5 tilt 俯仰保护：判据、误触发与死锁 【已核实】
- 证据：`tilt_guard.c:5-45`：`dt>0.015` 或非有限 → 返回 false（**同时会让 IMU 被判无效 → 触发 4.2 的永久降级**）；
  `|a|` 不在 0.70–1.30 g → 清空计时并返回 true（不误触发，好）；一阶低通 τ=40 ms；阈值 40°、确认 50 ms
  （`motion_config.h:77-79`）；`can_restart` 要求当前帧与滤波值都 ≤40°（`:35-36`）。
- 误触发：过坎/落地冲击时 `|a|` 越界 → 直接不计时（设计正确）；但**滤波后的 pitch 只在 |a| 合法帧更新**，
  所以连续冲击不会累积。误触发风险低。
- 死锁：锁存后（`main.c:276` 每周期无条件 `line_follow_stop(LINE_STOP_TILT)`）需要按键 + `imu_valid`
  + `can_restart`。若此时 I²C 已坏（`imu_valid=false`）或已降级到编码器 → **TILT 永远无法解除**，
  车永久停在 `STOPPED`，且 `locked()` 让 START 全部 `REJECTED_FAULT`。
- 建议：`main.c:237-243` 的确认条件改为“`imu.ready` 且 (`imu_valid` 或 `tilt_guard.can_restart` 的**最近一次有效值**)”，
  或允许“按住按键 2 s = 强制确认 TILT”（记录到诊断），因为 TILT 本质是“车被扶正后人工确认”。
- 验证：主机 `test/test_tilt*` 增补“IMU 失效时 TILT 可确认”。

---

### 5. 电机与安全

#### 5.1 STBY / PWM / 方向切换顺序：无上下桥直通风险 【已核实】
- 证据：`motor.c:95-106` `set_wheel()`：先 `SET_COMPARE(...,0)` → 再写 in1/in2 → 再写 CCR；
  `motor.c:112-128` `motor_apply()`：两轮都配置完才 `STBY=SET`；`motor.c:14-27` 上电先写低 STBY/方向再切输出模式；
  `motor.c:33-44` `motor_stop()` 先拉低 STBY。
- 分析：方向切换时 PWM=0；TB6612 内部有死区；IN1=IN2=1 只会是“短路制动”，不会直通。**结论：不会直通。**
- 一个细节：`set_wheel()` 每周期无条件重写 4 个方向引脚（8 次 `HAL_GPIO_WritePin`），
  在 in1/in2 两次写之间会有几十 ns 的中间态（00 或 11），因 PWM=0 无实际影响，但属于不必要的抖动源。
  建议：在 `MotorCommand` 里带 `direction` 缓存，只有变化时才写引脚（省 8 次写 + 去掉中间态）。

#### 5.2 零输出语义 【已核实】
- 双轮都为 0 → `motor_stop()` → **STBY 低 = 待机/滑行**（`motor.c:120-122`）。
- 单轮为 0、另一轮非 0 → STBY 高，该轮 IN1/IN2 已置为“前进方向”，CCR=0 → **短路制动**（`motor.c:102` 注释）。
- 含义：转弯时内轮为 0 是“刹车”，不是“自由轮”；这对枢轴有利，但会带来额外电流与横摆扰动，
  且**无法通过软件选择“滑行”**（想滑行只能整车双零 → 连外轮也停）。建议给 `MotorCommand` 增加
  `coast_left/coast_right` 语义（IN1=IN2=0 且 STBY 高）用于“内轮滑行”实验。

#### 5.3 急停路径与主动制动缺失 【已核实】
- 按键急停：`main.c:206-209` → `line_follow_stop(LINE_STOP_REQUEST)` + `motor_stop()` → **滑行**。
- 所有故障停车、路径完成停车（`main.c:281-284`）、`Error_Handler`（`main.c:145`）→ 全部 `motor_stop()` = 滑行。
- `motor_short_brake()`（`motor.c:48-56`）**零调用**（全工程 grep 只有 `include/motor.h:9` 声明）。
- 后果：停车距离 = v²/(2a_摩擦)，a_摩擦未知；220 cm/s 若 a=250 cm/s² 则 97 cm，若 a=150 则 161 cm。
  终点线后是否出界、故障后是否撞墙/掉台，全部取决于这个未测值。
- 建议：① 在 `main.c` 的停车路径（`:206-209` 按键急停、`:281-284` 路径完成、`:297-299` 故障）上增加**有界短路制动**（例如 80 ms
  `motor_short_brake()` 然后 `motor_stop()`），并在 `motion_config.h` 加 `STOP_BRAKE_MS`；
  ② 先架空实测短路制动电流/温升再启用（TB6612 允许，但堵转电流可能超过电机额定）。

#### 5.4 PWM 频率、分辨率、死区 【已核实】
- `board_config.h:25-27`：10 kHz，`ARR=6400-1`，prescaler 0 → 计数分辨率 6400 级；
  255 标尺映射到 6400 → 每 1 个指令单位 = 25 个计数（0.39% 占空比）。频率与分辨率都合适。
- 死区补偿为 **0**（`control_config.h:67-68` `MOTOR_LEFT/RIGHT_DEADZONE 0.0f`）→ 见 4.3 的起步弱输出问题。
  建议：架空实测“刚好能转动的最小 CCR”，把该值填进 `MOTOR_*_DEADZONE`（`motor_command.c:31` 已经实现了
  `command*gain + deadzone`，零指令仍返回 0，安全）。
- 前馈标尺：`SPEED_FEEDFORWARD=255/500`（`motion_config.h:187`）假定“满占空比 = 500 cm/s 空载”。
  若实车 12 V 空载轮速更高（AGENTS 记录 MG310 1:10 空载约 5.5 m/s），前馈会偏大 → 低速段超调；
  若电池跌落，前馈偏小 → 靠 PI 补。建议按实测“50% 占空比稳态轮速”重标一次。

#### 5.5 复位/上电瞬间的引脚浮空（推断，需硬件确认）
- 事实：复位后 GPIO 全部回到输入浮空，直到 `motor_safe_gpio_init()`（`main.c:155`，HAL 之前）把 STBY/IN1/IN2
  驱动为低。从复位向量到该函数执行约数百 µs～1 ms。
- 风险【推断】：若 TB6612 模块的 STBY/IN1/IN2/PWM 引脚没有外部下拉，这 ~1 ms 内 STBY 可能读到高 →
  驱动保持上一次方向 + PWM 引脚浮空（不确定电平）→ 可能出现瞬时转动或短路制动。
- 建议：确认模块上 STBY/IN1/IN2 是否有 10 kΩ 下拉（TB6612FNG  breakout 通常有，但需实测）；没有就外加。
  这一条只需万用表，是“复位/掉电安全”的最低成本项。

---

### 6. 感知（8 路数字灰度）

#### 6.1 阈值与极性：固定、编译期、无自适应 【已核实】
- 阈值：**不在固件里**。8 路是 `GPIO_MODE_INPUT` + `GPIO_PULLUP`（`board_config.h:7-9`、`main.c:54-60`），
  比较器阈值在模块电位器上 → 固件无法读取、无法自适应、无法逐通道补偿。
- 极性：`GRAY_INVERT_ENABLED=0`（`control_config.h:6-7`）→ raw 1 = 目标（黑线）；改极性必须重编译。
- 通道映射：`main.c:66-72` `read_raw()`：`GPIOA->IDR & 0x3F` 为 S0–S5、`GPIOB->IDR & 0x03 << 6` 为 S6–S7；
  权重 `gray_sensor.c:5` `{-7,-5,-3,-1,1,3,5,7}`。**两次 IDR 读不是原子快照**（相差约 1–2 个周期，
  220 cm/s 下 <0.001 cm，无影响）。
- 缺失：无通道失效检测（某一路恒黑/恒白时只会表现为位置偏移，不会被识别）。
  建议：增加“连续 N 周期 `raw_mask` 恒为 0x00 或 0xFF → 置 `sensor_stuck` 诊断位”，并在 START 门禁里
  拒绝“全黑/全白”（当前 `GRAY_NONE` 会让 `single_line_count=0` 从而拒绝，间接覆盖了全白；但全黑
  `raw=0xFF` → `line_mask=0xFF` → 宽线/歧义 → 也拒绝，所以行为上是安全的）。

#### 6.2 半跨、前视、单线覆盖 【已核实 + 推断】
- 半跨：权重 ±7 × 0.55 cm/单位（`motion_config.h:475` 的注释“grey position (~0.55 cm/unit)”）→
  **半跨 3.85 cm，总跨 7.7 cm**；`GRAY_FORWARD_OFFSET_CM=24`（`motion_config.h:159`）。
- 单线覆盖：黑线宽约 1.5–2 cm（按 2 cm 胶带估算）→ 覆盖 2 路左右 → `region_count==1, width 2`，属“窄线”，
  符合所有门禁。窄线在杆半跨边缘（车轴偏离 >3.85 cm）时会“看不见线” → 这正是 2026-11-06 记录
  “Q6 转角确认瞬间车轴仍在转角后方 4.7 cm、转完沿 x≈241 南行时传感器中心距导线 4 cm 在杆半跨之外”的机理。
- 24 cm 前视在弯道上会把“航向误差”混进位置测量（前视点横偏 ≈ 车轴横偏 + 24·sin(航向误差)），
  这是位置环的天然阻尼项，但也意味着**同一条线在直行/弯道下的等效增益不同**，高速时相位滞后更大【推断】。
- 建议：若要提高弯道稳定性，优先缩短前视（`GRAY_FORWARD_OFFSET_CM`）或在前视横偏里扣除 `24·heading_err`
  （位姿已知），而不是继续调 PID 增益。

#### 6.3 环境光/电池电压下降的鲁棒性：无任何补偿 【已核实 + 推断】
- 事实：无 ADC（grep `ADC` 无命中）、无电池电压监测、无发射强度控制、无基线自校准。
- 后果链【推断】：电池从 12 V 跌到 10 V → IR LED 电流下降 → 白底反射信号变弱 → 部分通道在**白底上**
  也输出“黑” → `line_mask` 出现额外区域 → `gray_classify` 返回 `GRAY_AMBIGUOUS`（`gray_sensor.c:71-91`）
  → `GAP_HOLD`，且 `LOST_LINE_STOP_ENABLED=0`（`control_config.h:22`）→ 以 `HOLD_SPEED_CM_S=40`
  （`motion_config.h:266`）继续跑（路径模式下 400 ms 后才停）。同时电机扭矩下降 → 堵转判据（4.3）更易触发。
- 建议（成本从低到高）：
  1. **电池电压监测**：PA0–PA5 已被灰度占用、PA6/PA7 PWM、PA8/PA9 编码器、PB0/PB1 灰度、PB6/PB7 编码器、
     PB8/PB9 I²C、PB10 按键、PB12–15 方向、PB5 STBY → **无空闲引脚**。可行方案：用 PB11（唯一空闲）
     加分压电阻 + 软件 ADC 采样（或用内部 `VREFINT` 通道 + ADC1_IN17 读 VDDA，**不需要外部引脚**）。
     推荐后者：`HAL_ADC` 读 VREFINT 反推 VDDA（3.3 V 轨），能发现 3.3 V 跌落但看不到 12 V 电池；
     要测 12 V 必须占用 PB11（分压 1:4 以内）。
  2. 低电压阈值 → 拒绝 START / 起步前用 LED 闪码提示。
  3. 运行期把“连续多帧 `GRAY_AMBIGUOUS` 且位置方差大”作为“传感器失准”诊断位，而不是当成路口。

#### 6.4 采样率与滤波的匹配 【已核实】
- 3 样本多数 @200 Hz → 等效约 15 ms 窗口（见 1.4）。模块本身的采样是连续模拟比较（无扫描时序），
  所以**没有“与模块扫描不同步”的问题**；这是本项目感知链唯一“干净”的地方。

---

### 7. 时钟与标定常量

#### 7.1 HSI 64 MHz 的实际误差影响（逐项） 【已核实（配置）+ 推断（量级）】
- 配置：`main.c:30-48` `HSI/2 × PLL16 = 64 MHz`，`FLASH_LATENCY_2`，`HCLK=64 MHz`、`PCLK1=32 MHz`（APB1/2）、
  `PCLK2=64 MHz`；`board_config.h:26` `BOARD_SYSCLK_HZ=64000000U`；校验 `HAL_RCC_GetSysClockFreq()==64 MHz`
  （`:47`，注意这只是 HAL 的**假定值**，不是测量值）。
- HSI 精度：出厂 25 °C ±1%，全温区约 ±2%，全电压范围可到 ±3%。板上无外部晶振（`HSE_VALUE` 注释
  `stm32f1xx_hal_conf.h:14` 明写“Unused”）。
- 逐项影响：
  - **控制周期**：SysTick 由同一时钟派生（`HAL_InitTick` 在 `HAL_RCC_ClockConfig` 末尾被重算，
    HAL `stm32f1xx_hal_rcc.c:945`），`dt` 用 tick 计数 → **比例自洽，控制律不受影响**；只是真实周期为
    4.9–5.1 ms。**无实质影响。**
  - **I²C**：SCL 由 PCLK1 派生，±2% → 对 400 kHz 快模式无影响（从机容忍度远大于此）。
  - **UART**：**本工程没有任何 UART/串口/printf**（grep 无命中）→ 无影响。这也意味着**没有遥测通道**（见缺失能力）。
  - **PWM**：10 kHz ±2% → 对 TB6612/电机无影响。
  - **DWT 计时**：`cycle_microseconds()` 除以常数 64（`main.c:109`）→ 时钟偏 2% 时报告值偏 2%，
    对 5 ms/10 ms 判据无影响。
  - **唯一真实影响**：`route_elapsed_ms` 等“墙钟时间”偏 2%，以及**若将来加串口/WS2812 等对时序敏感的外设**
    需要重新评估。
- 结论：**HSI 不是当前的稳定性瓶颈**，不必换晶振；但要知道“5 ms 周期”实际是 4.9–5.1 ms。

#### 7.2 标定常量链的一致性问题 【已核实】
- `motion_config.h:136` `ODOMETRY_DISTANCE_SCALE=1.0f`（2026-11-08 由 0.95 改为 1.0），
  注释说明 1064 计数/圈来自架空手转实测，**但 2026-10-23 在实车直线上实测的“目标 1 m 实走 1.53 m”
  所对应的 1.53 倍滚动/打滑修正被丢掉了**。这两件事不矛盾（旧 1.53 是配 1560 计数的旧轮），
  但意味着**当前配置没有任何“负载下滚动周长”的实测**：1064 计数是空转手测，轮子受压后有效半径会变小，
  里程会偏大（车以为走得更多）→ 减速点/waypoint **提前**触发 → 转弯点偏早（与 2026-11-08 “起转偏迟”
  的调整方向相反）。方向不定，必须实测。
- 转角标定：`ODOMETRY_HEADING_SCALE=0.641`（`motion_config.h:141-143`），来源是“0.77 系数下退出测得 90.05°，
  用户目测实际约 75°”的单点修正 → **仅在 IMU 失效时使用**（IMU 正常时不参与）。
- 轮距 `WHEEL_TRACK_CM=14.0`（`:154`）、轮径 4.8（`:144-145`）：均为用户提供值，未见实测证据。

---

## 缺失能力

| 能力 | 现状证据 | 后果 | 建议 |
|---|---|---|---|
| **电池电压监测** | 全工程无 ADC（grep `ADC` 无命中）；无分压采样；`main.h` 无电压字段 | 电压跌落时：① 灰度对比度下降 → 误判宽线/多区域 → GAP_HOLD；② 电机扭矩下降 → 堵转锁存；③ 3.3 V 跌落 → 随机复位。三种都以“不明原因停车”收场，现场无法判因 | 用内部 `VREFINT`（ADC1_IN17，不占引脚）测 VDDA；若要测 12 V 需占 PB11（唯一空闲脚）+ 分压。加到 START 门禁与 200 ms 周期诊断 |
| **遥测/日志** | 无 UART/USART/printf；只有 SWD 可读的 `g_diagnostics`（`main.h:7-74`） | 比赛现场没有 SWD 时**完全不可观测**；每次判因都要接调试器、且 halt 有 IWDG 复位风险（2.3） | 最少：把 `stop_reason` 编码成 STBY 引脚闪码；进阶：PB11 软串口或把快照写 Flash 页（`HAL_FLASH` 已启用） |
| **复位原因与跨复位快照** | 无 `RCC_CSR` 读取、无备份寄存器、无 `.noinit`；`g_diagnostics` 在 .bss | IWDG 复位与掉电不可区分；复位后 `stop_snapshot` 丢失，等于“跑完一局什么都没留下” | `.noinit` 结构保存 `{magic, reset_flags, stop_reason, stop_ms, route_index, timing_fault_us}`（约 40 B） |
| **故障恢复手段** | `locked()` 的 4 个原因只能复位（4.1）；无按键清故障；`ROUTE_AUTO_RESUME_ENABLED=0`（`motion_config.h:85-86`） | 一次瞬态 = 本轮 DNF，且必须人工断电重启 | 分级恢复：瞬态类（TIMING/ENCODER）允许按键重试 N 次；持续类保持锁存 |
| **运行期 I²C 总线恢复** | `recover_bus()` 注释明确 “Startup only”（`mpu6050.c:58-60`） | 总线被拉死后，之后每个周期都白白阻塞（最长 25 ms×2），并永久降级航向 | 连续 N 次失败 + 车速为 0 时执行一次恢复；运动时只降级不恢复 |
| **IMU 零偏在线重估** | `mpu6050_update()` 只做积分，无 ZUPT/无零偏更新（`mpu6050.c:271-318`） | 温漂导致整轮航向缓慢漂移（量级未测） | `STOPPED` 且 |gyro|<2 dps 持续 200 ms 时更新零偏 |
| **传感器自检** | 无逐通道统计、无恒值检测 | 单路损坏只表现为位置偏移，会被当成“线偏了” | 累计每路“命中率”，异常通道置诊断位 |
| **主动制动** | `motor_short_brake()` 零调用（5.3） | 所有停车都是滑行，距离不可控 | 先架空测电流，再加 `STOP_BRAKE_MS` 有界制动 |

---

## 未标定参数表

| 参数 | 当前值 | 位置 | 来源/性质 | 对完赛的影响 | 标定方法 |
|---|---|---|---|---|---|
| `LEFT/RIGHT_COUNTS_PER_WHEEL_REV` | 1064 | `motion_config.h:152-153` | **实测**（2026-11-08 ST-Link 架空手转 10 圈 10641 计数） | 基准，可信 | 已标定；建议负载下复核 |
| `ODOMETRY_DISTANCE_SCALE` | 1.0 | `motion_config.h:136` | **估值**（无负载滚动/打滑修正） | 里程整体比例误差 → 减速点/waypoint/离口去重全部同步偏移 | 赛道直段：命令 200 cm，量实际位移，比例 = 实际/读数 |
| `LEFT/RIGHT_WHEEL_DIAMETER_CM` | 4.8 | `motion_config.h:144-145` | 用户提供，**未实测** | 与上一条共同决定 cm/计数 | 游标卡尺 + 滚动一周实测 |
| `WHEEL_TRACK_CM` | 14.0 | `motion_config.h:154` | 用户提供，**未实测** | 只影响编码器估角（IMU 正常时不用） | 架空左右轮各转 10 圈，量轮心距 |
| `ODOMETRY_HEADING_SCALE` | 0.641 | `motion_config.h:141-143` | **单点目测**（90.05°→约 75°） | IMU 失效后整轮转向角系统性偏小 | 架空转 90° 量实际角 |
| `ENCODER_LEFT/RIGHT_SIGN` | −1 / +1 | `motion_config.h:163-164` | 2026-11-09 随电机极性反转 | 符号错 → 起步即 REVERSE 锁存 | 手推车前进，看 `left/right_speed_cm_s` 是否同为正 |
| `MOTOR_LEFT/RIGHT_FORWARD_IN1_HIGH` | 1 / 0 | `board_config.h:19-20` | 用户指定（未注明实测） | 符号错 → 车反向跑 | 架空单轮点动 |
| `MOTOR_LEFT/RIGHT_DEADZONE` | 0.0 | `control_config.h:67-68` | **未标定** | 低速/起步弱，易触发堵转误判 | 架空找“刚好转动”的最小 CCR |
| `SPEED_FEEDFORWARD` | 0.51 PWM/(cm/s) | `motion_config.h:187` | **估值**（假定 500 cm/s @ 满占空比） | 低速段超调/欠驱动 | 实测 50% 占空比稳态轮速 |
| `SPEED_KP/KI/KD` | 1.2 / 8.0 / 0.0 | `motion_config.h:181-183` | 未标定初值 | 速度环带宽/超调 | 阶跃响应 |
| `SPEED_INTEGRAL_LIMIT` | 10.0 | `motion_config.h:184` | 未标定 | 抗饱和能力 | 同上 |
| `POSITION_KP/KI/KD` | 1.8 / 0 / 0.025 | `motion_config.h:207-209` | 未标定（单位 (cm/s)/权重） | 巡线纠偏强度 | 实车扫参 |
| `BRAKING_SAFE_DECEL_CM_S2` | 250 | `motion_config.h:392` | **估值**，但 `BRAKING_CALIBRATION_CONFIRMED=1`（`:384-386`）已启用 | 假设过大 → 入弯超速冲线；假设过小 → 过早减速变慢 | 高速松油门（STBY 低）测 v-t 曲线 |
| `BRAKING_DISTANCE_MARGIN_CM` | 2.0 | `motion_config.h:394` | 估值 | 入弯余量 | 与上一条一起标 |
| `MPU6050_CALIBRATION_MAX_BIAS_LSB` | 328 (=20 dps) | `motion_config.h:396` | 宽松门限 | 允许大零偏通过 → 航向漂移 | 静止时读 `imu_gyro_z_bias_lsb` 分布 |
| `MPU6050_CALIBRATION_MAX_CENTRAL_SPAN_LSB` | 64 (=3.9 dps) | `motion_config.h:397` | 未按实车噪声定 | 上电有人动车 → 零偏污染 | 记录静止/扰动两组的跨度分布 |
| `MPU6050_I2C_TIMEOUT_MS` | 2 | `motion_config.h:63` | 试凑 | 太小 → 频繁降级；太大 → 阻塞超预算 | 读 `imu_last_i2c_status` 统计 |
| `SPEED_STALL_TIMEOUT_S` | 0.350 | `motion_config.h:195` | 估值 | 起步误停 vs 真堵转漏检 | 架空/地面起步测“从 0 到 0.5 cm/s”的时间 |
| `SPEED_REVERSE_CONFIRM_*` | 50 ms / 0.10 cm | `motion_config.h:199-200` | 2026-10-30 为压单计数噪声而定 | 太松 → 单计数误锁存 | 静止时统计反向计数的概率 |
| `SENSOR_FILTER_SAMPLES` | 3 | `control_config.h:41` | 未按噪声定 | 滞后 5–10 ms | 比较 2/3/4 的实车抖动 |
| `TURN_PIVOT_APPROACH_CM` | 10.0 | `motion_config.h:306` | 2026-11-08 用户实测 17 偏迟 → 改 10 | 起转点几何偏差 → 出口捕获 | 实车 `turn_trace` |
| `STARTUP_RAMP_TIME_S` | 1.0 | `motion_config.h:107` | 用户要求 | 起步过快 → 打滑/丢线；过慢 → 耗时 | 计时 |
| `CONTROL_PERIOD_MS` | 5 | `control_config.h:39` | 设计值（实际 5 ms ±抖动，见 1.1） | — | 读 `task_duration_us`/`interval_ms` |
| `GRAY_FORWARD_OFFSET_CM` | 24.0 | `motion_config.h:159` | 用户实测 | 前视过大 → 弯道相位滞后 | 卷尺 |
| `MOTOR_PWM_HZ` | 10000 | `board_config.h:25` | 设计值 | 无（合适） | — |

---

## 附：本次审计用到的可复核命令

```bash
# 构建基线（本次实跑，SUCCESS）
pio run                      # Flash 51188 B / RAM 10888 B

# HAL I²C 超时漏洞（BUSY 等待忽略调用方 2 ms）
grep -n "I2C_TIMEOUT_BUSY_FLAG" \
  ~/.platformio/packages/framework-stm32cubef1/Drivers/STM32F1xx_HAL_Driver/Src/stm32f1xx_hal_i2c.c

# 最大栈帧（控制路径 188 B；__kernel_rem_pio2f 372 B 属 newlib 大参数三角）
arm-none-eabi-objdump -d .pio/build/genericSTM32F103C8/firmware.elf | grep "sub\s*sp"

# 缺失能力核查（均应无输出）
grep -rn "ADC\|UART\|USART\|printf" src/ include/
grep -rn "RCC_CSR\|BKP\|noinit" src/ include/
```
