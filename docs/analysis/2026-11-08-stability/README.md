# 稳定性与完赛成功率改进清单（固件 + 仿真器联合审计）

- 日期：2026-11-08
- 范围：固件 `car_stm32`（C/HAL）、仿真器 `stm32car_simulator`（TS）、主机测试与路径/配置链
- 方式：三路只读子审计 + Lead 精读控制/FSM + 复跑测试与构建。**未改任何源码、未烧录、未接硬件、未操作电机。**
- 子报告：
  - `01-hardware-io.md`：底层 I/O、调度、故障处理、标定常量（542 行）
  - `02-sim-parity.md`：仿真实测、C/TS 一致性、方案 5/6 失败边界、物理敏感度（465 行）
  - `03-tests-observability.md`：主机测试实测、覆盖缺口、可观测性、标定流程（324 行）
- 标注：**【实测】**=本次真跑的命令输出；**【读码】**=源码/HAL 事实；**【推断】**=由事实推导、未实车验证。

---

## 0. 一页结论

**当前最大的问题不是"控制律不够好"，而是"验证链和部署链已经失真"。**

1. **`pio run` 编出来的是 4 行调试表，不是 30 步正式赛道表。**【实测】
   `src/route_table.c:15` 默认 `ROUTE_SCHEME_SELECT 0`，`platformio.ini` 没有任何 `-D` 覆盖。
   `.rodata` 里 `route`（0x0800c3f0）大小 128 B = 4 × 32 B `RouteStep`，`route_count`（0x0800c470）**实际值 = 4**；
   首行字节解出 `junction_count=3 / turn_speed=50.0 / cruise=80 / angle=+90°`，正是方案 0 的调试行。
   **方案 1–7 都不在这份固件里。**
2. **"主机套件 97 PASS / 全绿"不可复现。**【实测】`sh test/run_host_tests.sh` 退出 **134**，
   37 行 PASS（其中 6 行是重复执行），在 `test_motor_hal.c:85` 的过期极性夹具 abort；另有 7 个套件默认 SKIP。
   脚本 `run_host_tests.sh:141` 把 `$test_binary` 写在 `if/else` 外，导致"跳过就重跑上一个块的旧二进制"。
3. **仿真 parity 的红不是 C/TS 失配，而是方案 5/6 真的跑不完。**【实测】
   `node tests/firmware_parity.mjs` 退出 1（方案 5，index 10/29，`ROUTE_FAILED/failure=11`）；
   把 finish 断言换成打印后 **7 组逐帧一致**（最大目标误差 ≤0.043 cm/s，失败点也相同）。
   `verify_course` 七组 overall FAIL：1=76.75 s、2=65.77 s、3=28.75 s、4=60.94 s、5=40.59 s DNF、6=54.80 s DNF、7=17.93 s。
4. **三份"真相"已经分叉。**【实测】`sync_new_track_routes.py --check` 退出 1：
   `new_track_routes.json` 里方案 1–4 是 160/28，实际 `src/route_table.c` 是 1=80、2=80+160、3=160/18、4=160。
   README 第 21/37 行"七组全 FINISHED"、AGENTS.md 2026-11-09 的圈速（1=66.42 s、3=11.32 s、5=65.70 s）
   全部与本次实测不符。**任何按旧记录做的判断都要重做。**
5. **2026-11-08 的三项修复还没上板**：灰度位置 PID 取代位姿控向、START 位姿对齐、`TURN_PIVOT_APPROACH_CM` 17→10。
   而仿真证明 **17→10 正是当前方案 5/6 挂掉的扳机**（改回 17：5 完赛 74.56 s、6 完赛 67.33 s，1/2/3/7 仍完赛）。

**要提完赛成功率，优先级是：先让"跑的是对的表、测得出问题、刹得住车"，再谈速度。**

---

## 1. 当前真实状态（先把地面校准）

| 项目 | 文档/历史说法 | 本次实测 | 结论 |
|---|---|---|---|
| 固件路径表 | 方案 1–7 可选 | `route_count=4`（方案 0 调试表） | 正式表未编进固件 |
| 主机套件 | 97 PASS | EXIT 134，37 PASS / 0 FAIL，`test_motor_hal.c:85` abort | 不可作为门禁 |
| 默认跳过的套件 | — | 7 个（`ROUTE_NEW_ALGO_TESTS` / `ROUTE_GENERATOR_CHECK` / `ROUTE_OLD_ENCODER_TESTS`） | 覆盖被静默关掉 |
| 仿真套件 | 24 PASS | **52 PASS**（exit 0） | 仿真自身是绿的 |
| C/TS parity | 七组全 PASS | **exit 1**（方案 5 finish 断言）；逐帧仍一致 | 红在"5 跑不完" |
| verify_course | 七组 overall PASS | **overall FAIL**（5/6 DNF；1/2/4 元件覆盖 24–25/27） | 完赛与记分都不是全绿 |
| 配置单一真相 | `--check` PASS | **exit 1**（JSON 与表差 93 行） | 表是手工改过的 |
| 构建 | — | Flash 51188 B / 65536（78.1%），RAM 10888 B / 20480（53.2%） | 余量足够，RAM 需为 trace 扩容留量 |

> 提醒：本次审计的"方案 1"是表内 **80/28**，不是文档里的 160/28。所有圈速对比都要按表内实际值读。

---

## 2. 完赛会怎么失败：7 条故障链

按"一条链断掉就 DNF"的方式组织，每条都能指到代码或实测数据。

### 链 A｜部署：跑的根本不是正式路线
`route_table.c:15` 默认 0 + `platformio.ini` 无 `-D` → 4 行调试表（4 个动作、约 6 m）。
车会在赛道上按调试路线提前 STOP 或转向。**这是唯一一个"不改算法、1 行就能修"的 DNF 原因。**

### 链 B｜时序/故障锁存：一次 I²C 抖动 = 整轮 DNF
- 运行期每周期 **2 次** I²C 事务（`mpu6050.c:285-296`：INT_STATUS 1 B + 14 B burst）。
- 传入超时 2 ms（`motion_config.h:63`），但 `HAL_I2C_Mem_Read()` 内部**先用硬编码 25 ms 等 BUSY 标志**，
  完全忽略传入值（HAL `stm32f1xx_hal_i2c.c:338,2696`）。总线被电机干扰卡住时单周期可阻塞 ~50 ms。**【读码】**
- 这会同时命中：`dt>15 ms` → `LINE_STOP_FAULT`（`line_follow.c:397-401`）、`timing_guard` 单次 ≥10 ms 硬限，
  而 `locked()`（`line_follow.c:33-36`）让 `FAULT/ENCODER/IMU/TILT` **只能断电解除**。
  现场表现就是"按 START 没反应，只更新 `start_result`"（2026-11-08 已发生过一次同族故障）。
- 正常时 2 次事务约 0.55 ms（≈11% 预算），但**这段阻塞发生在灰度快照之后、`motor_apply` 之前**，
  等于给每个控制周期固定加 0.55 ms 作动延迟；I²C 一抖就放大成 25–50 ms。

### 链 C｜航向降级：一次坏样本 = 整轮编码器航向
- `line_follow.c:417-421` 是 `heading_source` 唯一的运行期写入：**任一周期** `imu_valid=false`
  （I²C 失败、DATA_RDY 缺失、角速度 >12 rad/s、raw 饱和）就永久切 `HEADING_ENCODER`，不再尝试 IMU。
- `main.c:227` 在 IDLE 也在轮询 → **车停在起跑线等按钮的几十秒里也会降级**。
- 降级后航向只靠 `ODOMETRY_HEADING_SCALE=0.641`（注释自认"目测修正，非精密标定"）→ 位姿横偏漂移
  → `gray_plausible()` 的 12 cm 门、`ROUTE_WAYPOINT_CONFIRM/EXIT` 的 14 cm 门全部被污染。
- 同一条路径还**静默关掉俯仰保护**（`main.c:271-272` 要求 `heading_source==HEADING_IMU`）。

### 链 D｜转弯几何：固定 10 cm 起转 + 制动滑行 = 出弯偏 4.7 cm（方案 5 的直接死因）
帧级证据（`/tmp/replay-current/scheme5.csv`）：
```
18475 ms idx9 EXECUTING (367,116)  ← Q13 灰度确认（杆已在角点 x=345）
19015 ms idx9 EXECUTING (352,113)  ← 实际起转点 x≈352，已在角点前 7 cm
19945 ms idx9 CLEARING  (340,117)  ← 出弯轴心 x=340.3，比 x=345 偏西 4.7 cm
20205 ms idx10 FOLLOW   (339,122)  ← 进环岛行，24 cm 前视先压到环岛 NE 斜边
22000 ms idx10 GAP_HOLD pose_cross=+12.3 → 超 12 cm 门，灰度开始"信任"错线
22750 ms idx10 TRACKING (318,133) mask=56 pos=+1  ← 被环岛另一条导线带走
24520–40585 ms  EXECUTING↔RECOVERING 22 次（WRONG_WAY），最终 EXIT_LOST @ (342.6,106.7)
```
**机制**：`TURN_PIVOT_APPROACH_CM` 是固定距离且不含制动滑行；确认点到实际起转多滑 7 cm，
起转点落在角点前 7 cm → 出弯偏西 4.7 cm → 前视杆先抓到环岛斜边 → 位姿横偏 >12 cm 后
`gray_plausible()` 反过来信任错线 → 环岛 6 cm 位姿门（`ROUTE_WAYPOINT_RING_CONFIRM_CM`）永远进不了 V0。
**不是 PID 权限不足**：失败段 PID 一直在输出（pos=±1..5），它纠的是错的那条线。

方案 6 是同一族的另一种表现：行 20 右转出弯偏东 4.5 cm + 残速 130 cm/s + R12 空心电阻候选
→ 外侧通道丢线 → `POSE_BOUNDED_LOSS_30cm` 到期 → `LINE_STOP_LOST`。

### 链 E｜制动：规划用 250 cm/s²，实车只有 ~96
- `BRAKING_SAFE_DECEL_CM_S2=250`（`motion_config.h:392`）被 `BRAKING_CALIBRATION_CONFIRMED=1` 当作已标定启用，
  而 2026-11-07 现场 RAM 快照的 `braking_accel_cm_s2≈-95.8`（`motion_config.h:327-331` 注释自己写着）。
- 高估 2.6 倍 → 制动窗口按 `v²/(2·250)` 开，实车需要 2.6 倍距离 → 到角点仍有 120 cm/s
  → `entry_speed_ready()` 不过 → `ROUTE_BRAKING` 只有 24 cm / 2000 ms 预算（`JUNCTION_ENTRY_BRAKE_*`）
  → 必然 `FAILURE_ENTRY_SPEED` → RECOVERING/FAILED。
- 同一个数字被写死进仿真 plant（`config.ts:101` `MOTOR_MAX_DECEL=500` + 短刹 τ=0.08 s），
  所以**仿真里"刹得住"在实车上不成立**。这是"仿真完赛 ≠ 实车完赛"的第一号原因。
- 另有三个相关事实：`motor_short_brake()`（TB6612 短路刹车，`motor.c:48-56`）**全工程零调用**；
  反向制动两个开关默认 0；`CORNER_ENTRY_DECEL_CM_S2=100`（`motion_config.h:330`）**定义了但从未被引用**（死常量）。
  即：注释里"弯前用保守 100"的意图没有接线。

### 链 F｜感知：数字灰度 + 无电压/光补偿
8 路是纯 GPIO 数字量，阈值在模块电位器上，固件不可见、无逐通道标定、无自检；
3 样本逐位多数滤波（`gray_sensor.c:102-119`）额外带 5–10 ms 滞后。
电池下跌会同时造成 IR 对比度下降（→宽线/多区域→GAP_HOLD）与扭矩下降（→堵转判据），
而固件**无 ADC、无电池监测、无 UART**（grep `ADC|UART|USART|printf` 全无命中）。

### 链 G｜位姿累积：没有重锚，27 个弯靠死推算
- 位姿链 = START 锚点 + 表内累计长度（`route_start` 把 `segment_length_cm + 5` 逐个累加）。
- 运行期**没有任何重锚**：灰度确认节点时不修正 x/y，出弯时不修正航向。
- 陀螺零偏残余 + 编码器打滑 + 轮径误差在 27 个弯/多圈里单向累积，而位姿同时决定
  "是否已过角点"（12 cm 门）、"是否出弯"（14 cm/0.12 rad）、"灰度是否可信"（`gray_plausible` 12 cm 门）。
- 链 C 的降级会把这条链的误差放大 2–3 倍。

### 链 H｜配置/标定：表、里程、轮距都还是"半标定"
- 表：JSON 与 C 表分叉（93 行），`--check` 红；表内长度有手工调试值（第 0 行 100、第 2 行 70）。
- 里程：`COUNT=1064` 是左轮实测（可信），`ODOMETRY_DISTANCE_SCALE=1.0` 与 `π×4.8/1064` 自洽，
  但**没有贴地 1 m 复核**；右轮计数直接抄左轮；轮径只有"用户说 48 mm"。
- 轮距 14.0 cm 无实测步骤，而仿真扰动显示 **14.0→14.5 cm（+3.6%）整圈就挂**。
- 仿真敏感度（方案 1@80，13 个单变量扰动 **9 个翻红**）：灰度杆间距 ±0.1 cm、前伸 ±2 cm、轮距 +0.5 cm、
  最大加速度 500→300、驱动 τ 0.12→0.08、每圈计数 1064→780 … 都是"一票否决级"。
  **"仿真完赛"是一个非常窄的参数岛，不能当实车通行证。**

---

## 3. 改进清单（按优先级；每条给证据、改法、收益、风险、验证）

### P0｜先止损：不改控制律，1–2 天可完成

| # | 动作 | 证据 | 预期收益 | 验证 |
|---|---|---|---|---|
| **P0-1** | 让固件编进正式表：`platformio.ini` 加 `-DROUTE_SCHEME_SELECT=1`（或把默认值改 1），并把 `route_scheme`/`route_count` 写进 `g_diagnostics` | `route_table.c:15`、`firmware.elf` 的 `route_count=4` | 从"必然 DNF"变成"跑对的路线"；SWD dump 一眼确认板上跑哪组 | `pio run` 后 `arm-none-eabi-nm` 看 `route_count=30`；dump 里 `route_scheme=1` |
| **P0-2** | 修测试门禁三处：① `run_host_tests.sh:141` 的陈旧二进制；② `test_motor_hal.c:85` 极性按 `board_config.h:19` 更新；③ `python3 test/sync_new_track_routes.py` 重生成表并让 `--check` 通过 | 本次实测 EXIT 134、`--check` 差 93 行 | 让"绿"重新有意义；顺带消掉 2 个红测 | 重跑聚合套件，PASS 行不再重复；`--check` exit 0 |
| **P0-3** | 实测 `a_safe` 并接进 `BRAKING_SAFE_DECEL_CM_S2`：读本轮最负实测减速度（已加诊断字段）或 STOP 滑行法 `a=v²/(2d)`，3 次取 0.8 折。**操作手册：`docs/evidence/2026-11-08-braking-calibration/README.md`** | 现场 -95.8 vs 标称 250；链 E | 弯前减速点提前 ~2.6 倍距离，消掉"入弯超速→ENTRY_SPEED→DNF"；同时让高速组有物理依据 | 仿真把 plant decel 改成实测值 + `a_safe` 同步改，重跑方案 1–4；实车看 `braking_required_cm_s2` 与 `braking_accel_cm_s2` 是否同量级 |
| **P0-4** | 烧录并验证三项已做未上板修复（灰度控向、START 位姿对齐、pivot 10）；验证顺序：架空→直线 2 m→单弯→整圈 | 本工作树有未提交改动，AGENTS 明确"未烧录" | 确认现有修复真的有效，避免"在错误基线上继续调参" | 上板后看 `state=LINE_TRACKING`（不是 GAP_HOLD）、`position=±3` 时左右目标差 8–12 cm/s |
| **P0-5** | **起转距离决策**：它现在是**一个全局常量**，而两类需求相反——实车 10 cm 是"17 偏迟"的观察结果，仿真 17 cm 才能救 5/6。过渡做法：普通组维持 10（实车已验证方向），快速组只在仿真/标定阶段用 17；**同时必须尽快做 P0-6**，否则二者永远互斥 | 仿真：17 救回 5/6（74.56/67.33 s），代价 1 慢 1.2 s、2 慢 4.3 s；17 叠加其他误差仍会挂 | 让 5/6 从"仿真必挂"变成"可跑"，且不牺牲普通组 | 同一常量不能同时满足两类需求 | 仿真重跑七组；实车在两个 90° 弯量出弯横向误差 ≤2 cm |
| **P0-6** | 起转/制动解耦（P0-5 的根治版）：把"固定 10 cm"改成 `max(0, 节点确认点 → 角点距离 − 制动滑行 − 弧线入弯余量)`，即用位姿已知角点算，而不是全局常数 | 链 D；固定常量在不同速度/不同弯上必然错位 | 高速/低速、弧线/枢轴共用一套几何，不再"救 5 就慢 1" | 仿真扫 cruise 80–160 看是否单调改善；主机回归加一条"起转点=角点−滑行"断言 |

### P1｜稳定倍增器：改控制/执行/位姿，1–2 周

| # | 动作 | 证据 | 预期收益 | 风险/前提 | 验证 |
|---|---|---|---|---|---|
| **P1-1** | **主动制动**：`ROUTE_BRAKING`/STOP/故障停车调用 `motor_short_brake()`（TB6612 短路刹车，已实现零调用），先台架测刹车距离/电流/温升 | `motor.c:48-56`、链 E | 等效减速度可到滑行的 2–3 倍，且不需要负 PWM、不违反"不倒车"约束；是比反向制动更安全的提速手段 | 需确认 TB6612 短路刹车电流与电机温升；不能与 STBY 待机语义混淆 | 架空/低速：同一速度下"滑行 vs 短刹"的停车距离；写入 `a_safe` 后重跑仿真 |
| **P1-2** | **IMU 降级去抖 + 可恢复**：连续 N 次（如 20 次/100 ms）失败才降级；IMU 恢复时用当前编码器航向做偏移无缝接回；俯仰监测不再依赖 `heading_source` | `line_follow.c:417-421`、`main.c:227,271` | 消掉"起跑线等按钮时抖一下，整轮编码器航向"；恢复俯仰保护 | 要保证接回时航向连续（用 offset 对齐，不跳变） | 主机注入"单帧失败/连续失败/恢复"三组用例；实车拔插 I²C 观察 `heading_fallback_reason` |
| **P1-3** | **I²C 降阻塞**：把 INT_STATUS + 14 B 合并成一次 15 B burst；读取移到 `motor_apply()` 之后；给 BUSY 等待加自己的上限（或改 I²C IT/DMA） | `mpu6050.c:285-296`、HAL 25 ms | 正常 0.55 ms→0.4 ms 且作动延迟归零；最坏从 ~50 ms 降到 ~2 ms，链 B 基本消失 | 需要确认 MPU6050 支持从 0x3B 连续读 15 B（含 INT_STATUS 在 0x3A） | 示波器/`task_duration_us` 峰值；故意短接 SDA 看是否仍锁故障 |
| **P1-4** | **故障分级 + 可恢复**：区分"安全锁存"（编码器跳变/持续反向/俯仰）与"瞬态"（单次超时/计时超预算）；瞬态允许有限次重试并记录；提供长按清除（写 noinit 记录原因） | `line_follow.c:33-36,397-401,1141`、链 B | 现场一次瞬态不再等于 DNF；"按了没反应"有明确出口 | 不能放宽真实硬件故障的停车；长按要防误触 | 主机：单次 12 ms 周期→不锁；连续 3 次→锁；长按→清除且 `stop_reason` 保留 |
| **P1-5** | **位姿重锚**：灰度节点确认且 `pose_matches` 通过时，把里程 x/y 沿段方向重锚到"角点 − 24 cm"；出弯确认居中线时把航向按出口轴做软校正（如 30% 混合） | 链 G；`route_start` 的 waypoint 累加 | 把 27 个弯的累积漂移压到 1 个弯以内；`gray_plausible`/waypoint 门的输入变干净 | 必须用 `pose_matches` + 居中窄线双门，防印刷图形误锚 | 仿真：人为给里程 +5% 误差，看重锚后是否仍完赛；实车看 `pose_cross_cm` 是否收敛 |
| **P1-6** | **增益随速度缩放**：`POSITION_KP`/前视按 `v/v_ref` 调度（`Kp_eff=Kp·clamp(v/80,1,1.6)`），并给 `POSITION_CURVE_SLOWDOWN` 一个非零值（如 0.3） | `motion_config.h:207,210`；仿真 cruise 扫描非单调 | 让 120–160 的边界从"刀尖"变宽；高速时大偏差自动降速 | 需重跑全部回归；增益过高会摆振 | 仿真扫 100/120/140/160，要求单调且圈速不退化；实车看 `turn_yaw_rate` 是否抖 |
| **P1-7** | **低速量化与起步**：0.01417 cm/计数在 5 ms 下单个反向计数原始等效 2.83 cm/s，经 30 ms 低通后约 −0.59 cm/s，已越过 −0.5 阈值；前馈 0.51 + 死区 0 使 40 cm/s 只有 8% 占空比。标死区、提高低速前馈/积分、把反向确认改成"连续 2 计数或位移" | `speed_control.c:47-49,72-83`；`motion_config.h:187`；`control_config.h:67-68` | 消掉起步堵转误锁与低速速度反馈台阶；转弯内轮/离口 16 cm/s 段更可控 | 反向确认放宽会延迟真实反向故障 | 架空逐档 PWM 找起动阈值；主机注入单计数反向序列，确认不再锁 |

### P2｜能力与验证：让"下次出问题能定位、能复现"

| # | 动作 | 收益 |
|---|---|---|
| **P2-1** | 电池电压 ADC + 低压降速/告警（分压进 ADC，`g_diagnostics.battery_mv`） | 消掉"后段对比度/扭矩下降"这类不可见退化；赛前能判断电量 |
| **P2-2** | 黑匣子：`noinit` 区保存复位原因（`RCC_CSR`）+ 最后一次 `stop_snapshot`；STOP 后用 UART 一次性 dump trace CSV | 现在只能 SWD halt-dump，且 halt>0.43 s 会被 IWDG 复位丢证据（`main.c:118`）；这是排障成本最高的一环 |
| **P2-3** | 诊断补位姿：`navigation_trace` 加 `pose_x/y/cross/gap`，容量 128→512 或"短窗+长窗"；`start_observation` 加结构化拒绝原因；`LineStopReason` 细分丢线原因 | 2026-11-08 那条"位姿漂移→否决灰度→盲行→停车"的链跨数秒，640 ms 窗口装不下；现在只能看到最后一小段 |
| **P2-4** | 单一真相：常量由一份源生成/校验（`motion_config.h` ↔ `config.ts` ↔ `new_track_routes.json` ↔ `route_table.c`），CI 跑 `--check` + parity | 消掉本次发现的 93 行表漂移与"JSON 说 160、表里 80"这类事故 |
| **P2-5** | 测试覆盖：抽 `main_step()` 覆盖按键/START/STOP/计时接线；恢复 `test_reverse_feedback` 到默认门禁；加"高速 220 跑 30 步不 ROUTE_FAILED"回归；加 `gray_plausible` 两分支、`JUNCTION_COUNT_CLEAR_CM` 边界 | `src/main.c` 目前零主机覆盖，而两次现场"按了没反应"都在这一层 |
| **P2-6** | 仿真"实车化模式"：decel 96、死区/前馈实测值、灰度杆几何、IMU 噪声+延迟、打滑系数；**上车门禁 = 在该模式下七组仍完赛** | 把"仿真绿"变成"敢上车"；本次 9/13 扰动翻红说明当前模式太乐观 |
| **P2-7** | 结构性提速（按性价比）：① 环岛速度按组可调（现在全局 24，占方案 5 的 21%）；② `CANDIDATE/CLEARING` 的位姿横偏修正（需完整实现，不能"同符号直接减"，已试过失败）；③ 修 `turn_speed` 对 90° 滚弯行无效、`cruise<70` 判表非法这两个配置陷阱 | 这是方案 5/6 真正再快的路径；但必须在 P0/P1 之后 |
| **P2-8** | 元件窄笔画判据：R3 笔画被当节点（每圈多 1 次计数、约 2.5 s） | 消掉已知误计；注意用户明确要求"印刷元件参与计数"，只能加窄笔画/窗口判据，不能整体否决 |

### 不建议做的事（本次证据支持）

- ❌ 为了 parity 变绿去放宽 finish 合同，或回退灰度控向（C/TS 逐帧一致，红的是真实失败）。
- ❌ 在没有台架数据前全局打开反向制动：仿真里它是"全局刀锋"，普通组 2 在环岛入口会 `EXIT_LOST`。
- ❌ 把 `CORNER_ARC_SPEED_CM_S` 抬到 78 以上：仿真/历史都显示第一弯就外抛。
- ❌ 在标定完成前直接上 220/260 快速组：仿真 220 从未达到（最大目标 185），140 就开始挂。
- ❌ 用 `JUNCTION_POSE_GRAY_SPREAD` / `POSE_GRAY_TRIM` 这些遗留常量继续调"位姿否决灰度"。

---

## 4. 实车标定顺序（先消一票否决项）

1. **里程/角度三件套**（半天）：2 m 直线 ×3（正/反）校 `轮径×π/每圈计数×DISTANCE_SCALE`；
   原地各转 10 圈校 `WHEEL_TRACK_CM` 与 `ODOMETRY_HEADING_SCALE`。判据：2 m 误差 <1 cm、10 圈角度 <3°。
2. **PWM→速度曲线 + 三个时间常数**（半天）：每 20 PWM 一点测稳态 cm/s（含死区）、阶跃测 τ驱动/τ滑行/τ短刹、
   满 PWM 测最大加/减速度；用实测替换 `config.ts:95-107` 后方案 1@80 仍完赛。
3. **灰度杆几何**（1 小时）：逐对量 8 路间距、杆中心到轮轴 24 cm；回灌仿真后方案 1@80 与 3@160 仍完赛。
4. **重标起转距离**（1 小时）：Q13 与 (375,110) 用粉笔标角点，量"灰度确认→车轴起转"；
   建议先 17 cm 上车，出弯横向误差 ≤2 cm 后再试 14–15。
5. **IMU 实测**（1 小时）：静止 60 s 看零偏/噪声、手转 90° 看比例、量 I²C+任务延迟；注入仿真后再跑 1/2/3。
6. **打滑标定**（半天）：同一弯重复 10 次统计出弯横向误差均值/标准差；给仿真加等效滑移系数再跑边界。
7. **最后才动 cruise**：先用 60–80 跑通 1/2/3，再 100/120/140 逐级找实车环岛边界。

**上车分级（仿真证据）**：外框 3/7 可先上（建议 cruise 80–100）；方案 1 需完成 1–3 步且人工守环岛；
方案 2/4 按高风险；方案 5/6 当前明确不上。

---

## 5. 附：本次复现命令

```bash
# 固件构建（当前产物是 4 行调试表）
cd /Users/zhendong/Documents/PlatformIO/Projects/car_stm32 && pio run
arm-none-eabi-nm .pio/build/genericSTM32F103C8/firmware.elf | grep route_count
arm-none-eabi-objdump -t .pio/build/genericSTM32F103C8/firmware.elf | grep -E " route$| route_count$"

# 主机套件（当前 EXIT 134）
sh test/run_host_tests.sh

# 配置单一真相（当前 exit 1）
python3 test/sync_new_track_routes.py --check

# 仿真
cd /Users/zhendong/Documents/stm32car_simulator && node tests/run.mjs          # 52 PASS
node tests/firmware_parity.mjs                                                  # exit 1（方案 5）
for s in 1 2 3 4 5 6 7; do node tests/replay.mjs $s /tmp/replay-current; done

# 整圈 + 元件覆盖（当前 overall FAIL）
cd /Users/zhendong/Documents/PlatformIO/Projects/car_stm32 && \
node docs/evidence/2026-11-07-course-verify/verify_course.mjs --out /tmp/cv-current --schemes 1,2,3,4,5,6,7
```

---

## 6. 边界声明

- 全部结论来自源码阅读、主机/仿真测试、`pio run` 构建；**没有烧录、没有 SWD 读写、没有操作电机**。
- 方案 5/6 的失败机理是帧级回放 + 读码推断，实车是否同因仍需上板验证。
- 仿真敏感度实验都在 `/tmp` 副本完成，未修改两个项目的任何文件。
- 本目录只新增 4 个 md 文件（本 README + 三份子报告），`src/`、`include/`、`test/`、仿真器均未改动。
