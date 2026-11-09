# P0-3：安全减速度 a_safe 的实测与接线（操作手册）

- 日期：2026-11-08
- 目标：把 `BRAKING_SAFE_DECEL_CM_S2`（当前 250，未实测）改成**实车真实可达的减速度**，
  让"弯前减速包络"按物理能力规划，而不是按估值。
- 边界：本手册只做测量与参数写回；不改变控制结构。测量需要实车，未在本次会话执行。
- 关联：`docs/analysis/2026-11-08-stability/README.md` P0-3 / P1-1。

---

## 0. 为什么不是"调参"，而是"量一个物理量"

`BRAKING_SAFE_DECEL_CM_S2` 被三处共用：

1. `braking_plan()`：`allowed_speed = sqrt(entry² + 2·a·remaining)` —— 决定**什么时候开始减速**；
2. `braking_decide()`：判断"规划需要的减速度是否超过可用减速度"（反向制动解锁条件）；
3. `line_follow.c` 位姿模式的弯前窗口 `v²/(2a)` —— 决定**多早开始为弯道降速**。

它是**整车在当前制动方式下真正能达到的减速度**，不是电机或轮胎的标称值。当前代码里
`BRAKING_SAFE_DECEL_CM_S2=250` 是估值（`motion_config.h:392`），而 2026-11-07 现场 RAM 快照的
`braking_accel_cm_s2≈-95.8`（同文件 `:327-331` 注释）。相差 2.6 倍，
直接后果是：按 250 规划 → 实际刹不住 → 到角点仍有 100+ cm/s → `entry_speed_ready()` 不过
→ `ROUTE_BRAKING` 只有 24 cm/2000 ms → `ROUTE_FAILURE_ENTRY_SPEED`。

> 注：当前固件所有"刹车"实际都是**滑行**——`ROUTE_BRAKING` 把目标置 0，速度环把 PWM 压到 0，
> TB6612 进入 stop（输出高阻），没有短路制动、没有反向 PWM。所以这里量到的 a，
> 本质是"滑行 + 车轮/传动阻力"能给出的减速度（现场 ~96）。要更大，必须上 P1-1 的主动制动。

---

## 1. 量什么、量几次

- 量 **减速度** a（cm/s²），不是"刹车距离"本身；`a = v²/(2d)`（从 v 滑到 0 测 d），
  或直接读控制器算好的滤波值 `braking_accel_cm_s2`。
- 至少 **3 次**，每次不同起点位置；取 **|a| 最小的一次**（最保守）。
- 两种速度各测一组：**80 cm/s**（当前表内普通速度）与 **160 cm/s**（下一阶段目标速度）。
  减速度随速度略升（粘性/风阻），用低速那组做 `a_safe` 更保守。

---

## 2. 方法 A（推荐）：读本轮最负实测减速度（需烧录本次诊断构建）

本次已在固件里加了两个**只读诊断字段**（不改任何控制逻辑，`pio run` 已 SUCCESS，
Flash 51484 B / RAM 10900 B）：

- `g_diagnostics.braking_accel_cm_s2`：当前滤波减速度（负值 = 在减速）；
- `g_diagnostics.braking_accel_min_cm_s2`：**本轮 START 以来，速度包络真正在限速时**观测到的
  最负减速度；每次 START 清零。记录条件：`plan.allowed_speed < 路段cruise - 0.5` 且车速 >20 cm/s
  （`src/line_follow.c` 制动块内），避免把直道匀速的噪声记进来。

步骤：

1. `pio run` 后烧录（本次改动只增加诊断字段；控制行为与上板版本一致）。
2. 车放赛道，START，跑方案 1 或方案 3（当前表内速度即可）。让它自然过几个弯。
3. 停车后（STOP 或跑完）用 SWD 读：

   ```bash
   # 终端 1（前台，勿用 nohup 留孤儿；见 tools/free_dap.sh）
   openocd -f interface/cmsis-dap.cfg -f target/stm32f1x.cfg -c "adapter speed 1000"
   # 终端 2
   arm-none-eabi-gdb -q -x docs/evidence/2026-11-08-braking-calibration/read-brake.gdb \
       .pio/build/genericSTM32F103C8/firmware.elf
   ```

4. 记录 `braking_accel_min_cm_s2`，重复 3 次。

判读：该值应明显负于 -50；如果接近 0，说明包络从未真正限速（表内 cruise 太低或段太短），
改用方法 B。

---

## 3. 方法 B（不用改代码，作下界与交叉验证）

1. 找一段 ≥1.5 m 的直线（可用方案 3 外框长边），让车在直线上稳态行驶：
   `|left_speed - right_speed| < 2 cm/s` 且 `distance_cm` 已前进 >60 cm。
2. 按下 STOP。停车帧的 `stop_snapshot`（`include/line_follow.h`）里已有：
   - `stop_snapshot.distance_cm`：开始滑行时的里程；
   - `stop_snapshot.left_speed_cm_s` / `right_speed_cm_s`：滑行初速度。
3. 等 2 s 轮子完全停，再读 `g_diagnostics.distance_cm`（STOPPED 状态下里程仍在累计）。
4. 计算：

   ```
   v = (left_speed + right_speed) / 2
   d = distance_final - stop_snapshot.distance_cm
   a = v^2 / (2d)
   ```

5. 同样做 3 次。

注意：
- 必须在**直线**上做，转弯中按 STOP 会带入侧向刮擦，偏大；
- 不要刚 START 就按（速度未稳态，约 1 s 后）；
- STOP 走 STBY 低 = 纯滑行，所以 B 得到的是**摩擦下界**，正常应略小于 A；
- 电池用比赛电压；最后再用"跑了 5 分钟后的电压"复测一次，看衰减。

---

## 3.5 只有方案 0（4 行调试表）时怎么测

用户当前手上只有方案 0 的赛道。方案 0（`src/route_table.c` 的 `ROUTE_SCHEME_SELECT == 0` 块）：

| 行 | 动作 | cruise | 表内长度 | 备注 |
|---|---|---|---|---|
| 0 | CUSTOM_TURN +90° | 80 | 230 cm | 长直道，可测滑行 |
| 1 | CUSTOM_TURN +90° | 80 | 70 cm | 短段 |
| 2 | RIGHT（+90°） | 80 | 220 cm | 长直道，可测滑行 |
| 3 | STOP | 50 | 100 cm | 无限循环时按 LEFT 通过 |

全部 `corner_arc_enabled=false` → **方案 0 上不会出现滚弯**，所以：

- ✅ 能在方案 0 上测：**a_safe**（方法 A/B）、枢轴入口门禁（80 cm/s 刹到 28）、START/STOP。
- ❌ 不能在方案 0 上测：滚弯轴速上限（`v_arc ≤ sqrt(14.9a)`）——那需要真赛道，
  或临时给方案 0 的 90° 行打开 `corner_arc_enabled` 再重烧。

### 方法 B（推荐先做，不需要新固件）

1. START，等车跑上第 0 行（230 cm）或第 2 行（220 cm）的**中段**（`distance_cm` 在 80–150 cm 之间），
   确认 `|left_speed − right_speed| < 2 cm/s`（稳态 80）。
2. 按 STOP，读 `stop_snapshot.distance_cm`、`stop_snapshot.left/right_speed_cm_s`。
3. 等 2 s 轮子停稳，读 `g_diagnostics.distance_cm`。
4. `a = v² / (2d)`；重复 3 次。

**80 cm/s 的 d→a 对照（`a = 3200/d`）**，测完直接查表：

| 滑行距离 d | a (cm/s²) | 判读 |
|---|---|---|
| 33 cm | 96 | 滑行极限（与现场 -95.8 一致） |
| 27 cm | 120 | |
| 21 cm | 150 | |
| 16 cm | 200 | |
| 13 cm | 250 | 与当前假设一致 |
| 11 cm | 300 | 说明有电制动成分，需查明 |

> 在方案 0 上还会看到一个现象：80 cm/s 巡航时，按 250 规划的减速窗口只有 11 cm，
> 实际需要 33 cm → 到角点仍有 ~55 cm/s → `entry_speed_ready`(28) 不过 → 进 `ROUTE_BRAKING`
> 滑行 24 cm 再枢轴。**如果 STOP/记录里看到"弯前停车再起转"，正是 a_safe 高估的现场证据。**

### 方法 A（烧本次诊断构建后，作交叉验证）

1. `pio run` 后烧录（当前构建已含方案 0 表 + 2 个诊断字段）。
2. 跑 1 圈（`ROUTE_REPEAT_COUNT=0` 会一直循环），按 STOP。
3. 读 `g_diagnostics.braking_accel_min_cm_s2`，重复 3 次。

注意两个上限/偏差：
- 记录值 = min(规划 250, 实车能力)，所以**读数不会超过 -250**；要测 300+ 必须换更高规划值或主动制动。
- 80 ms 滤波滞后会让读数比真值小 15–20%，所以**以方法 B 为准，方法 A 只作交叉**。

### 想在方案 0 上测 160 cm/s（可选）

把方案 0 第 0、2 行的 `80` 改成 `160`（`src/route_table.c` 的 `ROUTE_SCHEME_SELECT == 0` 块内），
`pio run` + 烧录，重复方法 B。160 的对照（`a = 12800/d`）：

| d | 133 cm | 107 cm | 85 cm | 64 cm | 51 cm | 43 cm |
|---|---|---|---|---|---|---|
| a | 96 | 120 | 150 | 200 | 250 | 300 |

测完把 cruise 改回 80。注意 160 时滑行距离 133 cm，230 cm 直道仍够用。

---

## 4. 取值与写回

```
a_safe = 0.8 × min(|a_A|, |a_B|)     # 两次测量取小，再打 8 折
```

写回点（三处必须同时改，否则 C/TS 失配）：

| 位置 | 改成 |
|---|---|
| `include/motion_config.h:392` `BRAKING_SAFE_DECEL_CM_S2` | 实测值 |
| `include/motion_config.h:329-331` `CORNER_ENTRY_DECEL_CM_S2` | **删掉**（当前从未被引用，是"注释说用 100、代码用 250"的死常量）；若要保留保守意图，直接让它等于 `BRAKING_SAFE_DECEL_CM_S2` |
| 仿真 `src/sim/config.ts:196` `BRAKING_SAFE_DECEL_CM_S2` | 同值 |
| 仿真 `src/sim/config.ts:101` `MOTOR_MAX_DECEL_CM_S2`（plant） | **实测值**（不是 500）；否则仿真会继续假装刹得住 |

改完：

```bash
cd /Users/zhendong/Documents/PlatformIO/Projects/car_stm32 && pio run
cd /Users/zhendong/Documents/stm32car_simulator && node tests/run.mjs && node tests/replay.mjs 3 /tmp/brake-check
node /Users/zhendong/Documents/PlatformIO/Projects/car_stm32/docs/evidence/2026-11-07-course-verify/verify_course.mjs --schemes 1,3 --out /tmp/cv-brake
```

---

## 5. 关键：a_safe 同时决定"滚弯能不能成立"

滚弯（`CORNER_ARC_*`，R=13 cm、轴速 70 cm/s）要求**内轮**从 `v` 降到 `v − v·track/(2R)`
（= 70 → 32.3）。速度环把内轮目标一降，PWM 立刻到 0，轮子只剩"物理减速度"可用，
因此内轮完成这个速度差所需距离约为：

```
d_slew = v · Δv / a = v² · (track/(2R)) / a        # track=14, R=13 → 0.538·v²/a
```

要求这段距离 ≲ 8 cm（弯道半径 13 cm 的弧长 20.4 cm，内轮必须在半弧内跟上），
得到**滚弯轴速上限**：

```
v_arc ≤ sqrt(8·a / 0.538) ≈ sqrt(14.9·a)
```

| 实测 a (cm/s²) | 允许的最大滚弯轴速 (cm/s) |
|---|---|
| 96（现场滑行估值） | **≈ 38** |
| 150 | ≈ 47 |
| 250（当前假设） | ≈ 61 |
| **330** | **70（当前值）** |
| 500（仿真 plant） | ≈ 86 |

即：**如果实测就是 ~96，当前 70 cm/s 的滚弯在物理上不成立**，无论怎么调 PID。
这也解释了 `docs/analysis/2026-11-08-stability/02-sim-parity.md` 的结论：仿真之所以能让
"5 号快速版"勉强跑，是因为 plant 用了 500 的减速度。

### 在仿真副本上的验证（本次实测，未改项目文件）

把仿真 plant 减速度与 a_safe 同时改成实测值后：

| 配置 | 方案 1 | 方案 3 | 方案 5（220/64） |
|---|---|---|---|
| 现状 500 / 250，arc 70 | 76.75 s 完赛 | 28.75 s 完赛 | DNF（idx10 EXIT_LOST） |
| **96 / 77，arc 70** | ❌ 第一弯外抛 8 cm | 30.5 s 完赛 | DNF |
| **96 / 77，arc 40** | ✅ 80.3 s 完赛 | 30.5 s 完赛 | DNF（idx13 丢线） |
| 300 / 250，arc 70（≈短路制动） | ❌ idx4 | 28.3 s 完赛 | ✅ 69.0 s 完赛 |

读法：
- 只要 a 落在 ~96，就必须把 `CORNER_ARC_SPEED_CM_S` 降到 ~40 才能跑完普通组（代价：方案 1 慢 3.5 s）；
- 想保留 70 甚至跑 220，必须把 a 提到 ≥330（→ 短路制动/反向制动，P1-1），
  这也是"快速版"的唯一物理出路；
- 单纯改 `a_safe` 而不改弧速，会让"计划更保守"但"滚弯本身仍不成立"。

---

## 6. 实车验证判据（改完上板后）

1. 入弯不再出现 `stop_snapshot.route_failure = ROUTE_FAILURE_ENTRY_SPEED`；
2. 弯前 `stop_snapshot.braking_required_cm_s2` 与 `braking_accel_cm_s2` 同量级（不再出现
   required 远大于实测）；
3. `navigation_warning` 不再频繁 `ROUTE_FAILURE_BRAKE_DISTANCE`；
4. 出弯横向误差 ≤2 cm（用 `turn_exit[*].handoff_turn_rad` 与 `pose_cross_cm` 复核）；
5. 圈速：普通组允许变慢（arc 40 时方案 1 约 80 s），但**完赛率**优先。

---

## 7. 风险与后续

- 0.8 系数是经验余量；若实车仍偶发入弯超速，降到 0.7。
- 电池电压、胎面磨损、地面材质都会改变 a；比赛前用同一块电池复测。
- 左右轮差异：`braking_accel_cm_s2` 用两轮较大速度算，若一侧明显更慢，取 `max` 更保守。
- **下一步（P1-1）**：在 `ROUTE_BRAKING`/STOP 用 TB6612 短路制动（`motor.c:48-56`
  `motor_short_brake()` 现零调用），并把"内轮减速"也切成短路制动；台架先测：
  同一速度下"滑行 vs 短路制动"的停车距离、电流、温升。目标 a ≥300，
  这样 `a_safe` 可以回到 ~240、`CORNER_ARC_SPEED` 可保留 70，快速版才有意义。

---

## 8. 写回结果（2026-11-08 已落地）

按 §6.6 实测（9/9 有效）同步了主工程与仿真器：

| 位置 | 原值 | 新值 | 依据 |
|---|---|---|---|
| `include/motion_config.h` `VEHICLE_MAX_SPEED_CM_S` | 500 | **190** | 断驱点 `pwm/v≈1.33`，外推满 PWM≈190 cm/s |
| 同上 `SPEED_FEEDFORWARD` | 255/500=0.51 | **255/190≈1.34** | 与实测 1.33 一致；旧值使目标 160 卡在 140 |
| 同上 `BRAKING_SAFE_DECEL_CM_S2` | 250 | **115** | 0.8×min(144.45) |
| 同上 `CORNER_ARC_SPEED_CM_S` | 70 | **45** | `v_arc≤sqrt(14.9a)≈46`；仿真 45/50/55 完赛、40 卡边界、60 丢线 |
| 同上 `CORNER_ENTRY_DECEL_CM_S2` | 100（未引用） | **删除** | 死常量，注释与实际不符 |
| 仿真 `src/sim/config.ts` 同名常量 | 500/250/70 | **190/115/45** | 与固件逐项一致 |
| 仿真 plant `MOTOR_MAX_DECEL_CM_S2` | 500 | **150** | 实车滑行 a≈144–168 |

验证：
- `pio run` SUCCESS（Flash 51484 B / RAM 10900 B）。
- 仿真器 `node tests/run.mjs` **52 PASS**；`firmware_parity.mjs` 七组全 PASS（含此前失败的 5/6）。
- 七组回放全部 `ROUTE_FINISHED`：1=81.0 s、2=74.8 s、3=31.3 s、4=67.0 s、5=78.9 s、6=74.0 s、7=20.2 s
  （比旧 plant 慢，但这是"按实车能力"的圈速；5/6 之前 DNF，现在靠包络自限反而完赛）。
- 仿真器 `dist/` 已重建。

边界与后续：
- 本次测量是在旧前馈 0.51 下做的（车只能到 141 cm/s）。**改用 1.34 后速度环能真正到 160**，
  应满电复测一次 120/160 档，确认 `a` 与 `pwm/v` 是否仍一致，再定表内 cruise。
- 满 PWM≈190 cm/s 时 **220/260 的快速组物理不可达**；仿真里它们靠距离包络自限到 ~180 仍完赛，
  但表内标称速度不应再写成 220/260。
- 主机套件仍被既有 `test_motor_hal` 夹具阻断；`total_distance` 在 HEAD 基线同样失败
  （2026-11-08 `TRACKING_SPEED_LEAD_CM_S` 夹具未喂计数），与本轮常量无关。
