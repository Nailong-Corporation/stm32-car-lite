# 02 仿真器 / C-TS 一致性 / 完赛成功率审计

- 审计时间：2026-11-08 20:1x–20:4x（本地，主机侧）
- 固件：`/Users/zhendong/Documents/PlatformIO/Projects/car_stm32`（HEAD `b167058`，工作树含未提交 WIP）
- 仿真器：`/Users/zhendong/Documents/stm32car_simulator`（HEAD `aa4ab70`，工作树干净）
- 边界：**只读两个项目**。`src/`、`include/`、`test/`、`package.json`、`route_table.c`、`new_track_routes.json` 一个字节都没有改；
  所有参数扰动实验都在 `/tmp/sim-pristine → /tmp/sim-run` 的项目副本上做（`rsync` 复制 + `sed`），
  审计结束后 `git status --porcelain` 与审计开始时逐行相同（固件侧仍是既有 WIP，仿真器侧为空）。
  **未烧录、未连接 ST-Link、未操作电机**；本文件是唯一写入的文件。
- 标注约定：**【实测】**=本次命令输出；**【读码】**=直接读到的代码行；**【推断】**=由实测/代码推导、未实车验证。
- 赛前须知（本报告沿用）：`GRAY_INVERT_ENABLED=0`（巡黑线）、`LOST_LINE_STOP_ENABLED=0`（路径模式仍强制有界丢线停车）、
  `POSE_NAV_ENABLED=1`、`MOTOR_REVERSE_BRAKE_ENABLED=0`、`BRAKING_REVERSE_HARDWARE_CONFIRMED=0`。

---

## 结论摘要（按对“完赛成功率”的影响排序）

1. **“七组都要跑完”的 parity 合同当前是红的，且红在方案 5**：`node tests/firmware_parity.mjs` 退出 1，
   方案 1–4 逐帧一致后，方案 5 在 `ROUTE_FAILED/failure=11`（EXIT_LOST）处被“必须 FINISHED”断言拦下。
   **但 C 与 TS 的控制器本身仍然逐帧一致**：把副本里的 finish 断言换成打印后，7 个方案全部
   “identical-input frames”，最大目标轮速误差 ≤0.043 cm/s、均值 ≤0.0016 cm/s，**失败点也一模一样**
   （方案 5 双方都停在 index 10、failure 11；方案 6 双方都停在 index 21）。所以这不是 C/TS 失配，
   是**算法+路径表在方案 5/6 上真的跑不完**。**【实测】**
2. **方案 5 的失败不在“位置 PID 纠偏权限不足”，而在“环岛入口几何 + 固定 10 cm 起转距离”**：
   把 `TURN_PIVOT_APPROACH_CM` 从 10 改回 17，方案 5@220 立刻完赛（74.56 s，29/29），
   方案 6@160 也立刻完赛（67.33 s，27/28）；把转弯圆弧速度降到 40（或枢轴 settle 降到 20）同样能救回方案 5。
   **一个常量、不碰 PID、不碰路径表**。反过来说：2026-11-08 按用户“检测到路口走 10 cm 就起转”把 17→10
   的这次改动，是当前 5/6 挂掉的直接扳机。**【实测：见 §2.6】**
3. **“仿真完赛”是一个非常窄的参数岛，不能当实车通行证**：在**当前表内速度（方案 1，80/28）**下，
   13 个物理假设单变量扰动里有 **9 个**直接把整圈从“完赛”翻成“失败”（灰度杆间距 1.1→1.0/1.2 cm、
   前伸 24→22/26 cm、轮距 14.0→14.5 cm、最大加速度 500→300、驱动时间常数 0.12→0.08、每圈计数 1064→780）。
   在环岛临界速度 130 cm/s 下，12 个单变量扰动里 **9 个**翻红。**【实测：见 §4】**
4. **表内写的“快速”速度大部分跑不到**：方案 5 表内 220 cm/s，实测最大目标 185.5、最大轮速 214；
   方案 7 表内 260 cm/s，实测最大目标只有 163.2、最大轮速 167.7。原因是“段长→制动包络→
   印刷元件/路口 CLEARING 限速（16–20 cm/s）”把长直线切碎了，**表内 cruise 不是有效速度**。
   方案 5 的失败因此发生在 ~180–214 cm/s，而不是 220。**【实测：见 §1.4】**
5. **两份“配置真相”已经分叉**：`python3 test/sync_new_track_routes.py --check` 退出 1
   （`out of sync: src/route_table.c`）。`new_track_routes.json` 里方案 1–4 是 160/28，
   而实际编译/回放的 `src/route_table.c` 是 1=80/28、2=80(第 0 行)+160/28、3=160/18、4=160/28。
   README 第 21/37 行“7 个方案逐帧一致且全部 FINISHED”、AGENTS.md 2026-11-09“1=66.42 s、3=11.32 s、
   5=65.70 s”都已经与本次实测（1=76.75 s、3=28.75 s、5=DNF）不符。**【实测】**
6. **敢不敢上实车**（详见 §5）：只有**方案 3 / 7（外框 5 步）**现在敢上；**方案 1** 有条件（先用 60–80 巡航跑一圈，
   且必须先标定灰度杆几何与轮距）；**方案 2 不敢**（与方案 6 同几何，方案 6 在 160 就挂，方案 2 只是靠“第 0 行 80 cm/s”才活下来）；
   **方案 4 按高风险对待**（160 巡航 + 与方案 1 同源的环岛/短段几何，仿真 60.94 s 只是刚好过，未做扰动实验）；
   **方案 5 / 6 明确不敢**（仿真就挂）。

---

## 1. 当前仿真 / parity 实测结果

### 1.1 本次实跑的命令与退出码

| # | 命令（工作目录） | 退出码 | 关键输出 |
|---|---|---|---|
| 1 | `cd /Users/zhendong/Documents/stm32car_simulator && node tests/run.mjs` | **0** | **52 PASS**（`grep -c '^PASS'`=52），含 `full_lap`（方案 1 在 P(-2.4,136.3) 完赛 76.7 s、27/27 元件）、`hexagon_entry`、`physics`、`startup` |
| 2 | `node tests/firmware_parity.mjs` | **1** | 方案 1–4 PASS；方案 5 `AssertionError: scheme 5 must finish, final index 10/29, state=ROUTE_FAILED, failure=11` |
| 3 | 同上（`/tmp/sim-patch` 副本，仅把 finish 断言换成打印） | 0 | 7 个方案逐帧一致；方案 5 双方 `ROUTE_FAILED`/index 10/failure 11；方案 6 双方停在 index 21；方案 7 FINISHED |
| 4 | `node docs/evidence/2026-11-07-course-verify/verify_course.mjs --out /tmp/cv-current --schemes 1,2,3,4,5,6,7` | **1** | `overall: FAIL`；逐方案时间/覆盖见 §1.2 |
| 5 | `for s in 1..7; node tests/replay.mjs $s /tmp/replay-current` | 0 | 生成 `scheme{1..7}.csv/.json`（控制周期级日志，本报告所有帧级证据都出自这里） |

> 说明：任务书里“方案 1–4 普通速度（160/28）”**与当前代码不符**（见 §1.5），本报告一律以
> `src/route_table.c` 的**实际值**为准。旧记录（AGENTS.md 2026-11-09）里的时间/覆盖也不能再用。

### 1.2 七个方案：完赛时间 / 元件覆盖 / 失败点【实测】

| 方案 | 表内 cruise/turn | 完赛 | 时间 | 末 index | 元件（轴心≤6 cm / 传感器杆） | 终点 / 失败点（state, route_index, 坐标） | 路口计数 / 恢复次数 |
|---|---|---|---|---|---|---|---|
| 1 走虚线+环岛 | 80 / 28 | ✅ | **76.75 s** | 29/29 | 24/27（杆 25） | `ROUTE_FINISHED` @ (-2.4, 136.3)，`LINE_STOP_ROUTE_COMPLETE` | 2 / 0 |
| 2 不走虚线 | 80(行0)+160 / 28 | ✅ | **65.77 s** | 27/27 | 25/27（杆 23） | `ROUTE_FINISHED` @ (-0.9, 136.5) | 2 / 0 |
| 3 外框 | 160 / 18 | ✅ | **28.75 s** | 4/4 | 14/27（杆 14） | `ROUTE_FINISHED` @ (1.0, 135.6) | 3 / 0 |
| 4 虚线不进环岛 | 160 / 28 | ✅ | **60.94 s** | 29/29 | 24/27（杆 25） | `ROUTE_FINISHED` @ (-1.3, 136.3) | 2 / 0 |
| 5 快速版1 | **220 / 64** | ❌ | 40.59 s | **10/29** | 13/27（杆 11） | **`ROUTE_FAILED` / failure=11 `EXIT_LOST`** @ **(342.6, 106.7)**；停车原因 `LINE_STOP_ROUTE`；22 次 `navigation_warning=7`（WRONG_WAY）、22 次 RECOVERING | 26 / 22 |
| 6 快速版2 | **160 / 28** | ❌ | 54.80 s | **21/27** | 20/27（杆 17） | **`LINE_STOP_LOST`** @ **(366.1, 161.6)**；路线 `ROUTE_FOLLOW`、failure=0（不是路径失败，是纯丢线停车）；`reliableAge=565 ms` | 1 / 0 |
| 7 快速版3 | **260 / 64** | ✅ | **17.93 s** | 4/4 | 14/27（杆 13） | `ROUTE_FINISHED` @ (-0.7, 135.3) | 2 / 0 |

补充（同一份 verify 报告）：
- 方案 1 的 3 个“NEAR-MISS”是 **q22 8.35 cm / q13 6.09 cm / q6 11.02 cm**（轴心距离刚超 6 cm 门限）；
  方案 2 是 **r26 33.46 cm MISS**（虚线元件，按设计豁免）+ q13 11.58 NEAR-MISS；
  方案 4 是 **r14 24.52 cm MISS**（环岛元件，按设计豁免）+ q22 8.19 / q6 9.68 NEAR-MISS。
  也就是说“完赛的 1/2/4”在 verify 自己的 27 件合同下仍是 1–3 件不达标（轴心口径），
  但**传感器杆口径**下 q6/q13/q22 是 0.2–1.8 cm 内扫过的，所以这更像“过弯切角”而不是“没经过元件”。
- 方案 3/7 的 13 件 MISS 全部是内场元件（r3/r5/r14/r19/r23/r24/r25/r26/q4/q6/q11/q13/q18），
  外框本来就不经过，符合 `expected 14`。
- 方案 5/6 的 MISS 大多是“没跑到”造成的（5 只跑到第 10 行，6 跑到第 21 行）。

### 1.3 C/TS parity 逐方案（副本去掉 finish 断言后）【实测】

| 方案 | 相同输入帧数 | 最大目标轮速误差 | 均值误差 | 阈值帧(≥6 cm/s) | C 侧最终状态 | TS 侧最终状态 |
|---|---|---|---|---|---|---|
| 1 | 15349 | 2.5680 cm/s | 0.0001 | 0 | FINISHED | FINISHED |
| 2 | 13153 | 0.0034 | 0.0001 | 0 | FINISHED | FINISHED |
| 3 | 5749 | 17.9985 | 0.0016 | 1 | FINISHED | FINISHED |
| 4 | 12187 | 0.0144 | 0.0001 | 0 | FINISHED | FINISHED |
| 5 | 8117 | 0.0430 | 0.0001 | 0 | **ROUTE_FAILED, index 10, failure 11** | **同左** |
| 6 | 10961 | 0.0022 | 0.0000 | 0 | index 21（LINE_STOPPED） | 同左 |
| 7 | 3587 | 0.0006 | 0.0000 | 0 | FINISHED | FINISHED |

> 结论：**控制器层面 C 与 TS 是 1:1 的**（FSM 事件序列、路口计数、失败原因、目标轮速全部一致，
> 里程漂移 <0.5 cm、航向漂移 <0.02 rad）。parity 的红只来自“必须七组都 FINISHED”这条合同，
> 而这条合同被方案 5/6 的真实失败打破。**不要为了让它变绿去放宽 finish 断言或回退灰度控向。**

### 1.4 表内速度 ≠ 有效速度【实测】

用当前表内参数直接回放（不扰动任何东西），统计“目标轮速最大值 / 实际轮速最大值 / 平均速度”：

| 方案 | 表内 cruise | 最大**目标**轮速 | 最大**实际**轮速 | 平均速度 | 说明 |
|---|---|---|---|---|---|
| 1 | 80 | 120.5 | 152.4 | 37.6 cm/s | 峰值来自滚动弯 `axle±diff`（70+0.9·70），不是巡航 |
| 2 | 80/160 | 160.0 | 190.5 | 42.8 | 实际超调来自 plant 时间常数 |
| 3 | 160 | 116.3 | 124.1 | 39.2 | 5 步外框，段长/弯限速先到顶 |
| 4 | 160 | 160.0 | 190.7 | 43.8 | |
| 5 | **220** | **185.5** | **214.0** | 36.3 | 220 从未达到：185 cm 段先撞制动包络 |
| 6 | 160 | 160.0 | 190.7 | 38.2 | |
| 7 | **260** | **163.2** | **167.7** | 64.1 | 370 cm 直线被印刷元件/路口 CLEARING（16–20）切碎 |

> 直接后果：**“方案 5 是 220 cm/s 的快速版”这句话不成立**，它的失败发生在 ~180–214 cm/s；
> 而方案 7 的 260 只跑到 163，17.93 s 的圈速主要来自“弯少”，不是“速度快”。

### 1.5 顺带发现的两处“记录/配置漂移”【实测】

1. `python3 test/sync_new_track_routes.py --check` → **退出 1**：`AssertionError: out of sync: .../src/route_table.c`。
   `test/new_track_routes.json` 里 1–4 都是 160/28，`src/route_table.c` 里是 1=80、2=80+160、3=160/18、4=160。
   **当前所有回放/parity 用的都是后者**；任何“按 JSON 说话”的结论都会错 2 倍速度。
2. `README.md:21`、`README.md:37` 写“7 个方案逐帧一致且全部 FINISHED”，AGENTS.md 2026-11-09 写
   “1=66.42 s / 3=11.32 s / 5=65.70 s / 7=10.46 s”。本次实测：1=76.75 s、3=28.75 s、5=DNF、7=17.93 s。
   **旧验收记录全部失效**，包括“方案 3/7 十一秒级”的印象（现在 28.75/17.93 s，慢 2.5×/1.7×）。

---

## 2. 方案 5/6/7 失败边界与根因

### 2.1 速度扫描（把所有行的 cruise 统一改成扫描值，turn 保持表内值）【实测】

| cruise | 方案 1（含环岛，80/28 基线） | 方案 2（不走虚线） | 方案 5（表内 220/64） | 方案 6（表内 160/28） | 方案 7（外框） |
|---|---|---|---|---|---|
| 60 | — | — | ❌ 0.01 s `failure=1 INVALID`（见下注） | — | — |
| 80 | ✅ 76.75 s | ✅ 68.42 s | ✅ 76.61 s | ✅ 68.42 s | ✅ 19.50 s |
| 100 | ✅ 73.57 | ✅ 66.58 | ✅ 73.30 | ✅ 66.58 | ✅ 18.16 |
| 120 | ✅ 72.66 | ❌ 51.45（环岛 idx 18） | ✅ 72.32 | ❌ 51.45（环岛 idx 18） | ✅ 17.77 |
| 130 | ✅ 73.58 | — | ✅ 73.17 | — | — |
| **135** | ❌（实测 idx 10 环岛） | — | ❌（同几何） | — | — |
| **140** | ❌ 28.01（环岛 idx 10） | ✅ 65.93 | ❌ 28.01 | ✅ 65.93 | ✅ 17.79 |
| 160 | ❌ 27.14 | ❌ 54.80（idx 21 丢线） | ❌ 27.14 | ❌ 54.80 | ✅ 17.79 |
| 180 | ❌ 32.20 | ❌ 54.37 | ❌ 32.20 | ❌ 54.37 | ✅ 17.93 |
| 200–300 | ❌ 40.59（饱和） | ❌ 54.70 | ❌ 40.59 | ❌ 54.70 | ✅ 17.93 |

**失败边界（同一几何，方案 1 与方案 5 完全同轨迹）**：
- 环岛入口（Q13 → HEXAGON 行 10）：**130 cm/s 过 / 135 cm/s 挂**，边界在 130–135 之间；
- 方案 2/6 几何（行 18 反向环岛）：120 挂环岛、**140 又过**、160 挂 idx 21 —— **非单调**，
  说明判据是“阈值+时序”而不是“越快越差”；
- 方案 7：80–300 全过，≥120 后圈速饱和在 17.8–17.9 s。

> **注（表合法性陷阱）**：cruise=60 时 `braking_plan` 要求 `entry<=cruise`
> （`src/braking_planner.c:8-9`），而滚动弯行的 entry 是 `CORNER_ARC_SPEED_CM_S=70`
> （`src/route.c:281-286`）→ plan 无效 → `ROUTE_FAILED/INVALID` 在 t=5 ms。
> 所以**任何把 cruise 降到 70 以下的“降速救车”都会直接判表非法**，必须先降
> `CORNER_ARC_SPEED_CM_S`（见 §2.2）。

### 2.2 转弯外轮速度扫描【实测】

先澄清一件事：**表内 `turn_speed` 列（28/64）对 90° 滚动弯行是无效的**。
把方案 5 的 turn 改成 28/40/64，回放结果**逐位相同**（40.59 s DNF）——因为滚动弯行
`entry_speed_limit_at()` 直接返回 `CORNER_ARC_SPEED_CM_S`（`src/route.c:281-286`），
枢轴行又被 `JUNCTION_SETTLE_SPEED_CM_S=28` 夹住（`src/route.c:286`）。真正的“转弯外轮速度”旋钮是
`CORNER_ARC_SPEED_CM_S` 和 `JUNCTION_SETTLE_SPEED_CM_S`：

| 旋钮 | 方案 5 @220 | 方案 6 @160 |
|---|---|---|
| `CORNER_ARC_SPEED_CM_S`=40 | ✅ **78.52 s 完赛** | — |
| =50 | ❌ 34.24（环岛） | ✅ **69.83 s 完赛** |
| =60 | ❌ 32.55 | ❌ 7.94（idx 4） |
| =70（现值） | ❌ 40.59 | ❌ 54.80（idx 21） |
| =80 | ❌ 30.70 | ✅ **63.50 s 完赛** |
| =90 | ❌ 3.79（idx 1） | — |
| `JUNCTION_SETTLE_SPEED_CM_S`=20 | ✅ **83.22 s 完赛** | ❌ 67.05（idx 21，y=417 冲出去） |
| =24 | ❌ 28.72 | ✅ **67.05 s 完赛** |
| =28（现值） | ❌ 40.59 | ❌ 54.80 |
| =32 | ❌ 26.82 | ❌ 54.80 |
| =36 | ❌ 9.22 | — |

> 两个方案都能被“把弯放慢”救回，但**不是单调的**（6 在 arc=60 挂、arc=80 反而过）。
> 这正是“仿真完赛 = 刀尖上跳舞”的量化证据。

### 2.3 方案 5 的首个失败动作（帧级）【实测，`/tmp/replay-current/scheme5.csv`】

时间线（ms / route_index / 状态 / 位姿 / 事件）：

```
18475 idx9  ROUTE_EXECUTING (367.2,116.3)          ← Q13 左转枢轴开始（角点 (345,110)，即提前 ~22 cm）
18975 idx9  ROUTE_BRAKING   (353.0,112.9)          ← 位姿 waypoint 已触发，但入口轮速门禁未过 → BRAKING（零目标滑行）
19015 idx9  ROUTE_EXECUTING (351.9,112.6)          ← 实际枢轴中心 ≈ x=352，落在角点（x=345）前 ~7 cm
19945 idx9  ROUTE_CLEARING  (340.3,117.4)          ← 出弯轴心 x=340.3：比 x=345 偏西 4.7 cm
20080 idx10 ROUTE_CLEARING  (339.6,119.9)          ← 进入 HEXAGON 行（环岛北进）
20205 idx10 ROUTE_FOLLOW    (339.0,121.8)
21500 idx10 ROUTE_FOLLOW    (337.6,125.8) LINE_GAP_HOLD  pose_cross=+7.3
22000 idx10 ROUTE_FOLLOW    (332.6,131.4) LINE_GAP_HOLD  pose_cross=+12.3
22250 idx10 ROUTE_FOLLOW    (329.5,132.4) LINE_TRACKING  pose_cross=+15.4  ← 超过 ROUTE_WAYPOINT_GATE_CM=12，
                                                         gray_plausible() 开始信任灰度，位置 PID 接管
22750 idx10 ROUTE_FOLLOW    (318.6,133.5) mask=56 pos=+1  ← 车被环岛“上边”导线带走，向西
23885 idx10 ROUTE_EXECUTING (287.0,153.4)          ← 环岛多边形终于“进动作”，但位置已在环外
24520…40585  EXECUTING↔RECOVERING 22 次（warning=7 WRONG_WAY），航向从 -4.4 一路转到 -14.2 rad
40585 idx10 ROUTE_FAILED    (342.6,106.7) failure=11 EXIT_LOST
```

**机制（【推断】但每一步都有帧级证据）**：
1. Q13 左转：灰度确认时轴心 x≈369（杆已在角点 345），`TURN_PIVOT_APPROACH_CM=10` 的接近段
   + 约 7 cm 制动滑行 → **实际在 x≈352 起转，即角点前 7 cm**；出弯轴心落在 x=340.3（偏西 4.7 cm）。
   把常量改回 17 时实际起转点被推到角点附近（x≈345），出弯对齐 → 环岛入口恢复正常；
2. 24 cm 前视的灰度杆因此**先看到环岛 NE 边/上边**（从 (345,165) 到 (327.5,134.7) 的斜边），
   而不是“沿 x=345 南下到 V0(345,165)”的入口走廊；
3. 位姿横偏随之涨过 `ROUTE_WAYPOINT_GATE_CM=12`（`src/line_follow.c:1189-1198` 的
   `gray_plausible()` 规则：位姿横偏 >12 cm 时不再否决灰度），位置 PID 把车拉到**环岛另一条导线**上；
4. 环岛入口是**位姿门**（`ROUTE_WAYPOINT_RING_CONFIRM_CM=6`：轴心到 V0 6 cm 内才起多边形），
   车在错导线上永远进不了 V0 → 多边形永不成立 → 车沿环岛导线兜圈 → WRONG_WAY 反复恢复 → EXIT_LOST。
   **不是“PID 纠偏权限不足”**：整段 `LINE_TRACKING` 里 PID 是在工作的（pos=±1..5 有差速输出），
   问题是**它纠的是错的那条线**。

### 2.4 方案 6 的首个失败动作（帧级）【实测，`/tmp/replay-current/scheme6.csv`】

```
54115 idx20 ROUTE_CLEARING (379.5,124.3) h=3.00  lt=0.0  rt=40.0  lv=130  rv=37   ← 行 20 右转出弯：
                                                    轴心已在 x=379.5（目标线 x=375，偏东 4.5 cm），
                                                    左轮残速 130 cm/s（目标 0/40，plant 0.12 s 时间常数跟不上）
54140 idx21 ROUTE_FOLLOW   (379.6,126.4) mask=0x60 pos=+4  lt=16.7 rt=44.4        ← 行 21（x375 南下）开始，已在导线外侧
54180 idx21 ROUTE_CANDIDATE(379.4,129.5) mask=0x86 pos=+1.5                       ← 印刷电阻 R12(375,151) 造成多区域候选
54195 idx21 ROUTE_CLEARING (379.1,130.6) mask=0xC3 pos=0
54225 idx21 ROUTE_FOLLOW   (378.6,132.6) mask=0x30 pos=+2
54245 idx21 ROUTE_CANDIDATE(378.2,133.9) mask=0x0D pos=-2 两区域                  ← 只剩外侧通道看到线
54255 idx21 ROUTE_FOLLOW   (378.0,134.5) mask=0x07 pos=-5 → LINE_GAP_HOLD
54805 idx21 LINE_STOPPED   (366.1,161.6) LINE_STOP_LOST（reliableAge=565 ms）
```

**机制**：行 20 的右转在 160 巡航下**出弯横向误差 4.5 cm + 残速 130 cm/s**，
车骑到 x=379.5（8 路杆半跨 3.85 cm 之外）；随后 R12 的空心电阻图形制造 2 区域候选，
`pose_bounded_loss`（2000 ms / 30 cm，`control_config.h:60-61`）在 30 cm 处到期 → 纯丢线停车。
**同一条链在 140 cm/s 下不触发、160 触发**，说明它是“转弯出口误差 vs 前视几何”的阈值问题。

### 2.5 根因判定（对 5 类候选逐项）【实测 + 读码】

| 候选根因 | 判定 | 证据 |
|---|---|---|
| 位置 PID 纠偏权限不足（AGENTS.md 的现有结论） | **不成立（至少不是主因）** | ① 只把 `TURN_PIVOT_APPROACH_CM` 10→17，方案 5@220、方案 6@160 都完赛，PID 参数一个没动；② 失败段 `LINE_TRACKING` 里 PID 有正常差速输出（pos=±1..5）；③ 方案 5@130 用同一 PID 能过环岛 |
| **环岛入口几何** | **主因之一** | §2.3：出弯偏西 4.7 cm → 24 cm 前视先压到环岛 NE 边；入口是 6 cm 位姿门，错线永远进不去 |
| **制动距离 / 起转时序** | **主因之一（直接扳机）** | `TURN_PIVOT_APPROACH_CM=10` 是**固定距离**，不含制动滑行；帧级：确认在 x=369、起转在 x=352（多滑了 7 cm），于是起转点落在角点前 7 cm、出弯偏西 4.7 cm；改回 17（实际 ≈24 cm）立刻好 |
| 计数误判 | **次因/放大器** | 方案 5 在环岛里 `junctions_seen` 涨到 26、CANDIDATE/CLEARING 反复 22 次；方案 6 的 R12 图形造出候选。但它们是“跑错线”的后果，不是首因 |
| 时序 | **参与** | 非单调（120 挂、140 过、160 挂；arc 60 挂、80 过）说明 5 ms 环 + 阈值判据让结果对 1–2 cm/1–2 cm/s 极敏感 |

### 2.6 单变量复位实验（把“扳机”拧回去）【实测】

| 实验 | 方案 5@220 | 方案 6@160 | 方案 1@80 | 方案 2@80 | 方案 7@260 |
|---|---|---|---|---|---|
| 基线（现值 10 cm） | ❌ 40.59 | ❌ 54.80 | ✅ 76.75 | ✅ 65.77 | ✅ 17.93 |
| `TURN_PIVOT_APPROACH_CM`=17 | ✅ **74.56** | ✅ **67.33** | ✅ 77.94 | ✅ 70.09 | ✅ 17.93 |
| =20 | ✅ 76.28 | — | — | — | — |
| =12/14/15/16 | ❌ 27.7/41.6/32.6/33.7 | — | — | — | — |
| `CORNER_ARC_SPEED_CM_S`=40 | ✅ 78.52 | — | — | — | — |
| `JUNCTION_SETTLE_SPEED_CM_S`=20 | ✅ 83.22 | — | — | — | — |
| plant 增益 500→350 cm/s（PWM→速度与前馈同步重标，“实车比仿真慢 30%”） | ✅ **71.11** | — | — | — | — |
| 17 cm + 轮距 14.5 + 驱动 τ0.18（组合） | ❌ 32.88（环岛） | ✅ 68.61 | ❌ 34.80（环岛） | — | — |

**读法**：
- 17 cm 是**最便宜的解**（一行常量、不碰路径表、不碰 PID），但它让方案 1 慢 1.2 s、方案 2 慢 4.3 s；
- 但它**不鲁棒**：17 cm 再叠加“轮距 14.5 + 驱动 τ0.18”又挂回环岛 → 说明 17 cm 只是把工作点从
  “刀尖外”挪到“刀尖上”，不是根治；
- **plant 增益 350 也能救 220** —— 这条最重要：它意味着“实车实际比仿真慢”反而更安全，
  “实车比仿真快/更跟手”才会把仿真里勉强通过的方案推下去。这直接决定 §5 的上车建议。

---

## 3. C/TS 不一致清单（含影响判断）

> 方法：① `include/motion_config.h` ↔ `src/sim/config.ts` 全常量逐项比对（脚本解析 60 个同名常量，
> **数值差异 0 个**；C 侧独有 49 个全是硬件/构建开关，TS 侧独有 27 个全是 plant/仿真专用）；
> ② `line_follow.c`(1207 行) ↔ `line_follow.ts`(1141 行)、`route.c`(1205) ↔ `route.ts`(2038)、
> `gray_sensor.c`/`speed_control.c`/`pid.c`/`braking_planner.c`/`odometry.c` 逐函数对照；
> ③ 数值字面量集合比对（`route.c` vs `route.ts` 只差 5 个/9 个，且都是宏/写法差异）；
> ④ `npm run parity` 的 7 方案逐帧锁步（§1.3）作为最终裁决。

| # | 位置（C / TS） | 差异 | 影响行为？ | 影响判断 |
|---|---|---|---|---|
| 1 | `line_follow.c:493` / `line_follow.ts:414-500`（START 分支） | C 在 START 时清 `base=0`、`turn_yaw_rate_rad_s=0`、`abnormal=false`、`component_cross_latched=false`、`exit_anchor_valid=false`、`stop_snapshot`、`turn_trace/navigation_trace`；TS 只清 `startup_elapsed_s`，**不清 `base`/`turn_yaw_rate`/`abnormal`/`component_cross_latched`** | **是（仅二次启动）** | 第一次 START 两者完全一致（parity 覆盖）。停车后再次 START：C 从 0 重新爬坡（`next_base` 用 `f->base` 作初值），TS 从上次 `base` 继续 → 重跑时 TS 起步更快/更冲。回放与测试都是单次 START，**没有任何回归覆盖**。 |
| 2 | `line_follow.c:54`（`start_allowed`→`locked()`）、`line_follow.c:157` / `line_follow.ts:243-266`（`stop()`）、`line_follow.ts:414-421` | C 有 `locked()`：`FAULT/ENCODER/IMU/TILT` 锁存后 START 一律 `REJECTED_FAULT`，且 `stop()` 不覆盖已锁存原因；TS 的 `stop()` 无条件覆盖 `stop_reason`，START 只检查 `stable`，**没有故障锁存** | **是（故障后重启）** | 仿真里不会触发这些故障，所以 parity 绿。但“上电/运行故障后按 START 有没有反应”这条实车 2026-11-08 现场 bug 的语义，仿真器**完全没有覆盖**。 |
| 3 | `line_follow.c:454-458` / `line_follow.ts:414-500` | C 在 START 前检查 `f->route.valid`，无效则 `LINE_STOP_ROUTE + REJECTED_ROUTE` 并返回；TS 无此检查（靠 `route.start()` 置 `ROUTE_FAILED/INVALID`，同帧再走 `FAILED` 分支停车） | 否（仅诊断） | 两者最终都不动电机；差别只在 `start_result` 与“是否先进 TRACKING 一帧”。TS 甚至没有 `start_result` 字段。 |
| 4 | `line_follow.c:655-700` / `line_follow.ts:583-670` | C 的制动加速度估计（`braking_accel_cm_s2` 一阶滤波）+ `braking_decide()` + `navigation_warning=BRAKE_DISTANCE` 是**无条件**执行的；TS 把整块（含滤波与 `braking_required_cm_s2`）包在 `if (BRAKING_REVERSE_HARDWARE_CONFIRMED && MOTOR_REVERSE_BRAKE_ENABLED)` 里 | **是（仅诊断/告警）** | 默认开关 0 时：TS 永远不算 `braking_required_cm_s2`、永远不发 `ROUTE_FAILURE_BRAKE_DISTANCE` 告警；目标轮速不受影响（两边都用 `plan.allowed_speed`）→ parity 绿。**一旦打开反向制动，两边才重新对齐**，但 TS 的 `observed_decel` 语义在开关关时是 0。 |
| 5 | `line_follow.c:655` / `line_follow.ts:583` | C 的整段距离包络有 `TURN_APPROACH_SLOWDOWN_ENABLED` 编译门；TS 无门（恒开） | 否（当前=1） | 若哪天把 C 侧开关置 0，TS 仍会规划制动 → 直接失配。属于“编译开关没进 TS”的隐患。 |
| 6 | `line_follow.c:1080-1090` / `line_follow.ts:1085-1092` | GAP_HOLD 末端：C 条件 `state==CLEARING && line_exit_confirmed && action!=STRAIGHT`，阻尼用 `JUNCTION_YAW_DAMPING`；TS 条件多一个 `|| arc_just_exited`，阻尼用 `CORNER_ARC_EXIT_DAMPING` | 低（边界） | 两个阻尼常量数值相同（2.5），`arc_just_exited && state==FOLLOW` 在 pose 模式下会先被直行分支截走，实际几乎不可达（HEXAGON 行/legacy 构建才可能）。仍应统一，避免以后改常量时分叉。 |
| 7 | `line_follow.c:311-318, 442-450` / `line_follow.ts:407-418` | C 有 `valid_count` 与 `single_line_count` 两个计数器，但**两者用同一个判据** `route_is_narrow_line(obs)`；TS 只有一个 `valid_count`（`stable`） | 否 | 2026-11-08 为“启动门禁不认平行双线”新增的 `single_line_count` 实际上是**冗余字段**（`route_is_narrow_line` 已经排除了 `region_count!=1`，平行双线 region_count=2 → 两个计数器都会清零）。行为等价，但文档/注释会误导（AGENTS.md 把它当成独立门禁）。 |
| 8 | 全局（无对应文件） | TS **不建模**：MPU6050 初始化/零偏/失效降级、俯仰保护、DWT 5 ms 计时保护、IWDG、`start_result` 拒绝码、STBY 待机语义、电机死区/左右增益（C 侧 `MOTOR_LEFT_GAIN=1`、死区 0）、按键去抖 | **是（整类故障）** | 这些正是 2026-11-08 现场“按 START 没反应”的根因所在的路径；仿真器 100% 通过也**不可能**发现它们。仿真器只能证明“控制律在理想传感/执行下能跑完”。 |
| 9 | `config.ts:97-107`、`physics.ts:42-59,80,197-198` | TS 独有 plant 假设：`MOTOR_RESPONSE_TAU_S=0.120`、`MOTOR_COAST_TAU_S=0.350`、`MOTOR_BRAKE_TAU_S=0.080`、`MOTOR_MAX_ACCEL/DECEL=500`、`MOTOR_REVERSE_BRAKE_DECEL=900`、PWM→空载速度 500 cm/s、8 路间距 1.1 cm、无噪声/无打滑 | **是（§4 的主题）** | 固件没有对应常量（都是“待实测”估值）。这些值一变，完赛结论就变（§4）。 |
| 10 | `src/route_table.c` ↔ `test/new_track_routes.json` | 生成器 `--check` 失败：1–4 的 cruise 在 JSON 是 160、表里是 80/160/160/160；3 的 turn 在 JSON 是 28、表里是 18 | **是（速度/圈速全错）** | 这不是 C/TS 失配，而是“配置单一真相”失配：谁按 JSON 估算圈速都会错 2 倍。 |

**没有发现的不一致（值得写下来，避免重复怀疑）**：
`gray_sensor.c` ↔ `gray_sensor.ts` 的多数滤波/区域/平行双线/连续性选择逐行一致；
`speed_control.c` ↔ `speed_control.ts` 的堵转/反向确认/前馈/抗饱和一致；
`pid.c` ↔ `pid.ts` 的微分低通、条件积分、限幅一致；
`braking_planner.c` ↔ `braking_planner.ts` 的 `entry<=cruise`、`distance_exhausted`、jerk 斜坡一致；
`odometry.c` ↔ `odometry.ts` 的 16 位模差、-32768 拒绝、`sinc` 积分、探头速度 `hypot(ds,L·dθ)` 一致；
`route.c` ↔ `route.ts` 的 `corner_arc_row`/`junction_shape`/`separated_sides`/`accept_target`/
`complete_clear`/`hexagon_update`/`corner_arc_update` 数值字面量集合只差写法（`1e-4` vs `0.0001` 等）。

---

## 4. 仿真-实车差距：敏感度排序与标定建议

### 4.1 单变量扰动实验（全部在 `/tmp/sim-run` 副本上做，项目未改）【实测】

被扰动的量都是“一旦与实车不符就会让仿真结论失效”的物理假设。基线 = 当前表内速度。

**基线 A：方案 1 @80（当前表内速度，唯一“普通速度”方案）**

| 扰动（相对现值） | 结果 | 判读 |
|---|---|---|
| 基线 | ✅ 76.75 s | — |
| 灰度杆间距 1.1→**1.0 cm** | ❌ 20.02 s（idx 4） | **一票否决级** |
| 灰度杆间距 1.1→**1.2 cm** | ❌ 17.02 s（idx 4） | **一票否决级** |
| 前伸 24→**22 cm** | ❌ 45.05 s（idx 10 环岛） | **一票否决级** |
| 前伸 24→**26 cm** | ❌ 37.11 s（idx 10） | **一票否决级** |
| 轮距 14.0→**14.5 cm** | ❌ 17.07 s（idx 4） | **一票否决级**（3.6% 就翻） |
| 最大加速度 500→**300** | ❌ 17.57 s（idx 4） | 一票否决级 |
| 驱动时间常数 0.12→**0.08** | ❌ 20.11 s（idx 4） | 一票否决级 |
| 每圈计数 1064→**780**（任务书旧值） | ❌ 16.86 s（idx 4） | 标定错 = 全错（cm/count 变 1.36×） |
| 最大减速度 500→**800** | ❌ 43.80 s（idx 14） | 一票否决级 |
| 驱动时间常数 0.12→**0.18** | ✅ 76.44 s | 容忍 |
| 滑行时间常数 0.35→**0.50** | ✅ 76.25 s | 容忍 |
| 最大减速度 500→**300** | ✅ 74.31 s | 容忍 |
| plant 增益 500→**400 cm/s** | ✅ 75.83 s | 容忍 |

**基线 B：方案 1 @130（环岛临界速度）**：13 行里只有 4 行仍过（基线 + 最大加速度 300 + plant 400 +
杆间距 1.2 三个扰动），其余 9 行全翻红 → **临界点附近几乎没有裕度**。

**基线 C：方案 5 @220（当前 DNF）**：`TURN_PIVOT_APPROACH=17`、`arc=40`、`settle=20`、`plant=350`
都能把它救成完赛；`pose_gate=8/20`、`gray_never_trusts_offpose`、`arc=50/60/80`、`pivot=12..16` 都救不回来。
→ 说明**救它的不是“灰度/位姿权重”，而是“转弯几何 + 速度”**。

### 4.2 敏感度排序（“假设不符 → 仿真完赛失效”的概率×幅度）

| 排名 | 假设（现值） | 来源 | 不符的后果 | 依据 |
|---|---|---|---|---|
| **1** | **8 路灰度杆几何**：间距 1.1 cm（半跨 3.85 cm）、前伸 24 cm | `physics.ts:80`（间距，纯假设）；`motion_config.h:159`（24 cm，用户量过） | 路口触发点前后移 0.3–2 cm → 环岛/短段直接挂；**这是全系统最敏感的几何**。另有一处**未对齐的现场线索**【推断】：2026-11-08 现场 `entry_cm=95.42`（该行角点 100 cm）意味着实车“确认点→角点”只有 ~4.6 cm，而仿真假设“杆到角点即确认、轴心在角点后 24 cm”；两者差 ~20 cm，会直接改变起转点，**必须实测复核** | §4.1：±0.1 cm / ±2 cm 即翻红 |
| **2** | **编码器里程标定**：轮径 4.8、1064 counts/rev、`ODOMETRY_DISTANCE_SCALE=1.0`、航向比例 0.641 | `motion_config.h:136-153`（1064 为 ST-Link 实测，4.8 为用户给）；0.641 是**目测修正** | cm/count 差 1.36× → 表内 105 cm 实际 77 cm，全表失配；0.641 偏差直接污染位姿横偏 | §4.1 counts 780 → 16.9 s 挂 |
| **3** | **电机响应/惯性**：τ驱动 0.12 / 滑行 0.35 / 短刹 0.08 s、accel 500、decel 500 cm/s² | `config.ts:97-107`，注释明写 “Bench calibration pending” | 转弯出口横向误差与残速直接由它决定（方案 6 的 4.5 cm/130 cm/s 就是 τ 的产物） | §4.1 τ0.08/accel300/decel800 全翻红 |
| **4** | **PWM→速度增益**：满 PWM = 500 cm/s 线性、无死区 | `config.ts:95`、`physics.ts:197-198` | 实车若更慢（350–400）→ 仿真里的“快方案”在实车上变慢，反而**更安全**（§2.6：plant 350 救回 220）；实车若更快/更跟手 → 仿真勉强过的方案会挂 | §4.1 plant 400 容忍；§2.6 plant 350 救 5 |
| **5** | **轮距 14.0 cm** | `motion_config.h:154`（用户量） | 3.6% 误差就翻红（因为枢轴/圆弧的差速→角速度换算全用它，且 `ODOMETRY_HEADING_SCALE` 是配着 14.0 目测的） | §4.1 14.5 → 17.1 s 挂 |
| **6** | **转弯控制常量**：`CORNER_ARC_SPEED_CM_S=70`、`TURN_PIVOT_APPROACH_CM=10`、`JUNCTION_SETTLE_SPEED_CM_S=28` | `motion_config.h:306/319/374`，注释“未标定/待实车标定” | 不是物理假设，但**当前 5/6 的失败就是它**：10→17 或 70→40 都能救；实车起转点与仿真差 7 cm 的概率很高 | §2.6 |
| **7** | **印刷元件尺寸/位置**（按图样 55% 缩放） | `map_data.ts` + AGENTS 2026-11-06 记录 | 图形遮线宽度变 → 假路口计数（方案 6 的 R12、方案 1 的 R3 已出现）；实车元件比仿真大 20% 就可能多计/少计 | §2.4 R12 候选；AGENTS 记录的 R3 多计 1 次 |
| **8** | **IMU 质量**：仿真用**完美航向**（`physics.ts:174` 直接把真值喂给控制器），无噪声/零偏/2 ms I²C 延迟 | 无对应 | 位姿导航全靠它：噪声 → `turn_yaw_rate_rad_s` 抖动 → `STRAIGHT_YAW_DAMPING=1.2`/`JUNCTION_YAW_DAMPING=2.5` 注入差速噪声；延迟 → 出弯过冲加大 | 读码；未量化（需要实车 IMU 数据才能注入） |
| **9** | **地面摩擦/打滑**：仿真**完全没有**轮胎侧滑/纵滑模型（`physics.ts:231-239` 是纯差速运动学） | 无对应 | 实车枢轴必打滑 → 转弯出口横向误差比仿真更大 → **正好是方案 5/6 的失败机理被放大**；仿真“130 过”在实车上可能 100 就挂 | 读码 + §2.3/§2.4 机理 |
| **10** | 电池电压/温漂/电机个体差异 | 无对应 | 长时间比赛后段速度下降 → 等价于 plant 增益下降（偏安全）但转角一致性变差 | 推断 |

### 4.3 建议的实车标定顺序（按“先消掉一票否决项”）

1. **里程/角度三件套**（半天）：直线 2 m ×3 次（正/反）→ 校 `轮径 × π / 每圈计数 × DISTANCE_SCALE`；
   原地各转 10 圈量实际角度 → 校 `WHEEL_TRACK_CM` 与 `ODOMETRY_HEADING_SCALE=0.641`。
   **判据**：2 m 误差 <1 cm；10 圈角度误差 <3°。**这一步不做，后面全是玄学。**
2. **PWM→稳态速度曲线 + 三个时间常数**（半天）：每 20 PWM 一点测稳态 cm/s（含死区）、
   阶跃测 τ驱动/τ滑行/τ短刹、满 PWM 测最大加速度/减速度。
   **判据**：用实测值替换 `config.ts:95-107` 后，`physics.test.ts` 的“START 后 1 s 走 46.8 cm”这类
   plant 不变量重跑仍自洽；且方案 1@80 在仿真里仍完赛（若不，说明参数或路径表有一方错了）。
3. **灰度杆几何**（1 小时）：8 路间距逐对量（含最外两路半跨）、杆中心到轮轴 24 cm 复核。
   **判据**：把实测间距/前伸代进副本，方案 1@80 与方案 3@160 仍完赛；否则先别动车，先解释差异。
4. **重标起转距离 `TURN_PIVOT_APPROACH_CM`**（1 小时）：在 Q13 与 (375,110) 两个弯上用粉笔标角点，
   量“灰度确认 → 车轴起转”的实际距离，并把出弯横向误差压到 ≤2 cm。
   **建议先用 17 cm 上车**（仿真证明 17 能同时救 5/6），确认实车不“起转偏迟”后再往 14–15 试；
   **不要**在没重标前直接用 10 cm 上快速组。
5. **IMU 实测**（1 小时）：静止 60 s 看零偏/噪声、手转 90° 看比例、量 I²C+任务延迟。
   把噪声/延迟注入仿真副本（`physics.ts` 里给 heading 加一阶延迟 + 高斯噪声）后再跑一遍 1/2/3，
   看结论是否翻转。
6. **打滑标定**（半天）：同一弯重复 10 次，统计出弯横向误差的均值/标准差；
   在仿真里把“枢轴/圆弧的轮速→位姿”加一个等效滑移系数，再跑一遍 §2 的边界。
7. **最后才动 cruise**：先用 60–80 跑通 1/2/3，再逐级 100/120/140 找实车环岛边界；
   **不要**直接上 220（仿真里 220 从未达到，且 140 就挂）。

---

## 5. 对完赛成功率的结论（哪些方案现在敢上实车）

前提：**仿真通过 ≠ 实车能跑**（§4 的 9/13 单变量扰动一票否决项都还没标定）。下面按“仿真证据 + 实车风险”分级。

### 5.1 敢上（仿真稳、几何简单、失败模式可解释）

- **方案 3（外框 160/18，5 步，28.75 s，14/27 元件）**：无环岛、无短段、无虚线，4 个 90° 弯 + 1 个 STOP；
  拐点少，理论上对 §4 的扰动最不敏感（**未做逐项扰动实验，建议上车前补做**）。**建议实车第一组就跑它**，但把 cruise 先降到 80–100 验证。
- **方案 7（外框 260/64，5 步，17.93 s，14/27）**：仿真 80–300 全过，是**唯一对速度不敏感**的方案；
  但注意它的 260 实际只跑到 163（§1.4），所以“17.93 s”不代表实车能 10 s；
  且它的 64 turn 列对 90° 弯行**不生效**（§2.2：滚动弯行入口直接取 70，只有末行 STOP 的门限还用它），实车别按 64 期待。

### 5.2 有条件敢上（必须先做完 §4.3 的 1–3 步）

- **方案 1（走虚线+环岛，80/28，76.75 s，24/27 轴心 / 25/27 杆）**：仿真完赛且环岛走通，
  但它是“刀尖上的完赛”——杆间距 ±0.1 cm、前伸 ±2 cm、轮距 +0.5 cm、accel 500→300 任意一条不符就挂。
  **条件**：① 里程/轮距标定完成；② 灰度杆几何实测并回灌仿真仍完赛；③ 实车先用 60–80 巡航、只跑 1 圈、
  人工守在环岛入口。**不满足就别上环岛。**
- **方案 2 / 4（160/28，65.77 / 60.94 s）**：仿真过，但**方案 2 的通过依赖“第 0 行 80 cm/s”这一个细节**
  ——把所有行统一到 160（= 方案 6）就在 idx 21 挂（§2.1）。方案 4 是方案 1 的路线把环岛行改成 STRAIGHT（160/28），虽然仿真 60.94 s 完赛，
  但它同样在 160 的高风险区（与方案 1@160 同源）。**条件**：先按方案 1 的流程跑通，再把速度从 80 逐级抬到 120–140，
  在实车上重新找“idx 21 那个弯”的边界；**不要直接按 160 上**。

### 5.3 明确不敢上（仿真就挂）

- **方案 5（220/64）**：仿真 40.59 s `ROUTE_FAILED/EXIT_LOST` @ (342.6,106.7)，环岛入口几何崩。
  只有在 `TURN_PIVOT_APPROACH=17` 或 `CORNER_ARC_SPEED=40` 或 `SETTLE=20` 或“实车比仿真慢 30%”时才完赛，
  而且 17 cm 叠加其他误差又挂。**当前配置直接上 = 大概率在 Q13 出弯丢线/兜圈。**
- **方案 6（160/28）**：仿真 54.80 s `LINE_STOP_LOST` @ (366.1,161.6)，(375,110) 右转出弯偏东 4.5 cm
  + 残速 130 cm/s + R12 图形候选 → 30 cm 有界丢线到期。**它与方案 2 同几何，只是第 0 行速度不同**，
  所以“方案 2 能跑”不能推出“方案 6 能跑”。**先修 17 cm/转弯速度，再谈上车。**

### 5.4 一句话给决策者

> 现在能拿上赛道的只有**外框（3/7）**；**方案 1** 要等“轮距+灰度杆几何+起转距离”三项标定完；
> **5/6 不是调 PID 能救的**，是“环岛入口 + 固定 10 cm 起转”在高速度下几何不够用，
> 最便宜的修法是把 `TURN_PIVOT_APPROACH_CM` 回到 17（仿真验证：5 完赛 74.56 s、6 完赛 67.33 s、
> 1/2/3/7 仍完赛），代价是方案 1 慢 1.2 s、方案 2 慢 4.3 s。
> **在实车把 1–4 跑通之前，不要为了 parity 全绿去放宽 finish 合同、也不要回退灰度控向。**

---

## 附录 A：复现命令（全部只读，输出落在 /tmp）

```bash
# 1) 仿真器自带套件（52 PASS）
cd /Users/zhendong/Documents/stm32car_simulator && node tests/run.mjs

# 2) C/TS 锁步（当前红在方案 5 的 finish 断言；1-4 PASS）
cd /Users/zhendong/Documents/stm32car_simulator && node tests/firmware_parity.mjs

# 3) 单方案回放（生成控制周期级 CSV/JSON）
cd /Users/zhendong/Documents/stm32car_simulator
for s in 1 2 3 4 5 6 7; do node tests/replay.mjs $s /tmp/replay-current; done

# 4) 整圈 + 27 元件覆盖（退出 1 = overall FAIL）
cd /Users/zhendong/Documents/PlatformIO/Projects/car_stm32
node docs/evidence/2026-11-07-course-verify/verify_course.mjs \
  --out /tmp/cv-current --schemes 1,2,3,4,5,6,7

# 5) 配置单一真相检查（当前退出 1：out of sync）
cd /Users/zhendong/Documents/PlatformIO/Projects/car_stm32
python3 test/sync_new_track_routes.py --check

# 6) 速度/转弯/物理扰动扫描（脚本在 /tmp，只读项目；参数改在 /tmp/sim-run 副本）
#    /tmp/sweep.mjs    : {"scheme":5,"cruise":220}
#    /tmp/perturb.sh   : <label> <file> <sed-expr> <scheme> <cruise>
#    例：/tmp/perturb.sh "s5@220 pivot17" src/sim/config.ts \
#          's/TURN_PIVOT_APPROACH_CM = 10.0/TURN_PIVOT_APPROACH_CM = 17.0/' 5 220
```

## 附录 B：本次数据文件（均在 /tmp，可复跑）

| 文件 | 内容 |
|---|---|
| `/tmp/run.mjs.log` | 52 PASS 全量输出 |
| `/tmp/parity.log` | 官方 parity（退出 1，方案 5 断言） |
| `/tmp/replay-current/scheme{1..7}.csv/.json` | 逐周期状态、位姿、mask、目标/实测轮速、失败原因 |
| `/tmp/cv-current/report.txt` | verify_course 逐方案时间/覆盖/失败点/最后 20 周期 |
| `/tmp/sweep-s5-cruise.txt`、`/tmp/sweep-other.txt` | cruise 扫描原始 JSON |
| `/tmp/perturb-80.txt`、`/tmp/perturb-130.txt`、`/tmp/perturb-220.txt`、`/tmp/perturb-turn.txt`、`/tmp/perturb-pivot.txt`、`/tmp/perturb-s3.txt` | 物理/转弯扰动矩阵原始输出 |
| `/tmp/sim-pristine/`、`/tmp/sim-run/`、`/tmp/sim-patch/` | 项目副本（pristine / 扰动运行 / 去掉 finish 断言的 parity） |

## 附录 C：本报告没有做的事（边界声明）

- 没有烧录、没有 ST-Link 读写、没有操作电机；所有“实车会怎样”都是**【推断】**。
- 没有改 `src/`、`include/`、`test/`、`route_table.c`、`new_track_routes.json`；没有改仿真器任何文件。
- 没有量化 IMU 噪声/延迟与轮胎打滑对结果的影响（仿真器里没有这两个模型，需要实车数据后才能注入）；
  §4.2 的第 8/9 项是读码 + 机理推断，不是实测。
- `verify_course` 的“元件覆盖”是**轴心距离 ≤6 cm** 的几何判据，不是真实 8 路灰度读数；
  传感器杆口径（杆中心轨迹）已在报告里并列给出，但两者都不是“实车记分”的等价物。
