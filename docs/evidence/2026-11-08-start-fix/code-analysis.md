# 黑线现场 START 被拒/不动：源码门禁链路分析（task-2）

- 作者：fw-analyst（只读源码/主机测试；未改 `src/`、`include/`、`test/`；未接触硬件）
- 日期：2026-11-08
- 写入范围：`docs/evidence/2026-11-08-start-fix/code-analysis.md`（+ 同目录 `mask_matrix_check.c`、`mask-matrix.txt`、`host-tests.log`）
- 现场快照：task-1（hw-prober）本次 **ST-Link 未在本机 USB 枚举，没拿到任何 RAM/GPIO**（见同目录 `decoded.txt`）。
  因此本文全部结论是“源码可复现的机制 + 现场一次读取即可判型的判据”，**不是**现场根因已确证。

## 0. 结论摘要

1. START 是否被灰度拒绝，只取决于**请求那一帧的 `GrayObservation`**：
   `start_allowed()` 要求 `stable && route_is_narrow_line(obs)`，即 `kind==GRAY_VALID && region_count==1 && 1<=white_count<=6`
   （`src/line_follow.c:52-63`、`src/route.c:38-42`）。黑线模式（`GRAY_INVERT_ENABLED=0`）下 `line_mask==raw_mask`。
2. 单个连续 1～6 路区域一定能启动（含单路、6 路宽线）；**7 路/8 路连续、0 路、两区及以上都不能启动**。
   按传感器跨度 7.7 cm / 7 个间距 1.1 cm 折算，**黑线横向覆盖 ≳6.6 cm 就进入 7 路必拒区**，≳7.7 cm 为 8 路全拒；
   6.6 cm 附近的线会因一路噪声在“接受/拒绝”之间抖动 —— 如果现场是“有时能起、有时不能”，指向这条边界。
3. 存在一处**最近引入的真不一致**（`bee1744`，2026-11-07 23:09）：`valid_count` 的确认判据改成了
   `route_is_narrow_line || gray_is_parallel_pair`，但 `start_allowed` 仍只用 `route_is_narrow_line`。
   后果：**平行双线现场可以把 `valid_count` 数到 3，却仍返回 `REJECTED_LINE`**（诊断值会自相矛盾）。
   这不是“放宽门禁”能修的问题，方向应是让两个计数/判据语义一致（下文 A1/A2）。
4. “车压在整条黑线上”本身属于设计上的歧义（7～8 路无横向依据），正确做法是**摆位/材料/极性**修正（B 类），
   不应提高 `SENSOR_MAX_REGION_WIDTH`。全黑 8 路在对称中心时位置恒为 0，放宽只会造成“无线也能启动”的等价退化。
5. 现有主机套件当前是**红的**，且恰好把 START 门禁测试挡住了：
   `test_pose_node_authorization` 与未提交的 `src/route.c` WIP 不符（首脚本即 abort）；
   `test_configured_start` 的反馈符号断言仍按 2026-10-29 的旧极性写，2026-11-09 极性翻转后必然失败（本轮单独复现 exit=134）。
   这两条都**不是** START 门禁本身失败，但让“门禁回归”长期不再被执行。

## 1. 配置核实（与任务给定一致）

| 项 | 位置 | 当前值 | 对 START 的影响 |
| --- | --- | --- | --- |
| `GRAY_INVERT_ENABLED` | `include/control_config.h:6-11` | **0** 巡黑线 | `line[i]=raw[i]`，1=黑=目标线；`line_mask` 就是 8 路里读到黑的位 |
| `SENSOR_FILTER_SAMPLES` | `include/control_config.h:37` | 3 | 逐路 3 帧多数滤波（`src/gray_sensor.c:111-119`） |
| `SENSOR_MAX_REGION_WIDTH` | `include/control_config.h:38-43` | **6**（`ENCODER_CONTROL_ENABLED=1` 分支） | 任一连续区域 >6 路 → `GRAY_AMBIGUOUS`（`src/gray_sensor.c:60-72`） |
| `LINE_CONFIRM_SAMPLES` | `include/control_config.h:58` | 3 | `stable` 需连续 3 个控制周期（15 ms） |
| `ENCODER_CONTROL_ENABLED` | `include/motion_config.h:10-15` | 1 | 走编码器分支；选 6 路宽度上限 |
| `PRESET_ROUTE_ENABLED` | `include/motion_config.h:22-30` | 1 | 接受后还要过 `route.valid` 门禁（`src/line_follow.c:445-450`） |
| `MPU6050_ENABLED` | `include/motion_config.h:36-44` | 1 | 初始化失败**不拦 START**，仅降级编码器航向 |
| `ODOMETRY_CALIBRATION_CONFIRMED` | `include/motion_config.h:127` | 1 | `odometry.ready=1`，标定门禁通过 |
| 编码器符号 | `include/motion_config.h:155-156` | LEFT=-1 / RIGHT=+1（2026-11-09 两轮同时翻） | 只影响反馈符号，不影响 START |
| 路线表 | `src/route_table.c:15` `ROUTE_SCHEME_SELECT=2` | 27 行、末行 STOP、cruise 160/turn 28 | `route_init` 判为合法（`src/route.c:130-162`） |

## 2. START 链路（一帧内会发生什么）

```
PB10 按键 → button_press() 20 ms 消抖 (src/main.c:71-91)
        → start_pending=true（一次按下只产生一次请求，src/main.c:177-185）
5 ms 控制周期：
  read_raw() (src/main.c:63-69)  →  bit0..5=PA0..PA5, bit6/7=PB0/PB1
  gray_sensor_update() (src/gray_sensor.c:102-135)
      极性转换 → 3 帧多数滤波 → gray_classify()
  line_follow_update_heading() (src/line_follow.c:381-1186)
     ① 输入合法性：dt∈(0,15 ms]、kind 合法、VALID 时 |position|<=7        (394-401)
     ② odometry.ready（标定门禁）                                        (406-412)
     ③ odometry_update（计数跳变/量程 → 编码器锁存）                      (422-431)
     ④ valid_count/stable 与 start_allowed                               (438-444)
     ⑤ route.valid（路表门禁）                                            (445-450)
     ⑥ 接受：route_start()、清快照、state=TRACKING
  start_pending=false（不排队、按住不补，src/main.c:242）
```

各拒绝结果的唯一来源：

| `start_result` | 触发条件 | 代码 |
| --- | --- | --- |
| `REJECTED_FAULT` | `stop_reason ∈ {FAULT, ENCODER, IMU, TILT}`（锁存类）或本帧输入/计数异常 | `line_follow.c:54-56`、`33-37`、`394-401`、`429-431` |
| `REJECTED_CALIBRATION` | `odometry.ready==0`（生产头文件为 1，只有改标定/换构建才会命中） | `line_follow.c:406-411` |
| `REJECTED_LINE` | `!stable`（`valid_count<3`）**或** `!route_is_narrow_line(obs)` | `line_follow.c:58-60` |
| `REJECTED_ROUTE` | `route.valid==0`（首行即非法/末行非 STOP/表值越界） | `line_follow.c:445-450`、`route.c:130-162` |
| `ALREADY_RUNNING` | 已在 TRACKING/GAP_HOLD 时又请求 | `line_follow.c:394` |
| `NONE` + 一直 IDLE | 请求帧没到（按键/时基/外部 `g_control_request` 没写） | `src/main.c:177-185`、`216-231` |

关键点：**START 是单帧、一次性判定**。请求在按下后的第一个 5 ms 周期被消费，失败不入队；
“按住不放 / 稍后再压线”都不会补启动（`src/main.c:242`，历史 README 已复现）。

## 3. mask → 分类 → valid_count → start_allowed 推导矩阵

分类与门禁由**真实固件源码**跑出（`mask_matrix_check.c` 链接 `src/gray_sensor.c`、`src/route.c`、`src/route_table.c`），
原始输出见 `mask-matrix.txt`。`have_previous=false`（IDLE 下 `line_follow_have_recent_position()` 为 false，
`line_follow.c:177-180`），因此两区不会被连续性选区“救回”。

| line_mask（=raw，GRAY_INVERT=0） | 现场含义（黑线在 8 路杆上的形状） | kind | region_count | white_count | position | valid_count 能否到 3 | start_allowed 结论 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| `0x18` S3+S4 | 居中黑线约 2 cm（正常启动姿势） | VALID | 1 | 2 | 0.00 | 能（第 3 帧） | **接受** |
| `0x38` S3..S5 | 略偏右 3 路（约 3 cm 覆盖） | VALID | 1 | 3 | +1.00 | 能 | **接受**（车会向右纠） |
| `0x3c` S2..S5 | 居中 4 路（约 4 cm 覆盖） | VALID | 1 | 4 | 0.00 | 能 | **接受** |
| `0x3f` S0..S5 | 极宽（6 路 ≈6.6 cm） | VALID | 1 | 6 | -2.00 | 能 | **接受**（宽度上限边界）；但 `gray_is_component_pattern=1`，FOLLOW 会按“印刷图形”保持航向、不跑位置 PID（见 I9） |
| `0x3e` S1..S5 / `0xfc` S2..S7 | 5～6 路偏置宽线 | VALID | 1 | 5/6 | -1 / +2 | 能 | **接受**；同样 `component_pattern=1`（I9） |
| `0x0c` S2+S3 | 偏左 2 路 | VALID | 1 | 2 | -2.00 | 能 | **接受** |
| `0x10` / `0x01` / `0x80` | 只压到单路 | VALID | 1 | 1 | +1 / -7 / +7 | 能 | **接受**（单路也算窄线；`FLOOR_SEAM_FILTER_ENABLED=0`） |
| `0x7f` S0..S6 | 7 路连续（约 6.6～7.7 cm 覆盖） | **AMBIGUOUS** | 1 | 7 | 0.00 | **不能**（置 0） | **REJECTED_LINE**（超宽，`gray_sensor.c:62,71-72`） |
| `0xff` 全部 8 路 | 整条/整片黑（车压满排、黑底、极性不符） | **AMBIGUOUS** | 1 | 8 | 0.00 | **不能** | **REJECTED_LINE**（超宽 + 无横向依据） |
| `0x00` 全 0 | 探头下没有黑（线在轴下/探头条之前/横向偏出 ±3.85 cm/虚线间隙/白图形） | **NONE** | 0 | 0 | — | **不能** | **REJECTED_LINE** |
| `0x28` S3+S5 | 中间被白点/白隙断开（虚线缝隙、脏污、图形打断） | **AMBIGUOUS** | 2 | 2 | 0.00（选区未生效） | **不能** | **REJECTED_LINE** |
| `0x23` S0+S1+S5 | 两区（=2026-10-30 现场录到的形态） | **VALID**（平行对） | 2 | 3 | -1.50 | **能到 3** | **REJECTED_LINE** ← **I1 签名**（当时那版还没有 `gray_is_parallel_pair`，见 §4/注） |
| `0x99` 三个孤立点 | 三区噪声/图形碎片 | **AMBIGUOUS** | 3 | 4 | 0.00 | 不能 | **REJECTED_LINE** |
| `0x21` S0+S5 / `0x24` S2+S5 / `0x81` S0+S7 / `0x42` S1+S6 / `0xc1` S0+S6+S7 | **平行双线**（两区、中心两路全空、左右组各 ≤2 路） | **VALID** | 2 | 2～3 | -2 / 0 / 0 | **能到 3**（`gray_is_parallel_pair` 也计入 narrow） | **REJECTED_LINE** ← **不一致点 I1** |
| `0xc3` S0+S1+S6+S7 | 平行双线（更宽的两片） | **VALID** | 2 | 4 | 0.00 | **能到 3** | **REJECTED_LINE** ← I1 |
| 任意 mask + 已锁存故障 | 上轮 STALL/REVERSE/IMU/TILT/FAULT | — | — | — | — | 无关 | **REJECTED_FAULT** |
| 任意 mask + 路表非法 | 表被改坏/末行非 STOP/超速值 | — | — | — | — | 无关 | **REJECTED_ROUTE** |
| 任意 mask + 标定未确认 | `ODOMETRY_CALIBRATION_CONFIRMED=0` 的构建 | — | — | — | — | 无关 | **REJECTED_CALIBRATION** |

补充（同一 checker 输出）：

- **滤波没有“上电暖机延迟”**：稳态输入第一帧 `line_mask` 就等于 mask（count=1 时 `votes>count/2` 即成立，`gray_sensor.c:113-119`；
  checker 稳定 0xff 第 1～5 帧均为 `line_mask=0xff`）。
- **mask 变化需要连续 2 帧（≈10 ms）** 才能透过 3 帧多数滤波：checker 的 `0x00 → 0x18` 变化里，第 2 帧仍输出 `0x00`，
  第 3 帧才输出 `0x18`。再叠加 `LINE_CONFIRM_SAMPLES=3`，**从 mask 变到“可启动”最少要 4 个控制周期（约 20 ms）**；
  在这之前按 START 会按旧 mask（0x00）判定而拒绝。
- **注：2026-10-30 现场录到的 `0x23` 在当时是普通“多区域歧义”**——平行对判据是 `bee1744`（2026-11-07 23:09）才引入的
  （`git log -S gray_is_parallel_pair` 只命中该提交）。**同一 mask 在现在的固件里会变成 I1 签名（`valid_count` 到 3 但仍被拒）**，
  所以历史现场不能直接拿来证明 I1；I1 需要本次新现场的证据。
- **两区“连续性选区”对控制是死路径**：`have_previous=true` 时 `0x28` 会变成 `kind=VALID, region_count=2, position=-1`
  （`gray_sensor.c:74-95`），但上层 `narrow` 要求 `region_count==1`，所以仍进 `LINE_GAP_HOLD`，
  也不会 +`valid_count`；`selected_mask` 只被诊断打印（`src/main.c:265`）。这是第二处“层间语义不一致”（I3）。

## 4. 链路中的不一致点（按现场价值排序）

**I1（最近引入、真 bug）：确认判据与启动判据不同源。**
`bee1744`（2026-11-07 23:09）把两处 `bool narrow` 改成 `route_is_narrow_line(obs) || gray_is_parallel_pair(obs)`
（`src/line_follow.c:312`、`438`），但 `start_allowed()` 保持 `!stable || !route_is_narrow_line(f->observation)`（`52-63`）。
后果：平行双线能把 `valid_count` 数到 3（`stable=true`），却在 `start_allowed` 判 `REJECTED_LINE`，
诊断上出现“`valid_line_samples==3` + `REJECTED_LINE` + `region_count==2`”的自相矛盾组合。
同一分叉也存在于 `open_loop_update`（`312-317`）。

**I2：`SENSOR_MAX_REGION_WIDTH=6` 对黑线全压的硬结论。**
`include/control_config.h:40` 注释即写明“7～8 路按超宽歧义”；编码器模式下 7/8 路连续 **必然** `AMBIGUOUS`，
而 `route_is_narrow_line` 要求 `white_count<=6` 且 `region_count==1`。所以“车压住整条黑线”在现场**必然被拒**，
且这是有意设计（8 路无横向依据，位置对称恒为 0）。不是 bug。

**I3：`gray_classify` 的两区选区与导航层 `region_count==1` 要求冲突**（见上，I2 补充）。
不影响 START 结论（`0x28` 无论如何不 +valid_count），但会让“传感器层已选出一条线”的诊断误导人。

**I4：`gray_is_component_pattern()`（`include/gray_sensor.h:33-41`）与元件穿越窗口是按“图形=目标色”写的。**
白线模式（`GRAY_INVERT=1`）下印刷元件是白笔画=目标色，所以要“保持航向直行穿过”。
黑线模式（`GRAY_INVERT=0`）下若实物图形仍是白笔画，它们变成**背景/断线**：同一片赛道上
“图形=额外目标色”这个前提整体反转。这直接决定 START 现场属于“图形打断成两区”还是“图形=两区黑块”：
两种极性下同一物理图形的 mask 是互补的。**切换极性时元件/路口模型的有效性必须重新核对**。

**I5：单帧、一次性、不入队**（`src/main.c:242`）。“按键时机”本身就能造成“压着线却启不动”：
先按 START 再摆车 / 按住不放 / 摆车后不足约 20 ms（2 帧滤波 + 3 帧确认）就按，都会在请求帧看到旧 mask 或 0x00 而被拒，
且不会补启动。这是历史现场（2026-10-30）已复现过的机制。

**I6：`valid_count` 是“滚动计数”，不是“请求帧快照”。**
`g_diagnostics.valid_line_samples` 每帧覆盖（`src/main.c:271`），`start_line_mask` 只在请求帧写（`218-219`）。
所以现场读到的 `valid_line_samples=3` 不能证明请求帧时就是 3；要判 I1 必须再加一个请求帧快照字段（见修复 C）。

**I7：拒绝 START 不产生 `stop_snapshot`**（`line_follow_stop` 才写，`line_follow.c:105-171`），
IDLE 下拒绝后无快照可回溯；可用的现场证据只有 `start_result`、`start_raw_mask`、`start_line_mask`、
`start_request_count`、`button_press_count`、`state`、`control_count`（`include/main.h:10-16`）。

**I8：运动/标定/IMU 门禁是否会拦 START**
- IMU 初始化失败：**不拦**（`src/main.c:140-143` 只记录，随后降级编码器；`line_follow.c:413-419`）。
- 标定：`ODOMETRY_CALIBRATION_CONFIRMED=1` 时 `odometry.ready=1`，**不拦**；只有改成 0 才 `REJECTED_CALIBRATION`。
- 路表：scheme 2 合法，**不拦**；表被改坏或末行非 STOP 才 `REJECTED_ROUTE`。
- 会拦的是**已锁存故障**（`LINE_STOP_FAULT/ENCODER/IMU/TILT`，`line_follow.c:33-37`）：
  上轮堵转/反向确认/俯仰锁存之后，必须**复位或（俯仰）放平后重新按键**才能再接受；IMU 降级本身不锁。
  本轮 2026-11-09 的编码器符号翻转（LEFT=-1/RIGHT=+1）也只影响反馈方向，不拦 START。

**I9（START 接受与 FOLLOW 判据冲突）：5～6 路单区被 START 当成窄线，却被 FOLLOW 当成印刷元件。**
`gray_is_component_pattern()`（`include/gray_sensor.h:33-41`）把“单区、5～7 路、同时触及 S0..S2 与 S5..S7 组”判为元件图形；
`0x3f/0x3e/0xfc` 正是这种 mask。START 门禁按 `route_is_narrow_line`（只看 `region_count==1 && white_count<=6`）**接受**，
但进入 FOLLOW 后 `component_cross_latched` 被置位（`line_follow.c:491-503`、`1015-1041`），位置 PID 被冻结、按航向直行。
现场表现为“能启动、但完全不巡线/被带偏”，与 `0x18` 的正常启动行为不同。这也是 H6 的一类来源。

## 5. “黑线上最可能的现场”假设排名（含确认/排除证据）

现场没有快照（ST-Link 不可达），所以下面每一条都以“**一次只读读取哪几个字段就能定案**”给出判据。
建议顺序：先定“START 有没有被收到/被谁拒绝”（`start_result`），再用 `start_line_mask` 分型。

| # | 假设 | 机制（源码） | 必须看到的现场值（确认条件） | 排除条件 |
| --- | --- | --- | --- | --- |
| H1 | **目标线根本没落在 24 cm 前探头上**（车压在线，探头在轴前 24 cm，跨过线头/横向偏出 ±3.85 cm/中间有白隙） | `gray_classify` 统计不到目标位 → `white_count=0`、`region_count=0`、`kind=GRAY_NONE`；`route_is_narrow_line` false | `start_result=REJECTED_LINE` + `start_line_mask=0x00`（或极少数边缘一位）+ `state=IDLE`；挪车 1–2 cm 后同一动作能启动 | 若请求帧 mask 是 0x18/0x3c 等窄线且 `valid_count≥3`，则 H1 不成立 |
| H2 | **两区/图形打断**（虚线缝隙、印刷元件/电池极板、十字/双线在探头下） | 普通两区在 IDLE 无连续历史 → `GRAY_AMBIGUOUS`；外组各≤2 路且中心空的**平行双线**反而判 `GRAY_VALID` → 命中 I1（`valid_count` 到 3 仍被拒） | `start_line_mask` 有 2 个分离区域（如 `0x28`/`0x23`/`0x81`/`0xc3`/`0x99`）；`start_result=REJECTED_LINE`；若 `valid_line_samples≥3` 且 `region_count==2` 则是 **I1 真 bug 签名** | 单区 mask → H2 不成立；把车沿线上挪 5–10 cm（离开图形/跨过虚线缝）能启动 → 支持 H2 |
| H3 | **超宽/极性或材料不符**：7 路以上连续，或背景也读“1”（深蓝/深色底在 `GRAY_INVERT=0` 下变成目标） | `widths[i] > SENSOR_MAX_REGION_WIDTH` → `AMBIGUOUS`（`gray_sensor.c:60-72`） | `start_line_mask` 的 `white_count ∈ {7,8}`（如 `0x7f`/`0xfe`/`0xff`）；或 mask 恰好是“线位的补集”（线所在位=0、其余位=1，如 `0xe7`/`0xc7`/`0xc3`）→ 极性选错；`region_count==1`、`position=0` | 若 mask 是 1～6 路单区 → H3 排除；把 `GRAY_INVERT` 改回 1（或换浅色底/窄胶带）后能启动 → 支持 H3 |
| H4 | **已锁存故障**（上轮堵转/反向确认/俯仰） | `locked(stop_reason)` → `REJECTED_FAULT`（`line_follow.c:54-56`） | `start_result=REJECTED_FAULT`；`stop_reason ∈ {FAULT,ENCODER,IMU,TILT}`；`speed.fault`、`pitch_stop_latched`、`stop_snapshot.reason` 至少一项非 0；`control_count` 仍在增长 | `stop_reason=NONE` → 排除 |
| H5 | **按键/请求没到**（PB10 接线、按了 NRST、初始化前按、`g_control_request` 未写） | `start_result` 保持 `NONE`，无 stop 快照 | `button_press_count` / `start_request_count` 不增长；`start_result=NONE`；`state=IDLE`；`sample_ms` 距上次变化很长 | 两个计数任一增长 → 请求已到，转 H1–H4 |
| H6 | **START 其实被接受、随即在 400 ms/8 cm 内丢线停车**（“动一下就停/不动”的另一类） | `gray_loss_expired`（`line_follow.c:513-519`）；`LOST_LINE_STOP_ENABLED=0` 但 `PRESET_ROUTE_ENABLED=1` 仍会停 | `start_result=ACCEPTED` + `stop_reason=LINE_STOP_LOST` + `stop_snapshot.valid`，且首帧 mask 合格、随后变 0x00/歧义 | `start_result` 仍是 REJECTED_* → 排除 |

**最可能的两个**（按机制与摆位概率）：**H1**（车在线上但 24 cm 前探头不在线上——这也是历史上“压着线却看不到线”最常被误判为软件 bug 的形态）与 **H3**（极性/材料或超宽，尤其 `GRAY_INVERT=0` 与深色底不匹配时请求帧必然 7～8 路）。
**H2 + I1** 的价值最高：一旦看到“`valid_line_samples≥3` + `REJECTED_LINE` + 两区”，就能同时证明真 bug，需要一并修复。

### 5.1 按题目要求的三种现场归类（源码上的必然结论）

- **只压 1～2 路（`0x18`/`0x0c`/`0x10`/`0x01`/`0x80`）**：源码上**必然接受**（同一 mask 持续 ≥3 帧即 `ACCEPTED`，边缘位置 ±7 也一样）。
  所以“确实只压 1～2 路却启不动”只能来自 (i) 请求帧还没切到该 mask（按键早于摆车 / 多数滤波 2 帧延迟，I5）、
  (ii) 已锁存故障、路表非法、标定未确认（I8）、(iii) 请求没到（H5）。**这一类可以用来快速排除“灰度门禁”**。
- **整排全黑（≥7 路、`0x7f`/`0xfe`/`0xff`）**：源码上**必然 `REJECTED_LINE`**（`SENSOR_MAX_REGION_WIDTH=6`，I2）。
  这是设计选择（8 路没有横向符号、位置恒 0），属于 **B 类配置/预期问题**：应改摆位（把 24 cm 前探头放到单条线上）、改材料/极性，
  或按实测线宽重标传感器几何；**不应放宽门禁**。
- **电阻/电池极板等图形（两片黑）**：若恰好构成平行对（`0x23`/`0x21`/`0x24`/`0x81`/`0xc3` 等）→ `valid_count` 能到 3 但**仍被拒**，
  这正是 **I1 真 bug**；若是普通两区（`0x28`/`0x99` 等）→ 普通多区域歧义，`REJECTED_LINE`。图形把线“打断成两区”与“图形自己成为两片黑”
  在两种极性下是互补的（I4），判型时必须先确认板上极性。

综合：**“黑线上无法启动”最可能落在“整排 1（≥7 路）”或“图形/两区（含 I1 平行对）”，而不是“只压 1～2 路”**；
后者若成立，根因一定在按键时序/故障锁存/请求链路，而不是灰度分类。

## 6. 现场一次只读的判型手册（只需 6 个字段）

读取（符号地址可由 ELF 现取，hw-prober 已给出 `g_diagnostics=0x20002774`、`follow=0x20000130` 等基线）：
`g_diagnostics.start_result`、`start_line_mask`、`start_raw_mask`、`valid_line_samples`、`state`、`stop_reason`
（+ `button_press_count`/`start_request_count`/`control_count` 判 H5，+ `speed.fault`/`pitch_stop_latched` 判 H4）。

```
start_result == NONE 且 control_count 在涨        → H5（请求没到）
start_result == REJECTED_FAULT                    → H4（查 stop_reason/speed.fault/pitch）
start_result == REJECTED_CALIBRATION / ROUTE      → 构建/表/标定问题，与黑线无关
start_result == REJECTED_LINE：
   start_line_mask == 0x00                        → H1（线不在探头下）
   wc>=7 单区（0x7f/0xfe/0xff）                   → H3（超宽或极性/材料不符）
   2 区且 valid_line_samples>=3                  → I1 真 bug（需请求帧快照或即时读取，见 I6）
   2 区且 valid_line_samples==0                  → H2（虚线缝/图形打断）
   1 区且 wc<=6                                  → 与源码矛盾，先复核“板上固件是否=本地 bin”
```

## 7. 最小修复建议（A 真 bug / B 配置预期；均**不放宽**既有保护）

### A) 真 bug：`start_allowed` 与 `stable` 判据不同源（`src/line_follow.c:52-63`、`312-317`、`438-444`）

两种方向都能消除不一致，**任选其一但不要只改一处**：

- **A2（推荐）：保留“START 必须在单条窄线上”的严格语义，把“单线确认”独立计数。**
  1. `include/line_follow.h:132-133` 附近新增 `uint8_t single_line_count;`（与 `valid_count` 并列）。
  2. `src/line_follow.c` 编码器分支（现 `438-442`）与开环分支（现 `312-315`）各加：
     ```c
     if (route_is_narrow_line(obs)) {
         if (f->single_line_count < LINE_CONFIRM_SAMPLES) ++f->single_line_count;
     } else f->single_line_count = 0;
     bool start_stable = f->single_line_count >= LINE_CONFIRM_SAMPLES;
     ```
  3. 两处调用点（`src/line_follow.c:317`、`444`）把实参 `stable` 换成 `start_stable`（函数体保留
     `!stable || !route_is_narrow_line(f->observation)` 作为冗余断言）；`line_follow_stop()`（现 `165`）同步清 `single_line_count`。
  4. 为什么安全：`stable` 仍要求 3 帧、仍要求 `GRAY_VALID && region_count==1 && white_count<=6`；
     0x00 / 0x7f / 0xff / 两区全部继续拒绝。**唯一变化是 `valid_count==3` 不再等价于“可启动”**，
     消除的是诊断/语义 bug，不是门禁 bug。
  5. 代价：`LineFollow` 增加 1 B → RAM 布局变化，历史 RAM 快照解码要用读取时 ELF（本项目已有这条规矩）。

- **A1（最小 diff，但语义更松）：把已经算好的 `narrow` 传进去。**
  `start_allowed(LineFollow *f, bool stable, bool narrow)`，两处调用改为
  `start_allowed(f, stable, narrow)`；函数体 `if (!stable || !narrow) { REJECTED_LINE; }`。
  效果：**平行双线（`0x21/0x24/0xc3` 等）也能启动**（3 帧、`GRAY_VALID`、位置确定）。
  取舍：这与“控制器实际会跟随什么，START 就接受什么”自洽，但不满足“启动必须压在单条线上”的直觉；
  若起点/终点附近是电池极板之类“两片黑块”，A1 会让车在图形上启动并沿两片中间走。
  **因此不建议把 A1 当作本次“黑线启不动”的修复**；它只适合“确认双线区段合法可启动”的场景。

### B) 配置/预期问题（不修改门禁）

1. **不要提高 `SENSOR_MAX_REGION_WIDTH`**（`include/control_config.h:38-43`）：7～8 路连续没有横向符号依据（8 路居中位置恒 0），
   放宽到 7/8 等价于“全压满排也允许启动”，直接违反“不许无线/歧义启动”。
2. **极性必须与材料一致**：用实物黑线/背景各测一次 8 路 raw（`g_diagnostics.raw_mask`）。
   若背景读 1（深蓝/深色 PCB 底），`GRAY_INVERT=0` 就把底色当目标线 → 请求帧 7～8 路 → 必拒；此时应回到 `GRAY_INVERT=1`。
   黑线胶带在浅色地面才适合 0。
3. **摆位规则（写进 README/上电流程）**：
   - 让 **24 cm 前探头**（不是车轴/车体）压在线上，横向 |偏| ≤3.8 cm；
   - 避开虚线缝、元件/电池极板、路口双线（这些在 IDLE 下必然两区/超宽）；
   - **先摆好、等 ≥4 个控制周期（约 20 ms，实际等半秒更稳）再按 START**；失败后必须**松开重按**（请求不排队）。
4. **宽度边界要标定**：`6 路≈6.6 cm` 是“必拒”下限；现场若在 6.6～7.7 cm 之间，会因一路噪声在“起/不起”之间抖动。
   这类现场的结论是“换窄胶带/抬高传感器/改阈值”，不是改 `SENSOR_MAX_REGION_WIDTH`。
5. **`LOST_LINE_STOP_ENABLED=0` 与 START 无关**：它只控制启动后的丢线保持/停车（`line_follow.c:513-518` 仍因 `PRESET_ROUTE_ENABLED=1` 生效）；
   把它改成 1 或 0 都不会让被拒的 START 通过。

### C) 附带的诊断增强（不改任何判定逻辑，强烈建议一起做）

- 在 `LineFollow`/`g_diagnostics` 增加**请求帧快照**：`start_valid_count`、`start_observation`、`start_region_count`、
  `start_white_count`、`start_position`、`start_reject_detail`（`NONE/WIDE/MULTI_REGION/PARALLEL_PAIR_NOT_SINGLE`）。
  理由：当前拒绝 START 不产生 `stop_snapshot`，`valid_line_samples` 又是滚动值（I6/I7），
  现场无法事后区分 I1 与 H2——这正是这次只能“排假设”的原因。
- 该快照只在请求帧写，不被后续帧覆盖；接受 START 时清零（与 `stop_snapshot` 同规则）。

## 8. 需要新增/修改的回归断言（文件名 + 场景 + 期望）

现有覆盖（先说明现状，避免重复劳动）：
`test/test_configured_start.c` 覆盖 0x18 接受、0x00 拒绝、0x23（两区）拒绝、拒绝不入队、显式重试接受、路表非法 `REJECTED_ROUTE`。
注意：`0x23` 在**当前代码**里已是平行对（`kind=VALID`），该用例只断言 `region_count==2` 和 `REJECTED_LINE`，**没有断言请求帧的 `valid_count`**——
所以它恰好落在 I1 路径上却看不出 I1（注释里“不放宽歧义门禁”的前提已随平行对提交漂移）。
`test/test_floor_seam.c` 覆盖 0x04/0x18 接受、0x98 两区保持、0xff `AMBIGUOUS`（**但都不是 START 请求**）；
`test/test_open_loop.c` 覆盖 0xff/宽线在 TRACKING 下的 GAP_HOLD。**缺口**：宽线/两区/平行对的 **START 请求**没有回归。

| 文件 | 新增场景 | 期望 |
| --- | --- | --- |
| `test/test_configured_start.c` | 请求帧 `0x7f`（7 路）、`0xff`（8 路）各连续 10 帧后请求 START | `observation.kind==GRAY_AMBIGUOUS`、`valid_count==0`、`start_result==REJECTED_LINE`、`state==LINE_IDLE`、命令 disabled |
| 同上 | `0x3f/0x3e/0xfc`（5～6 路宽线，宽度边界）、`0x01/0x80`（单路）启动 | `ACCEPTED`（防止未来把上限改严导致现场更易被拒）；同一 mask 在 FOLLOW 进入元件保持（I9）另断言 `component_cross_latched==1` |
| 同上 | 连续 10 帧 `0x24`（平行对）后请求 START | **先按 A2 实现**：`valid_count==3` 但 `start_result==REJECTED_LINE`（单线计数 0，且不因 `valid_count` 而接受）；断言“判据不一致已被消除”（`start_allowed` 不再因 `valid_count≥3` 误报可启动） |
| 同上 | `0x00` → 10 帧 `0x18`，请求发生在 `0x00` 那帧 | `REJECTED_LINE`；随后 `0x18` 连续 10 帧仍 `IDLE`（不入队）——把历史“按住不补启动”固化成生产 START 回归 |
| 同上 | `0x28`（两区，中间白隙） | `start_result==REJECTED_LINE`、`region_count==2`、`valid_count==0`；`selected_mask` 有选区但 `route_is_narrow_line==false`（固话 I3 现状） |
| 同上 | 已锁存 `LINE_STOP_ENCODER`（`speed.fault`）后请求 | `REJECTED_FAULT`（保持 H4 判据） |
| `test/test_parallel_lines.c` | 对 `0x21/0x24/0xc3` 断言 `kind==GRAY_VALID && region_count==2 && gray_is_parallel_pair==true` **且** `route_is_narrow_line==false` | 把 I1 的分叉写进单元测试（即使选 A1，也先钉住“两个谓词确实不同”） |
| `test/test_floor_seam.c` | 若将来改 `SENSOR_MAX_REGION_WIDTH`：6→7 时必须同步改 `0xff` 仍歧义、`0x7f` 变窄线两组断言 | 防止“只放宽常量、漏改语义” |
| 新 `test/test_start_gate_matrix.c`（可选） | 用 `mask_matrix_check.c` 的表驱动（mask/kind/rgc/wc/pos/valid_count/start_result） | 一张表覆盖 0x00/0x01/0x18/0x28/0x38/0x3c/0x3f/0x7f/0xff/0x21/0x99；以后改判据只需改表 |
| 构建脚本 | `test/run_host_tests.sh` 首脚本依赖未提交 WIP | 先修 `test_pose_node_authorization`（本次 `src/route.c` 的 `pose_node_ready` 使 `passing_junction` 为 true，断言在 `test_pose_node_authorization.c:46` abort）或把 WIP 提交后同步夹具 |
| `test/test_configured_start.c:33-45` | 编码器符号已翻（`motion_config.h:155-156`） | 断言应与当前极性一致：`{1,0}` 得到 `left_speed<0`、`{16,65535}` 得到 `right_speed<0`；或改成由 `ENCODER_*_SIGN` 推导期望，不再硬编码“左正” |

## 9. 现有测试与构建状态（本轮实测）

- `sh test/run_host_tests.sh`：**exit=134**（`docs/evidence/2026-11-08-start-fix/host-tests.log`）。
  首个失败是 `test/test_pose_node_authorization.c:46`，与本工作树**未提交**的 `src/route.c`
  `pose_node_ready`（`git diff src/route.c`）预期不符 → 全套在第一步就中止，
  `test_configured_start` 等 START 门禁回归**根本没被执行**。
- 单独构建 `test_configured_start`（与脚本同参数，生产头文件）：**exit=134**，
  失败在 `test_configured_start.c:35`：`counts{1,0}` 实测 `left_speed=-0.711 cm/s`（`motion_config.h:155` LEFT=-1），
  而断言要求 >0；`{16,65535}` 实测 `right_speed=-0.711`，断言亦要求 >0。**测试仍是 2026-10-29 旧极性**。
- 结论：本轮**没有任何**“START 门禁回归通过”的证据；不能宣称套件绿。两条都是既有/未提交工作造成，
  与灰度分类逻辑无关，但必须先修才能用回归验证 A/B 修复。
- 未执行 `pio run`（本任务只读分析；`firmware.bin` 由 hw-prober 核对为本地 ELF 一致，板上是否一致**未验证**）。

## 10. 复现命令与证据文件

```sh
# 分类/门禁矩阵（链接真实固件源码，不复制分类逻辑）
cd /Users/zhendong/Documents/PlatformIO/Projects/car_stm32
cc -std=c11 -Wall -Wextra -pedantic -Iinclude -DPOSE_NAV_ENABLED=0 \
   docs/evidence/2026-11-08-start-fix/mask_matrix_check.c \
   src/gray_sensor.c src/route.c src/route_table.c -lm -o /tmp/mask_matrix_check
/tmp/mask_matrix_check   # 输出见 docs/evidence/2026-11-08-start-fix/mask-matrix.txt

# 生产 START 门禁单测（会失败，见第 9 节）
cc -std=c11 -Wall -Wextra -Werror -pedantic -g -DPOSE_NAV_ENABLED=0 \
   -fsanitize=address,undefined -fno-omit-frame-pointer -Iinclude \
   test/test_configured_start.c src/gray_sensor.c src/pid.c src/odometry.c \
   src/braking_planner.c src/route.c src/route_table.c src/speed_control.c \
   src/line_follow.c -lm -o /tmp/t_start && /tmp/t_start   # exit=134 @ line 35
```

证据清单（同目录）：
`code-analysis.md`（本文）、`mask_matrix_check.c`（矩阵工具）、`mask-matrix.txt`（原始输出）、
`host-tests.log`（本轮套件输出）。`raw/`、`decoded.txt` 属 task-1（hw-prober），本文未改动。

## 11. 边界与未确证事项

- 没有现场 RAM/GPIO 快照（ST-Link 未枚举），**本文不主张任何现场根因已确证**；第 5 节是“机制排序 + 判据”。
- 板上 Flash 是否等于本地 `firmware.bin`：hw-prober 只核对了本地 ELF→bin 一致，**未核对板上**。
  若板上是旧构建（例如 2026-11-07 `GRAY_INVERT=1`、scheme 3 的那版，见 `docs/evidence/2026-11-07-oversteer/README.md`），
  则 `line_mask` 语义与本文表格相反（补集），判型时要先确认极性。
- 物理线宽/底色/图形颜色未在本仓库文档中给出唯一结论（README 只写“深蓝底预期 1”“跨度 7.7 cm”），
  第 5/7 节的物理阈值（6.6 cm/7.7 cm）是按 7 个 1.1 cm 间距折算的几何估计，不是实测。
- 未烧录、未操作电机。
