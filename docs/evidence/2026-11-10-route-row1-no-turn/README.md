# 2026-11-10 方案 1 第 1 行不转弯：只读现场诊断

用户反馈：本该执行 `{ 1, 28.0f, CUSTOM_TURN, 80, 90.0f, true, 50.0f, 0.0f }`，但小车不转弯。
本轮**只用 CMSIS-DAP 只读**（halt → 读 RAM → resume → detach），未复位、未烧录、未写内存、
未操作电机、**未做固件一致性（flash sha256）比对**（按用户要求）。工具：`tools/free_dap.sh --check`
（探针 ready，`CH570RF0002`）、`tools/read_route_state.sh`、`tools/read_turn_state.sh`。
原始输出见本目录 `route-state.txt`、`turn-state.txt`。

## 1. 板上表行与用户行一致

`follow.route.steps[1]` = `{junction_count = 1, turn_speed = 28, CUSTOM_TURN, cruise_speed = 80,
angle_deg = 90, corner_arc_enabled = true, segment_length_cm = 50, short_link_cm = 0}`
——与用户给的行逐字段相同（片上表 0～7 行与 `src/route_table.c` 的 `ROUTE_SCHEME_SELECT=1` 表一致）。
START 只接受了 1 次（`start_request_count = 1`），所以不是“旧构建/没重烧”导致的表不符。

## 2. 停车时的现场（直接读数）

| 字段 | 值 |
| --- | --- |
| `state` / `stop_reason` | `LINE_STOPPED` / `LINE_STOP_LOST` |
| `route.state` / `failure` | `ROUTE_FOLLOW` / `ROUTE_FAILURE_NONE` |
| `route.index` | **1**（第 0 行已完成） |
| `route.junctions_seen` | **0**（本段一个灰度节点都没确认） |
| `route.origin_cm` | 130.359 |
| 停车时 `d` / 进度 | 188.205 / **57.845 cm**（> 表内 50 cm） |
| `search_pending` | **true**（段距已达标，在低速搜口） |
| `base` / 双轮目标 / 实测 | 43.89 / 42.78·45 / 43.09·45.75 cm/s（≈45 的搜口限速，不是 80） |
| `candidate_count` / `kind` / `reject` | 0 / `NONE` / `JUNCTION_REJECT_HISTORY` |
| `observation`（停车帧） | `GRAY_NONE`，`raw_mask=0xFF`、`line_mask=0x00`（整杆**全黑＝无线**） |
| `reliable_age_ms` | 705 ms |
| `pose` 轮轴 | (66.25, −1.96)，`pose_cross=-1.96 cm`，`gap_bar=34.93 cm` |
| `turn_rad` | **1.7863 rad**（基准 `entry_heading=-0.030`） |

关键几何：起点 (0,110) 朝北；`waypoint[0]=(0,0)`、`waypoint[1]=(55,0)`；本行角点 K=(55,0)。
`turn_rad` 1.7863 rad = 102.4°，而目标角是 90°(1.5708)，且 102.4 − 90 ≈ 车上一次转弯的
过转量 → **本行没有产生任何转角**，1.786 是第 0 行转弯的累计残差。

## 3. 导航轨迹（最后 128 周期 = 640 ms，5 ms/周期）

整段轨迹（进度 30.1 → 57.8 cm）**每一帧都是** `raw_mask=0xFF`、`line_mask=0x00`、
`prefilter=0x00`、`observation=GRAY_NONE`、`junctions_seen=0`、`candidate=0`、
`reject=HISTORY`，双轮 44～46 cm/s 巡航，直到停车。也就是说：
车在**没有任何线**的情况下，靠位姿保持又走了约 28 cm。

停车前最后可靠线在 705 ms 之前，按里程折算 ≈ d 157.6（进度 ≈ 27 cm），
正好命中 `include/control_config.h` 的
`POSE_BOUNDED_LOSS_MS=2000 / POSE_BOUNDED_LOSS_CM=30.0` —— **是 30 cm 有界丢线窗口到限才停车**，
不是路口超时、不是速度/几何故障。

## 4. 第 0 行转弯的离口记录（`follow.turn_exit[0]`）

`line_confirmed_exit = false`、`clearing_mask = 0x00`、`handoff_mask = 0x00`、
`capture_turn_rad = 0.722`、`clearing_turn_rad = 1.592`、`handoff_turn_rad = 1.708`。
`turn_trace` 末尾：turn_rad 1.546 时 mask 已 0；10468 ms 进 CLEARING 时目标 11.2/40（继续右转），
10508 ms 时 16.4/40、实测 47.7/30.7、turn_rad 1.698。
即：**第 0 行转弯最后 ~100 ms 灰度已全失，出口是纯位姿交棒的，并且过转约 10°**（1.708 vs 1.571），
CLEARING 段在没有线的情况下仍给了右转差速，把过转又推了约 4.5°。

## 5. 因果链（①②是直接原因，③是结构性原因）

1. 第 0 行转弯以位姿交棒（杆下无线）结束，车身已比目标角多转约 10°、横向也偏离出弯线；
   随后 `FOLLOW` 靠位姿保持直行，杆上一直没有线。
2. 第 1 行的授权要求是 `route_target_ready()`：**先满足 `d - origin_cm ≥ 50 cm`，再由确认的灰度节点授权**
   （`src/route.c:620-628`，2026-11-10 规则）。本次门禁点在 d = 130.359 + 50 = **180.36**，
   而最后可靠线在 d ≈ 157.6 —— **门禁比丢线晚约 23 cm**，打开时车已经在盲行，
   杆下再没有线可以确认节点（`junctions_seen` 全程 0）。
3. 结构性冲突（就算第 0 行转得完美也会撞上）：
   - 本行角点 K=(55,0)，8 路杆前伸 24 cm，**杆扫到角点的窗口在车轴 x≈31**（进度≈22 cm）；
   - 该窗口即使确认了节点，`route_target_ready(d,false)` 仍为 false → `passing_junction=true`，
     按“通过型节点”计数，**不授权动作**（`src/route.c:899-903`）；
   - 门禁却在 `origin_cm` 之后 50 cm。`origin_cm` 是上一动作交棒点（出弯切点，几何上
     X = K₋₁ + R·o ≈ (13,0)，R=`CORNER_ARC_RADIUS_CM`=13），所以门禁落在 **x≈63，即角点后 8 cm**，
     比杆的角点窗口晚约 32 cm 车轴行程。
   - 滚动圆弧还需要在 E = K − R·u（x=42，进度≈33）起转，门禁（进度 50）本身也已晚于 E。

所以“不转弯”不是转弯控制器失灵：**这一行从来没有被授权执行**（`ROUTE_FOLLOW`、
`turn_approaching=false`、`arc_active=false`、`candidate=0`），车越过 (55,0) 后开到
`y=0` 线在 x=55 就结束的空白板上，靠 30 cm 盲行配额走到 x≈66 才停。

导线实测旁证：停车后车辆滑行约 9 cm，灰度从“全黑”变成 `line_mask=0xFF`（整杆全白），
说明杆最终压在竖向导线上（按位姿推算约 x≈95，误差 ±4 cm）——与 `x=55…95` 之间 y=0 无导线的
表内几何一致。

## 6. 与仿真器的对照

2026-11-10 授权规则同步进仿真器后，默认方案 1 的完赛检查即失败在第 0 项
（`ROUTE_FOLLOW`、位置约 (0.1,−7.9)、未确认灰度路口）。本次实车读数与它同型：
**越过角点、未确认灰度节点、靠位姿盲行走丢线**。

## 7. 本轮没有证明的事

- 未比较板上 flash 与本地 `firmware.bin`（用户要求），所以“片上表与方案 1 一致”只是表内容相同，
  不等于二进制同一。
- 丢线瞬间的真实横向偏差只能由编码器/IMU 位姿估计（本文按 `pose_cross=-1.96`、`turn_rad=1.786`
  推算），没有外部测量；但“整杆无线 28 cm + 30 cm 配额到限”是直接读数。
- 未验证第 0 行过转 10° 是打滑还是入口速度过高造成的；`80 cm/s` 巡航进 13 cm 圆弧、
  `turn_speed=28` 是否够，需要台架或低速复测才能定。

## 8. 可选修法（本轮未改任何代码/表值，等用户决定）

- **A（控制律，最小）**：仅对 `corner_arc_enabled` 且 ±90° 的行，允许“前杆到 E=K−R·u
  （`pose_gap_bar_cm ≤ R + tol`）”作为距离判据，灰度节点仍是唯一授权来源。等于把
  2026-11-10 删掉的前杆触发**只对圆弧行**恢复。
- **B（表/生成器）**：圆弧行的 `segment_length_cm` 再减去 `CORNER_ARC_RADIUS_CM`（并把
  `origin_cm` 的取值口径写进生成器），使门禁落回 E 附近；改动大，需整圈重跑仿真。
- **C（授权语义）**：确认到“最后需要的那个节点”但段距未到时不丢弃，锁存为待执行目标，
  段距一到立即可动作。风险是 2026-11-09 那条“错过表内角点后误用远节点”的老问题会回来。
- **D（独立问题）**：先修第 0 行离口质量（降 turn_speed / 要求灰度出口/降低入口速度），
  否则即使授权正确，起转时车已经偏出线。

无论选哪条，第 0 行“过转 10° + 杆下无线交棒”都要单独复测；它会让后续每一行都在
“离线状态”下起步。

## 9. 修复 A（2026-11-10 当日实施，用户批准）

arc 全部置 false 后的现场复核（`row0-route-state.txt` / `row0-turn-state.txt`）：
`index=0`、`junctions_seen=2`、`origin=-0.14`（门禁 104.86）、停车 d=158.05、位姿 (4.1,−45.2)、
`turn_exit[0].valid=false`、`turn_trace` **只有 `route_state=3`（CLEARING）**、没有一帧 EXECUTING。
两次节点：d=40.89（x=0 上的 R1）与 **d=86.74（角点 (0,0)，mask=0xF8）**，都被按“通过型”计数。

即：角点由 24 cm 前伸的探头先看到（86.74 = 110 − 24 + 0.7），而段距门禁按**轮轴**里程算在 104.9，
节点比门禁早 18 cm → `passing_junction=true` → 永不授权 → 直行冲出赛道。

### 改动
- `include/motion_config.h`：新增 `ROUTE_GATE_LOOKAHEAD_CM`（默认 `GRAY_FORWARD_OFFSET_CM`，0 = 旧判据）。
- `src/route.c`：`route_target_ready()` 改为 `d + ROUTE_GATE_LOOKAHEAD_CM − origin_cm >= segment_length`。
- `TURN_PIVOT_APPROACH_CM` 恢复几何推导值 `24 − 14/2 = 17 cm`（旧记录“用户要求 10 cm”已作废，用户明确否认）。
- 仿真 `src/sim/config.ts` + `src/sim/route.ts` 1:1，`tests/distance_node.test.ts` 的门禁翻转点按新常量表达。
- 新增回归 `test_corner_node_authorizes_at_bar`（角点节点在旧门禁前 1 cm 必须授权；提前 40 cm 仍只计数）。

### 结果（仿真，非实车）
方案 1 从“卡在 index 0”推进到 **index 0→2 都完成转弯**，仍在 index 2 失败：位姿 (79.2,141.2)，
即走完 x=55 那一段后整体偏东约 24 cm，`ROUTE_FAILURE_NONE`。这是枢轴出口/离口段的残余偏差，
与授权无关（授权已打通）。`firmware_parity` 逐帧 FSM 与目标轮速仍一致。

**未烧录、未实车复测；整圈未完成。**
