# 2026-11-09 “未达距离就转弯 / 没路口就转弯 / 转弯达不到设定角度”

## 现场与读数（DAP 只读，22:52）

- 探针可用：CMSIS-DAPv2 `CH570RF0002`，SWD 1 MHz，`sh tools/free_dap.sh --check` 通过。
  新增只读脚本 `tools/read_route_state.sh`（`tools/read-route-state.gdb`）：openocd 前台受管
  启动 → gdb `halt → 读 → resume → detach` → 关闭 openocd，无孤儿进程。
  未复位、未烧录、未写内存、未操作电机。
- **板上镜像 ≠ 当时本地构建**：dump 0x08000000 起 64 KB，`cmp` 从 0x4 起即不同，
  0x3000–0xC000 几乎整片不同（0x1000 只差 2 B、0x2000 差 32 B，典型“某处代码变了导致后续整体移位”），
  0xCDF0 之后才是 0xFF。`shasum` 与本地 `firmware.bin` 不同，也不是 `car_stm32_calib`/其它
  测试工程的 bin。→ 用本地 ELF 解释板上 RAM 不可信：当时读回的 `g_diagnostics.state=LINE_IDLE`、
  `control_count=1`、`distance_cm≈4e-45`、`navigation_trace` 全是垃圾值（trace 的 `next=6784` 越界）。
- 但仍能从 flash 里**直接解码路线表**：在 0xC4D8 找到 3 条 32 B 的 `RouteStep`，
  后接 `route_count=3`（0xC538），内容是
  `{2,20,CUSTOM_TURN,50,122°,arc=0,62cm}`、`{2,20,CUSTOM_TURN,50,62°,0,210cm}`、
  `{3,20,STOP,50,60°,0,80cm}` —— 即当时树里的调试表（第 0 行角度还是 122°）。
  说明板上跑的是“同一张表、相邻代码状态”的旧构建：改表内距离/角度后必须重新 `pio run -t upload`
  才会变，否则“怎么设都在同一个地方转”。
- 复读建议：先烧录当前构建，再用同一脚本读；镜像一致时 `g_diagnostics` / `follow.route` /
  `navigation_trace` 才有意义。

## 根因（代码）

1. **位姿交棒只按 24 cm 前杆判角点**（`src/route.c` 的 “Parallel pose trigger” 块）：
   `reached = bar_gap<=ROUTE_WAYPOINT_CONFIRM_CM || passed`，即前杆压到 waypoint（真实角点）
   就 `accept_target`，此时车轴还差约 24 cm；且**完全不需要任何灰度节点**。
   - 没有“接近段”的动作（非 90° CUSTOM_TURN、STOP）交棒即动作 → 车轴在角点前 ~24 cm 就起转；
   - 旧探测脚本复现：`seg=62, angle=62°, arc=0` 时 `EXECUTING` 出现在 d=40.8 cm。
2. **计数与距离是 OR**（`route_target_ready`）：灰度节点一旦被确认，
   `passing_junction=!target_ready||!pose_matches`，计数够了就直接起转，表内距离形同虚设。
   现场表现的“无论距离设置多少都在那里转弯”来自这两条叠加。
3. **“转弯达不到设定角度”是本次距离门禁暴露的第二个 bug**：
   `ROUTE_WAYPOINT_EXIT_CM=14 cm + ROUTE_WAYPOINT_EXIT_ANGLE_RAD=0.12 rad` 的位姿提前退出，
   本来只适用于普通直角（枢轴在角点附近原地转，残余 ~7° 由离口位置 PID 吃掉）。
   枢轴改到段距（角点前 5 cm）起转后，车轴整段都落在 14 cm 窗口内，
   于是 `turn>=target-0.12 rad` 立即交出：设 62° 只转 **55.3°**、设 122° 只转 **115.1°**
   （主机复现，见下）。

## 改动（C 与仿真器 1:1）

- `src/route.c` / `src/sim/route.ts`
  1. 位姿交棒加距离门禁：**只有非 90° CUSTOM_TURN**（`immediate_action`）必须先满足
     `d-origin >= segment_length_cm`（表=几何−5）才允许交棒；滚动圆弧（切点 E=K−R·u 在角点前
     13 cm）与 90° 枢轴（有 `TURN_PIVOT_APPROACH_CM` 接近段）保持原来的前杆提前量；
     STOP / LEFT / RIGHT / HEXAGON 不变。
  2. 灰度节点确认后的 `passing_junction` 增加同一距离门禁（**仅位姿模式**、非 HEXAGON/STRAIGHT）：
     距离未到的节点只计为“通过型节点”（索引不变），不再授权动作。纯灰度模式
     （`POSE_NAV_ENABLED=0` 或无位姿）保留原计数容错语义。
  3. 位姿提前退出加 `pose_ordinary_exit`：非 90° 自定义角不再吃 0.12 rad 提前量，必须转到目标角；
     直角/圆弧行为不变。
- `test/test_pose_turn_distance.c` + `test/run_pose_turn_distance_tests.sh`（已接入
  `test/run_host_tests.sh`），4 套极性/IMU 组合共 143 项断言：
  - 无灰度节点时，段距 20/62/120 cm → 起转点分别为 20/62/120 cm（改距离就改起转点）；
  - 弧线/90° 枢轴仍在前杆位置（≤ document 值）交棒；
  - 真实灰度节点在段距前出现 → 只计通过、不转；到段距才转；
  - 62°/122°/镜像 62° 的**实际转出角度** = 设定角（±0.02 rad）。
- 仿真器同步：`src/sim/route.ts` 三处 1:1；`dist/` 已 `npm run build` 重建。

## 验证

- 固件：`pio run` SUCCESS（Flash 51864 B / RAM 10904 B）。
- 主机：`sh test/run_host_tests.sh` 跑到既有红测 `test_motor_hal`（极性夹具，与本轮无关）为止，
  之前全 PASS，新套件 `pose_turn_distance` 4 组各 143 项 PASS。
  定向：`sh test/run_pose_turn_distance_tests.sh` PASS。
- 仿真器：`node tests/run.mjs`（Vite SSR 套件）**52 PASS**；`node tests/firmware_parity.mjs`
  **七组全 PASS**（逐帧目标误差均值 ≤2e-4；scheme 4 曾因门禁误含 STRAIGHT 行卡在 index 10，
  改为 STRAIGHT/HEXAGON 豁免后恢复完赛，12443 拍）。
- 未烧录、未实车复测。

## 边界与下一步

1. **必须重新烧录**：板上是旧构建（旧表 + 旧控制律），本轮只改了源码。
2. 起转点现在由“表内段距”决定：非 90° 自定义角落在物理角点前约 5 cm，改表内距离就会改起转点。
   若实车仍偏，优先微调该行 `segment_length_cm`（±1 cm），不要再回到“前杆提前 24 cm”。
3. 90° 直角枢轴仍保留 0.12 rad 提前退出（残余量由离口位置 PID 修正）；若实车 90° 也明显少转，
   把同一条 `pose_ordinary_exit` 放开到 90° 需要单独标定（会改变整圈 90° 行为）。
4. 上板后读 `g_diagnostics.route_state / route_index / route_junctions_seen / route_progress_cm`
   与 `follow.route.pose_trigger_late_cm`、`turn_approach_cm`，确认交棒发生在段距附近；
   读数为垃圾时先比对 flash 镜像（脚本已自动 `sha256` 比对）。

## 追加（23:5x 现场读数 + 第三条根因）：转到位了但“灰度出口线”门禁把它拧回去

- 用户在“角度修复”构建上复测仍报“不达设定角”。DAP 只读（`tools/read_turn_state.sh`，
  `tools/read-turn-state.gdb`；未复位/未烧录/未写内存/未操作电机）读到的是这次失败运行：
  `state=LINE_STOPPED`、`stop_reason=LINE_STOP_ROUTE`、`route=ROUTE_FAILED/ROUTE_FAILURE_EXIT_LOST`，
  板内 `RouteStep` 三行 = `{2,20,CUSTOM_TURN,50,62°,arc=0,62cm}`、`{2,...,62°,210cm}`、
  `{3,...,STOP,60°,80cm}`。
- `stop_snapshot`：`state_before_stop=LINE_JUNCTION`、`route_state_before_update=ROUTE_RECOVERING`、
  `route_index=0`、`junctions_seen=2`、`distance_cm=122.18`、`turn_rad=-3.716 rad`、
  `actual_turn_rad=-2.889 rad`、`pose_trigger_late_cm=19.07`（= 段距门禁在上一次修复里生效）、
  `waypoint0=(0,43)`（段距 62 + 5）。
- `follow.turn_trace`（48 帧）显示枢轴确实到过 **turn_rad 1.07–1.14 rad（61–65°）**，但那段时间
  **全程 `mask=0`**；随后 `turn_rad` 反向下降（1.14→0.87 rad 并继续）直到 `EXIT_LOST`。
  也就是：**IMU 已经转到设定角，路由却出不了 EXECUTING**。
- 根因（第三个）：灰度退出条件是 `exit = narrow && |position|<=居中门限 && (...)`，而 8 路杆在
  车轴前 24 cm；枢轴期间杆扫不到线（mask=0），`narrow` 永远不成立，`angle_full` 也被这个门卡住
  → 车一直原地拧，直到动作超时/恢复失败。上一轮的“位姿出口只给直角”把这个兜底关掉了，
  于是从“少转 7°”变成“停的时候姿态完全不对”。
- 修复：位姿出口按动作给角度余量——直角维持 `ROUTE_WAYPOINT_EXIT_ANGLE_RAD=0.12 rad`（离口位置
  PID 补 residuals）；**非 90° 自定义角用 0.02 rad（≈1.1°）且不要求灰度出口线**，转到设定角即交棒，
  由 CLEARING/重捕线接手。回归新增“枢轴全程 mask=0”与“枢轴有居中窄线”两种情形：
  62°/122°/镜像 62° 的实际转出角都落在设定角 ±1°，且不再原地拧。
- 验证：`pio run` SUCCESS（Flash 51868 B / RAM 10904 B）；`run_pose_turn_distance_tests.sh`
  4 组×146 项 PASS；`node tests/run.mjs` 52 PASS；`firmware_parity.mjs` 七组全 PASS；
  `dist/` 重建。**仍未烧录**——需要重新烧录这个构建再复测。

## 追加（2026-11-10 00:0x）：“角度到了，但转弯位置提前、出弯丢线、和线平行走”

- 现场第二次读数（`tools/read_turn_state.sh`，只读）：`stop_snapshot.actual_turn_rad=1.083`
  （62.05°，角度 OK）、`route_state_before_update=ROUTE_RECOVERING`、`EXIT_LOST`；
  `turn_trace` 末尾 `left_target/right_target ≈ 20/19.6`（两轮几乎等速）而 `turn_rad` 只从
  1.064 爬到 1.08 rad —— 也就是**最后 1–2° 不是在原地拧，而是两轮各 20 cm/s 边直行边拧**，
  940 ms 跑了 18 cm；随后灰度只在边沿看到线（`mask=0x03`、`position=-6/-7`），再变成 `0xff`
  全黑，最后丢线。
- 两条原因：
  1. **枢轴起点仍早 5 cm**：表内段距 = 几何−5，旧门禁用 `d-origin >= segment_length_cm`，
     车轴走到段距时还在物理角点前 5 cm；枢轴就在那里起转 → 出弯整条线横向错 5 cm。
     用户要的“灰度看到路口后再走几厘米再转”= 走到 waypoint（段距+5 = 物理角点）。
  2. **尾段混速器把枢轴变成直行**：`turn_targets` 的 `mean = outer-|correction|`，比例尾段
     `corr→0` 时两轮都变成 `outer`；`JUNCTION_SETTLE_BAND_RAD=0.6`+`KP=24` 让最后 1–2°
     几乎不产生差速。
- 改动（C/TS 1:1）：
  - `src/route.c` 位姿交棒门禁：非 90° 自定义角改为 `segment_length_cm + ROUTE_WAYPOINT_MARGIN_CM`
    （=waypoint=物理角点），即“灰度确认路口后继续走到角点再起转”。
  - `include/motion_config.h` 新增 `JUNCTION_SETTLE_MAX_ERR_RAD=0.06`（误差大于它保持满差速）
    与 `JUNCTION_SETTLE_MIN_DIFF_CM_S=6.0`（比例尾段的最小轮速差）；`src/line_follow.c` 位姿枢轴
    分支按此实现，最后几度在几厘米内转完，不再边直行边拧。
  - 仿真 `src/sim/route.ts` / `line_follow.ts` / `config.ts` 同值镜像，`dist/` 重建。
  - 回归 `test_pose_turn_distance.c`：起转点断言改为“段距+5±”；新增/保留 62°/122°/镜像与
    “枢轴无灰度/有窄线”两组角度断言（4 组×154 项 PASS）。
- 验证：`pio run` SUCCESS（Flash 51952 B / RAM 10904 B）；主机套件跑到既有 `test_motor_hal`
  红测前全 PASS；`node tests/run.mjs` 52 PASS；`firmware_parity.mjs` 七组全 PASS
  （scheme 4 门禁已豁免 STRAIGHT/HEXAGON，仍完赛）。**未烧录**。
- 实车若仍偏：先用 `sh tools/read_turn_state.sh` 看 `entry_cm` 是否≈waypoint（段距+5）；
  横向偏差仍存在时优先微调该行 `segment_length_cm` ±1 cm（或在 waypoint 门禁上加一个
  “过角点 N cm”的偏置常量），不要动弧参数；尾段若出现摆振，把 `JUNCTION_SETTLE_MIN_DIFF_CM_S`
  从 6 降到 3–4。
