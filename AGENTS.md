# 项目协作约定

## 2026-11-12 虚线整行固定航向 + Q4 参数共用（最新）

- 用户要求虚线段从转弯后一直保持位姿直行到末端路口；95 cm/+90° Q4 行原 `TURN_TRANSISTOR_STRAIGHT_CM+3` 要提前2cm，修改参数无变化。
- 虚线根因：旧 `!dashed_hold` 仅覆盖 FOLLOW 位姿分支，入口 CLEARING 等仍能走灰度PID；FOLLOW 内又通过 pose_cross 改目标方向。`src/line_follow.c` 新增统一分支：入口转弯确认出口后的CLEARING、虚线行FOLLOW/CANDIDATE/非目标CLEARING均固定出口轴/本行线段轴，冻结PID，不追短划/横偏，仅航向反馈及角速度阻尼。保留真实转弯/BRAKING/整行时距保护。
- `route.c` 仅虚线行至少6路横杠不要求近期窄线历史（长空白后不可能有），仍须连续采样/位移/距离门禁；孤立不计数、早节点只通过。仅撤去任一修复的临时负对照均断言失败。
- 参数调查：95/+90行未命中几何特例，原算法17/15cm对照已证明起转差约2cm；不能说发现了算法覆盖缺陷。工作期间当前默认已由9变4（助手未改选择），+3原只在9而4对应行用14，编辑未编入表可导致无变化，但未读板不能确定实车版本。方案4/9 Q4现共用顶部 `TURN_Q4_STRAIGHT_CM=(TURN_TRANSISTOR_STRAIGHT_CM+1)`=15cm，较用户17cm提前2cm。保留当前默认4；后续调共享宏。其它几何特例不改。
- 新回归 `run_scheme9_q4_approach_tests.sh` 两极性各13142检查，控制器起转普通节点86.396→84.397cm，全排首帧86.197→84.199cm；含入口减速和后续短连接交接。虚线脚本扩为方案1/4/5/8/9×两极性，各5932检查PASS；两套放入host旧失败之前。scheme9_start显式选择每张表，不再要求默认9，最终20/20PASS；short_link_exit_capture12、two_turn_short_link10、short_link_edge14、pose_exit_search16等PASS。
- 完整host跑到既有Q22 origin 4/6（方案8两极性合成出口位置断言），不能宣称全绿。pio SUCCESS Flash57616/RAM11260，diff检查PASS。README文字与两幅Mermaid同步未渲染；生成器只改宏/方案4引用模板、AST语法通过，未运行生成、未写外部仿真。
- 未读取硬件、未烧录、未操作电机。固定方向不主动消除入虚线前横向残差；实车是否通过仍待复测。证据 `docs/evidence/2026-11-12-dashed-axis-q4-approach/`。

## 2026-11-12 R25 空心电阻压在出口杆下：宽线不算歧义，修复“一看到电阻就停车”（最新）

- 用户实车：左转进入 y40 行后立即停车；只读 DAP `EXIT_RECAPTURE`、`route_index=10`（下一行 145 cm 过 R25）、`kind=GRAY_AMBIGUOUS`、`line_mask=0x7F`（7 路宽线、`region_count=1`、`selected_mask=0`）、`reliable_age=3075 ms`。
- **上一轮无效的真正原因**：第一次“宽线延长”把 `capture_line_ms += 1000`、`capture_line_cm += 20`，导致 `now < capture_line_ms`，无符号相减溢出成“已超时”→ 一看到电阻立刻停车。修法：只放宽**上限**（`limit_ms/limit_cm = 原上限 + COMPONENT_CROSS_*`，一次性标记），不动基准。
- 同时新增 `component_exit`：`gray_is_component_pattern()` 且航向与出口轴对齐（≤`SHORT_LINK_MAX_HEADING_RAD`）时按“出口已过”交棒进入 CLEARING；**仅对“下一行 145 cm（过 R25）”生效**，Q13/Q22 短连接现场回放判据不变。
- `enter_clear`：进入该行的短连接转弯再提前 `SHORT_LINK_TURN_EARLY_CM=1.0f`（用户“提前 1 厘米”），其它短连接保持半轮距。
- 验证：`pio run` SUCCESS Flash **56832 B** / RAM 11260 B；新增 `test/test_r25_wide_exit.c` + `run_r25_wide_exit_tests.sh`（已入 host）PASS（宽线+对齐→CLEARING；偏离 0.6 rad 不交棒）；回归 PASS `run_short_link_edge`(14)、`run_short_link_exit_capture`(12)、`run_two_turn_short_link`(10)、`run_q16_pivot_center`(10)、`run_dashed_hold`(269)。
- 边界：**未烧录、未实车复测**。放宽上限为一次性 1000 ms/20 cm，持续图形仍停车；规则只覆盖 R25 那一行，推广到其它行前要先确认不会把真实窄线出口放过早。证据 `docs/evidence/2026-11-12-r25-wide-exit/`。

## 2026-11-12 虚线行（x=55 的 5/5 cm 虚线）：短划空白不按丢线停车（最新）

- 用户实车：向西（转弯）进入虚线后“传感器在虚线的线之间（没线），被当作丢线处理”，明确允许“作为特殊情况处理：转弯后保持位姿直行捕线”。本轮只读 DAP（未复位/未烧录/未写变量）。
- 现场：`LINE_STOP_LOST`、`state_before_stop=LINE_GAP_HOLD`、`route_state=FOLLOW`、`route_index=14`（方案 9 的 x55 虚线行）、`route_progress=30.02 cm`（正好 2000 ms/30 cm 有界丢线）、`pose_cross=-4.99 cm`（横向残差约 5 cm）、`reliable_age=1605 ms`。
- 改法：`include/motion_config.h` 新增 `DASHED_HOLD_LOSS_MS=3200U` / `DASHED_HOLD_LOSS_CM=50.0f`；`src/route_table.c` 新增 `route_scenario_dashed_row()`（表内容：75 cm、+90°、前一行 35 cm 且 `short_link_cm>0`，不绑定索引，方案 1/4/5/8/9）；`src/route.c` 新增 `route_dashed_hold()`（当前行或下一行是虚线行）；`src/line_follow.c` 在 `dashed_hold` 时用放宽窗口，并把杆边短划按可信窄线处理（`usable=(trusted||dashed_hold)&&narrow&&!branch`），**持续空白仍停车**。
- 追加（用户第二次实车）：首次修复后仍停，DAP `LINE_STOP_LOST`、`index=14`、`junctions_seen=2`、`pose_cross=-23.68 cm`（已越本行末端约 56 cm）。用户要求“虚线内保持位姿直行，路口判据=整排光电管全检测到（有夹角漏检几路也算）”。固件再改：`motion_config.h` `DASHED_NODE_MIN_WHITE=6U`；`route.c` 虚线行节点门槛 `white_count<6` 不计数（短划 1~3 路不再当路口）；`line_follow.c` 虚线行 `usable=false`（短划不驱动位置 PID），用位姿航向保持，丢线窗口仍 `DASHED_HOLD_LOSS_MS/CM`。
- 验证：`pio run` SUCCESS Flash **56424→56472 B** / RAM 11260 B；新增 `test/test_dashed_hold.c` + `test/run_dashed_hold_tests.sh`（已入 `run_host_tests.sh`）PASS 259 checks（5 cm 短划/5 cm 空白交替 50 cm 不停车、持续空白仍 `LINE_STOP_LOST`）；回归 PASS `run_straight_gray_steer`(11486)、`run_transverse_bar_hold`(44)、`run_q16_pivot_center`(10)、`run_transistor_corner_origin`(6)、`run_r17_turn_origin`(6)、`run_close_resistor_corner`(384)、`run_scheme9_start`(20；方案 9 的 Q4 行 `+5` 已按用户提交的标定放行)。仍非全绿：`run_q22_turn_origin_tests` 4/6（夹具合成出口通道按旧枢轴点标定）。
- 边界：**未烧录、未实车复测**；放宽只覆盖虚线行与其入口弯，其它行保持 2000 ms/30 cm。杆边短划被采信，若该段有同形装饰件可能短暂被跟随；`pose_cross≈-5 cm` 是上一弯横向残差，本改法不主动消除。证据 `docs/evidence/2026-11-12-dashed-gap/`。

## 2026-11-12 三极管角点（Q16/Q18/Q22）：枢轴按“确认点”定位

- 用户三次实车：`{1,28,CUSTOM_TURN,80,-90,false,45,0,TURN_TRANSISTOR_STRAIGHT_CM}`“枢轴中心应在三极管中心，但过了一点/严重超过路口”，改后又说“Q18 转向提前了，不能改一个前面的又出问题”。本轮只读 DAP（未复位/未烧录/未写变量）+ 照片 IMG_1122 + 固件/回归。
- 现场（方案 9，index 5 245 cm 行，`EXIT_RECAPTURE`）：`origin=490.92`（表内 490，+0.9）、`entry_cm=734.05`（=origin+250−7）、`turn_approach_origin=710.57`、`turn_approach_cm=23.35`，出口搜索 12 cm 全程 `raw=0xFF`。尾部几何对，但**确认点→起转走了 23.35 cm**；按探头几何应为 24+3.85−7−4 ≈ **16.85 cm**，多 6.5 cm。反推 Q16 枢轴起点 ≈488.6（表内 483）晚 5.6 cm。
- 否掉的两个改法：①三极管行统一提前 6 cm → Q16/Q22 好、**Q18 提前转**；②把普通 90° 行的出口投影也扣进原点（原点改角点语义）→ Q16/Q22 好、**R19 处提前左转**（原点同供段距门禁，前移把行内装饰件 R19 拉进窗口）。
- 最终改法（`src/route.c: close_corner_approach_cm()`）：三极管角点行（表内 45/245 cm 且第 9 列 = `TURN_TRANSISTOR_STRAIGHT_CM`）枢轴改为 `min(corner − track/2, d_confirm + TRANSISTOR_NODE_APPROACH_MAX_CM − TRANSISTOR_PIVOT_LEAD_CM)`；`include/motion_config.h` 新增 `TRANSISTOR_NODE_APPROACH_MAX_CM=16.85f`（可 `-D` 覆盖）与 `TRANSISTOR_PIVOT_LEAD_CM=0`（正=更早）。累积里程只作上限；**不动段距门禁与原点语义**，故 R19 不复现；Q18（确认点约 24 cm 外 → node 值 corner−7.15）几乎不变，只有确认点偏早的行被拉回几何值。
- 验证：`pio run` SUCCESS Flash 56212 B / RAM 11260 B；PASS `run_q16_pivot_center_tests`(10/10，确认 14/20/25/30 cm)、`run_transistor_corner_origin_tests`(6/6)、`run_r17_turn_origin_tests`(6/6)、`run_close_resistor_corner_tests`(384)、`run_scheme9_start_tests`(20)、`run_pose_turn_distance_tests`(3794)。**未全绿**：`run_q22_turn_origin_tests` 4/6，剩余失败是该夹具合成出口通道按旧枢轴点标定（`|position|≤3` 偏边门限），属夹具模型待同步，不是落点/门禁断言。证据 `docs/evidence/2026-11-12-q16-pivot-center/`。
- 边界：**未烧录、未实车复测**；16.85 由探头几何+4 cm V 臂推得。实车仍偏只调 `-DTRANSISTOR_PIVOT_LEAD_CM=`，不要再改原点/门禁（会重现 R19 提前左转）。照片 IMG_1122 的判读不可靠（车头方向与 DAP 位姿对不上），结论以 DAP 数值为准。

## 2026-11-12 PC13 蓝灯：运行期每秒复查陀螺仪，异常闪烁

- 用户要求：原来灯只在上电/复位时反映陀螺仪初始化结果，之后不再管；现改为**每秒检查一次陀螺仪状态，异常则 PC13 蓝灯闪烁**。本轮只改状态灯/时基/文档/回归，未访问硬件、未烧录。
- 语义：初始化前熄灭；初始化成功常亮、失败**立即闪烁**（取代旧的“失败保持熄灭”）。运行期每秒复查一次：控制器仍在用 IMU 航向=常亮；初始化失败或已降级到编码器航向（`heading_source==HEADING_ENCODER`）=闪烁（250 ms 亮 / 250 ms 灭，约 2 Hz）。
- 判据不用逐帧 `imu_valid`/`imu_sample_state`：1 kHz 采样 vs 200 Hz 控制的正常 `STALE` 相位竞争会让灯持续乱闪；也不新增阈值，直接复用控制器既有降级结果，`gyro_ok = imu.ready && heading_source==HEADING_IMU`。
- 中断使用：`src/stm32f1xx_it.c` 的 `SysTick_Handler()` 增加 `status_led_tick()`，1 ms 计数、每 1000 ms 置一次复查标志；**中断里不读 I2C、不驱动 GPIO**（ISR 里做阻塞 I2C 会吃掉 5 ms 控制预算，也会与主循环事务互撞）。判定与闪烁相位在控制循环末尾 `status_led_update(now_ms, gyro_ok)` 非阻塞执行。
- 参数：`include/board_config.h` 新增 `STATUS_LED_BLINK_HALF_PERIOD_MS=250`、`STATUS_LED_HEALTH_PERIOD_MS=1000`（可 `-D` 覆盖，含 >=1 编译期检查）；`MPU6050_ENABLED=0` 时不调用更新、灯保持熄灭。控制律/阈值/路径表/IMU 降级规则/`ControlDiagnostics` 布局均未改（`main.c` 只加一处调用）。
- 回归：重写 `test/test_status_led.c`（两极性 × ASan/UBSan）：复位态不亮、输出模式前已预置灭灯电平且速度为 LOW、初始化期间熄灭、成功常亮、**999 tick 内的坏帧不闪**（每秒才锁存）、第 1000 tick 后按 250 ms 相位确认真闪烁、恢复健康回常亮、初始化失败即闪烁而非长灭。`sh test/run_status_led_tests.sh` PASS；`pio run` SUCCESS Flash **56284 B** / RAM **11260 B**（+184 B / +36 B）；`git diff --check` 通过。完整 `run_host_tests.sh` 仍停在**既有** `run_pose_clear_anchor_tests.sh` 的 `controller_row6:403`（两极性），不能宣称全绿。
- 边界：未烧录、未实车确认核心板 PC13 极性/闪烁观感；“异常”只覆盖初始化失败与航向已降级，不报告单帧 I2C 抖动、`STALE` 或俯仰锁存；闪烁相位按 `HAL_GetTick()` 取、控制循环每 5 ms 执行一次，边沿误差 ≤5 ms。若现场需要“降级前预警”（连续 I2C 失败帧数），另立判据，不要在中断里加 I2C。证据 `docs/evidence/2026-11-12-status-led-runtime/`。

## 2026-11-12 R17 后 95 cm 行晚一口：保留前一弯的出口方向位移（最新）

- 用户明确本次是**95 cm 行**（第一次 R17 后在 (275,0) 左转），保留中间四步绕行。上一轮仅使 `route_scenario_close_corner()` 不依赖 9 cm 后用户反馈无效；不能继续把该匹配修复当成实车已解决。
- 新回归补齐此前遗漏的前一弯：95 cm 表来自两个角点间 100−5，但旧 `anchor_next_segment` 在前一弯出口确认后才起算，丢掉枢轴/搜索已向西走的位移。合成 7 cm 半径枢轴 + 6 cm 搜索，出口累计向西13.4 cm；旧代码目标角点 `gate_ready=0/CLEARING/passing/count2`，下一个节点才 `EXECUTING/count3`。这是软件可复现缺口，未取得本次实车快照，不能认定现场唯一根因。
- 修复仅该特例：`start_pivot_tracking()` 在前一弯接近段结束时启用 `close_corner_tracking`，复用 short-link 投影字段累计真实出口轴位移，出口确认用 `d-forward` 建立下一段原点，门禁和 `origin+95+5` 枢轴同基准。没有把前一弯接近段/整个弧长作为位移补偿；普通其它行仍用完成点原点，显式短连接保留独立标记/保护。START、软恢复清 tracking。新 bool 利用 padding，pio RAM11224B未增；历史诊断仍用读取时ELF。
- 保留本轮早先修复：特例匹配取消“第九列必须9cm”，改为正值、非arc，其余95/−90/前一段215或220条件保留；该行 `bar_marks_corner()` 不走全排提前授权，R17距离未达标仍通过。方案4用户14/19cm、其余手工表值/四步绕行/速度/全局前瞻/控制律未改。生成器只改函数模板，未运行生成，不改外部仿真器。
- `run_r17_turn_origin_tests.sh` 新增并入host：真实方案1/4×极性，0/6/10cm搜索×部分/全排×边/中心共48条合成轨迹PASS（4构建），另验证tracking活动时START/实际动作超时后的恢复/近waypoint提前交棒；`--before` 使用本次原点修正前归档 `route-before-origin.c` 4构建均复现漏首口、下口授权。`run_close_resistor_corner_tests.sh` 扩为当前表+9/14/19cm参数矩阵256/256PASS；`--before-match` 两文件原样还原，106PASS/150FAIL。`test_ordinary_exit_edge.c` 同步去掉过期9cm硬编码，保留原始现场回放数据，合成保持距离按当前配置验证。
- 最终8组关联脚本（passing_corner_handoff、transverse_bar_hold、pose_node_authorization、pose_turn_distance、straight_gray_steer、short_link_exit_capture、two_turn_short_link、pose_exit_search）PASS。完整host本轮535行含PASS后停**既有**`pose_clear_anchor/controller_row6:403`两极性失败，不宣称全绿。`pio run`SUCCESS Flash56100B/RAM11224B，diff检查通过。证据 `docs/evidence/2026-11-12-r17-corner-match/`。
- **未读取硬件、未烧录、未实车复测**。新测试从前一弯已授权接近检查点开始，不是整圈/本次现场重放；修正假设前一枢轴横向锚定正确，不能解决打滑、尺度错误或上游真实偏移。真实95行若仍漏转，需下一次现场区分本行FOLLOW/候选与已EXECUTING接近，不能继续凭“晚一口”扩大全局门禁或改成计数优先。

## 2026-11-12 issue #10：MPU6050 运行期采样改成一次 15 字节连读（dev 分支）

- 用户要求在 dev 修复 GitHub issue #10。仅改固件驱动与主机回归，未访问硬件、未烧录、未操作电机。
- 根因：`src/mpu6050.c` 在**同一个 5 ms 控制周期**里做两次阻塞 I²C 事务（`INT_STATUS` 1 字节 + `ACCEL_XOUT_H` 14 字节；俯仰关闭时是 `INT_STATUS` + `GYRO_ZOUT` 2 字节）。运行期超时 `MPU6050_I2C_TIMEOUT_MS=2`，最坏 2×2=4 ms 已逼近 `CONTROL_PERIOD_MS=5`，`timing_guard` 连续 2 周期超预算/单次 10 ms 即锁存 `LINE_STOP_FAULT`（START 之后只能复位）。
- 修改：`INT_STATUS(0x3A)` 与 `ACCEL_XOUT_H(0x3B)` 相邻且地址自动递增，改为每周期**一次** `runtime_read(INT_STATUS, burst, 15)`：`burst[0]&0x01` 判 `DATA_RDY`，`burst[1..14]` 为载荷；俯仰开/关两个分支都从这次连读取陀螺 Z（`MPU_BURST_GYRO_Z_OFFSET=13`），不再单独读 `0x47`。新增 `MPU_BURST_ACCEL_OFFSET/MPU_BURST_GYRO_Z_OFFSET/MPU_RUNTIME_BURST_LEN=15` 与编译期布局断言（`signed_word()` 越界编译器不报）。`signed_word()` 从 `#if MPU6050_PITCH_STOP_ENABLED` 提出共用。**保留** 2 ms 超时、`MPU6050_RUNTIME_READ_RETRIES` 首帧重试、`INT16_MIN/MAX`、角速度上限、`isfinite`、俯仰保护、STALE 停摆升级全部语义。初始化路径（0x3A 状态、0x47 两字节、0x3B 重力基线）未改，那是待机下 25 ms 事务。
- 回归：`test/test_mpu6050.c` 的 fake I²C 在 `runtime_phase` 下断死 `reg==0x3AU && count==15U`（拆回多次读直接失败），新增 `update_one_burst()` 断言每次 `mpu6050_update()` 恰好 1 次读事务，末尾断言事务数==周期数且 `update_retry_count==0`。`test/test_imu_sample_stability.c` 同步新事务模型（失败+同周期重试由 3 次改为 2 次事务）。
- 验证：`test_mpu6050.c` 俯仰 1/0 两构建 ASan/UBSan PASS（含每周期 1 次事务断言）；`run_imu_sample_stability_tests.sh` 两构建各 4 组 PASS；`test_imu_heading.c` PASS；`sh test/run_host_tests.sh` 286 行 PASS 后仍停**既有**红测 `run_pose_clear_anchor_tests.sh` 的 `controller_row6:403`（该夹具不链接 `mpu6050.c`，改不到），不能宣称完整主机全绿。`pio run` SUCCESS Flash **55936 B**（issue #9 后为 55988 B，−52 B）/ RAM **11224 B**（不变）；`git diff --check` 通过。证据 `docs/evidence/2026-11-12-imu-single-burst/`（含主机、定向、pio 日志）。
- README 顺带更正一处过期描述：`## IMU、异常处理与调度` 里“运行缺 DATA_RDY…拒绝样本并锁定降级编码器”已被 issue #9 取代，现按“无新样本=STALE、连续 100 ms 才升级；I²C 连续 3 帧才降级”表述，并补上“每周期一次 15 字节连读”。
- 边界：**未在真实硬件上测量事务耗时分布、未烧录、未实车复测**。最坏阻塞 4 ms→2 ms 只覆盖单次事务超时；若 `task_duration_us` 仍超预算，按 `imu_retry_count/imu_fault_count` 判断是重试还是别的阻塞源，**不要放宽 `timing_guard`**。`STALE` 帧现在也会多读 14 字节（400 kHz 约 0.3 ms），换的是“每周期只有一次可能超时的事务”。未改 `Mpu6050` 布局；外部仿真器不含 MPU 驱动，未同步。

## 2026-11-12 issue #9：IMU 无新样本不再永久降级编码器（dev 分支）

- 用户要求在 dev 修复 GitHub issue #9。已在 `dev`（与 `main` 同基点 2e751de）实施，仅改固件与主机回归，未访问硬件、未烧录、未操作电机。
- 根因：`src/mpu6050.c` 旧实现把“本轮 DATA_RDY 未置位（1 kHz 采样 vs 200 Hz 控制的正常相位竞争）”和“I²C/数据失效”都返回 `false`；`src/main.c` 原样作为 `imu_valid`；`src/line_follow.c` 对第一帧 false 就永久锁定 `HEADING_ENCODER`。永久锁定是用户 2026-10-30 明示授权，缺陷只在“把无更新误判成无效”。
- 修改：驱动新增 `Mpu6050Sample {OK,STALE,FAULT_I2C,FAULT_DATA}` 与 `mpu6050_update_sample()`（`mpu6050_update()` 保留为仅 OK=true 的兼容包装）。`STALE` 输出上一帧航向、不降级；连续 100 ms 无新样本升级为数据失效（停摆）。运行期 I²C 读取有界重试 1 次，**只在故障链第一帧**重试（持续超时退化为每周期一次 2 ms，不叠加阻塞 5 ms 周期）。控制器新增 `HeadingSample` 与 `line_follow_update_heading_sample()`；旧 bool 接口保留并等价于 `FAULT_DATA`（既有 105 处夹具的“首个无效航向立即降级”不变）。I²C 失败须连续 `MPU6050_HEADING_FAULT_FRAMES=3` 帧才降级（新 `HEADING_FALLBACK_I2C`）；数据非法（NaN/越界角速度/俯仰保护）仍立即降级；`STALE` 不计失败也不清零失败链；无上一帧可用航向时立即降级；降级后不自动恢复。`main.c` 改用采样接口并发布 `imu_sample_state/imu_fault_streak/imu_ok_count/imu_stale_count/imu_fault_count/imu_retry_count`；`imu_ready` 仍表示“本帧拿到新样本”。
- 新阈值在 `include/motion_config.h`：`MPU6050_RUNTIME_READ_RETRIES=1`、`MPU6050_HEADING_FAULT_FRAMES=3`、`MPU6050_STALE_TIMEOUT_MS=100`，均为未实车标定初值。
- 回归：新增 `test/test_imu_sample_stability.c` + `run_imu_sample_stability_tests.sh`，已入 `run_host_tests.sh`（放在既有红测之前），ASan/UBSan、俯仰开关 1/0 两构建各 4 组全 PASS；覆盖单帧无 DRDY、单次 I2C 失败重试恢复、持续失败首帧 2 次/后续 1 次、连续 3 帧降级、失败与 STALE 交替仍降级、数据非法立即降级、100 ms 停摆升级、降级后不恢复、无历史航向立即降级。证据 `docs/evidence/2026-11-12-imu-sample-stability/`（含回归日志）。
- 回归：`test_mpu6050.c`、`test_imu_heading.c`、`run_straight_gray_steer_tests.sh`(11486)、`run_encoder_heading_scale_tests.sh`(18103)、`run_pose_turn_distance_tests.sh`(4×3794) 全 PASS。`sh test/run_host_tests.sh` 到新套件为 PASS 后仍停既有 `run_pose_clear_anchor_tests.sh` 的 `controller_row6:403`（两极性，改前同样失败），不能宣称完整主机全绿。
- `pio run`（clean 后重编）SUCCESS，Flash 55988 B / RAM 11224 B（+44 B），仅有 Cube HAL 既有 unused-parameter 警告；`git diff --check` 通过。README 的 IMU 降级/诊断小节已同步 tri-state 语义与新的 reason=3。
- 边界：**未烧录、未实车复测**。若现场仍出现 `HEADING_FALLBACK_I2C`，先读 `imu_fault_count/imu_retry_count/task_duration_us` 再决定调整 1 次/3 帧/100 ms，不要回退成“无新样本即降级”。`Mpu6050`/`LineFollow`/`ControlDiagnostics` 新增字段，旧 DAP 现场必须用读取时 ELF。外部仿真器没有 MPU 驱动，本轮未同步。

## 2026-11-11 右上三极管后电阻紧接转角：枢轴改到几何角点（用户授权特例，最新）

- 用户报 `{2,28.0f,CUSTOM_TURN,80,-90.0f,false,95.0f,0.0f,TURN_RIGHT_ANGLE_STRAIGHT_CM}` “在下一个路口才转（过了）”。只读 DAP（受管 openocd→gdb halt→读→resume→detach→关闭，500 kHz）现场：索引 14、`ROUTE_FAILED/EXIT_RECAPTURE`、`clear_progress≈82.8 cm`、搜索已走满 12 cm。未比较 Flash、未复位/烧录/写变量/START，按读取时布局解释。证据 `docs/evidence/2026-11-11-upper-right-transistor/`。

- 根因：电阻端壁与角点的 8 路读数（24 cm 前伸 + 3.85 cm 半跨）在 `turn_approach_cm=9` 下被当成同一个路口，枢轴落在几何角点前 15~28 cm；出弯线与 x=275 平行错开、探头看不到线，只能在下一个路口才转。
- 修复（仅该行）：新增 `route_scenario_close_corner()`（`include/route.h` 声明，`src/route.c` 弱默认 false，`src/route_table.c` 强定义）。按表内容识别（段长 95、−90°、第 9 列等于普通直角直走距离、前一行 215/220 cm 北上长段），不绑定行号；方案 2/6 同为 95 cm 但前一行是 185 cm，不会误判。授权后继续按入口航向直走「角点里程 − 授权里程」（`begin_action` 里改写 `turn_approach_origin_cm/turn_approach_cm`），段距门禁/计数/转角/速度/第 9 列数值都不改；枢轴落到角点时 24 cm 前伸杆正好压住新线段。生成器 `test/sync_new_track_routes.py` 同步该强定义，`--check` 通过。
- 同一轮又收到“普通出口偏边搜不到”现场（索引 12，`0x60/+4` 持续 165 ms / 2.59 cm 后仍 `EXIT_RECAPTURE`）：仅普通（非短连接）搜索把原 `250 ms/6 cm` 偏边门限调为 `100 ms/0.5 cm`（`JUNCTION_EXIT_SEARCH_EDGE_STABLE_*`），仍要求单区≤3 路、同侧连续≥3 帧、逐帧与出口轴航向差 ≤`JUNCTION_EXIT_SEARCH_EDGE_HEADING_RAD=0.30`；短连接的 ±3 三帧与 50 ms/0.5 cm 规则不动。真实 128 帧回放从 45293 ms 停车变为 45228 ms 捕获（剩 0.996 cm 预算），后续衬行仍为合成。
- 验证：`run_close_resistor_corner_tests.sh` 真实表+滤波+控制器，方案 1/4×两极性 ASan/UBSan **64/64 PASS**；`--before`（仅替换本轮归档 `route.c`）**36 PASS/28 FAIL**（角点未授权、仍 9 cm 起转）。`run_ordinary_exit_edge_tests.sh` **46/46 PASS**（真实回放逐帧一致 128 帧）。同轮回归：`transverse_bar_hold` 44、`passing_corner_handoff` 40、`two_turn_short_link` 10、`short_link_edge` 14、`pose_turn_distance`、`pose_node_authorization`、`bottom_right_turn`、`straight_gray_steer`、`pose_exit_search`、`short_link_exit_capture`、`route_capacity` 全 PASS。新脚本已入 `run_host_tests.sh`。
- `pio run` SUCCESS Flash 55588 B / RAM 11180 B；`git diff --check` 通过。完整主机入口仍停既有 `run_pose_clear_anchor_tests.sh` 的 `controller_row6` 两极性断言（改前源码同失败），不能宣称全绿；未跑到更后面的 HEXAGON 夹具。
- 边界：**未烧录、未实车复测**。95 cm 行的完整轨迹无法从本次 DAP 重放（它已跑到索引 14），验证为合成输入 + 真实表/滤波/控制器；不能据实车现场判定该行已修好。用户要求“可以当特殊情况处理”，故该特例按表内容匹配，但若以后手工改段长/角度/第 9 列，特例会静默失效（不再生效，回到普通 9 cm 逻辑），需重新核对。外部仿真器本轮未同步。

## 2026-11-11 30 cm短连接偶发左转 / 电阻后漏角点 / 索引3三极管保持

- 用户本轮要求读取DAP且不检查固件完整性；随后连续补充索引3侧面经过三极管偏航、目标三极管右转未执行、短连接再次失败。自定义脚本受管OpenOCD→GDB halt→读RAM及解释表行→resume→detach→关闭；1MHz响应不匹配后500kHz成功。未比较/转储Flash镜像、未复位/烧录/写控制变量/START/操作电机。归档读取时ELF及三个现场，证据 `docs/evidence/2026-11-11-two-left-turns/`。按读取时布局解释自洽，不代表板上二进制一致。
- 现场1：索引3/FOLLOW/count1，节点进度7.469、mask0x1f→0x0f；进度40.534时LINE_STOP_LOST。新增门禁前至少4路有效分支的SIDE航向保持，按本行turn_approach_cm（19cm）有界冻结灰度PID，跨过口也不追窄斜臂。SIDE不能提前授权；仅同一未中断候选随后见FF可独立锁存FF基准，取消/已通过转PASS，旧图形不借给新目标。正常贴边窄线、原丢线/反馈保护保留。
- 现场2：索引3/FOLLOW/count4，原点310.967285、FF首帧463.053223（进度152.086）、确认463.414612（152.447），门禁157.15；被当过口，进度182.175丢线。**未起右转**。保留本轮开始前用户WIP `bar_marks_corner()`（全排原候选+首帧接近投影到段末），按精确现场数字及部分前沿→FF补回归，均PASS；此授权修正before已包含，不得说是本轮新增。未改185/19cm或其它表值。
- 215cm行：本轮未取得该行现场；主机复现passing CLEARING满2cm清历史并丢当帧，吞掉电阻后的相邻角点。仅位姿passing路径新增真实中心走廊3帧/20ms/0.3cm，原2cm后保留最后中心时间/里程，将当帧交正常候选；持续图形无走廊不能自建历史重复计数，新横线独立原点。正距离优先保留，count5/6不影响187.15cm门禁。
- 现场3：索引8/EXECUTING→EXIT_RECAPTURE，前一弯已左转约89.27°、索引9未执行；搜索32173ms/d1085.75916→32948/d1097.76245（775ms/12.003cm），末段0xe0/position+5/3路有效单区被±3拒绝，剩余几何2.282cm。短连接保留±3三帧快确认，新增同侧偏边至少3帧+50ms+0.5cm，逐帧出口轴差≤0.30rad且连续采样；中断/跨侧重建，期限/空间先检查。普通search未改。enter_clear显式短连接另要求真实多帧出口，位姿无线假line_exit_confirmed先交有界搜索。
- 验证：bar_hold44/44（before-side2PASS/4FAIL）；passing_corner40/40（before16/24）；two_turn_short_link10/10（before4/6）；short_link_edge14/14（before4/10），均ASan/UBSan。真实128帧从32313ms授权搜索检查点回放，32938ms确认+5边线、剩余2.44730cm；后续合成续行2.460cm后左转并完成出口，不能称为实车第二弯成功。历史short_link_exit_capture12、pose_exit_search16、pose_turn_distance、pose_node_authorization、bottom_right_turn、straight_gray_steer全PASS；旧pose_exit_search controller的60ms“噪声”改为40ms且位移低于0.5，另断言稳定边确会交接。新增脚本已入host入口。
- 最终pio run SUCCESS Flash55132/RAM11180，diff检查通过。完整host仍停既有pose_clear_anchor controller_row6:403（两极性，共14PASS/2FAIL），本轮归档before同样复现；不能宣称全绿或说本轮聚合跑到了更后的HEXAGON夹具。新增edge两字节放repeat_action后的padding，RoutePlanner992B/LineFollow9816B不变；历史现场仍用read-time.elf。README两幅Mermaid同步未渲染。未改外部仿真器，助手未烧录、未实车复测；窄偏边可能是同形笔画，50ms窗口通用性/实际横偏消除需实测。

## 2026-11-11 方案 8 环岛测试不进入环岛：起跑位姿锚点改到环岛北侧（最新）

- 用户报 `ROUTE_SCHEME_SELECT == 8` 的 `{1,28.0f,HEXAGON,80,360.0f,false,20.0f,0.0f,0.0f}` “不进入环岛”。本轮回读只读 DAP：`read_route_state.sh` + `read_hexagon_state.sh`（受管 openocd→gdb halt→读→resume→detach→关闭），未复位/烧录/写内存/请求 START/操作电机；读取时本地 bin 与片上 flash sha256 不一致（工作树有未提交改动），但片上 steps[0..1] 与方案 8 逐字段一致、stop_snapshot/trace 自洽，按读取时布局解释。证据 `docs/evidence/2026-11-11-ring-scheme8-entry/`。
- 现场：`LINE_STOPPED/LINE_STOP_ROUTE`，`ROUTE_FAILED/EXIT_LOST(11)`，**`navigation_warning=ENTRY_SPEED(10)`、`navigation_recoveries=2`**，`index 0/count 2/junctions_seen 2`，`hexagon.state=HEXAGON_OFF`（恢复的 reset_evidence 清零），`entry_cm=84.695`、`distance=132.39`；`stop_snapshot` 恢复态 `clear_progress=12.01 cm`（恰好耗尽恢复 12 cm）。trace 最后 640 ms 全 `RECOVERING`、`mask=0`。即：环岛入口节点在 d≈24 已确认，但入环直行 35 cm 上限内到不了位姿里的 V0，两次 `ENTRY_SPEED` 后丢线停车；`HEXAGON` 从没到 `FOLLOWING`。
- 根因：`HEXAGON` 环岛几何是绝对坐标（中心(310,165)、右顶点 V0(345,165)），而方案 8 仍用生产起点 P(0,110) 朝北 → 位姿离 V0 约 380 cm，`HEXAGON_ENTRY_APPROACH_MAX_CM=35` 必超。另：`route_update_pose()` 写死 `wh=h-π/2`、`atan2+π/2`（等价“起点朝北”），朝南起点会把前伸 24 cm 杆算到车后、期望航向算反 180°。
- 修复：新增 `RouteStartPose` 与 `route_scenario_start_pose()`（`include/route.h`）。`src/route.c` 提供弱默认=P，`route_init()` 采用它；探头位置/线段期望航向改按 `start_heading_rad` 换算（P 朝北时与原值逐位等价）。`src/route_table.c` 强定义：**仅方案 8** 锚在 `(345,110)`、航向 `+π/2`（朝南，环岛北侧 x=345 主线，y≈110、右顶点前约 55 cm），其它方案仍 P。生成器头模板同步该符号。环岛几何/速度/门限/表值/控制律未改。
- 回归：新增 `test_ring_test_start_pose.c` + `run_ring_test_start_pose_tests.sh`（已入 `run_host_tests.sh`，放在既有红测 `test_hexagon.c` 前）。真实方案 8 表：d≈24 节点确认后 HEXAGON `ENTERING`→走到 V0 前进入 `FOLLOWING/turning`（turn_index=0，V1=(327.5,195.3)）；旧锚点同输入必 `ENTRY_SPEED` 且停在 `ENTERING`；方案 1 仍 P。8 组（scheme 8/1 × 极性 × IMU）PASS，`regression-after.log`；去掉强覆盖的基线退出 134（`regression-before.log`）。定向 `pose_turn_distance` 4×3794、`pose_node_authorization` 4×24302、`pose_exit_search` 16、`short_link_exit_capture` 12、`pose_clear_anchor`、`bottom_right_turn` 2×2826、`route_capacity` 8、`straight_gray_steer` 11486 全 PASS；`pio run` SUCCESS（默认方案 4 Flash54100/RAM11180；`-DROUTE_SCHEME_SELECT=8` 也编译通过 Flash53128/RAM11180）；`git diff --check` 通过。完整入口仍停既有 `test_hexagon.c:63`，`run_hexagon_entry_tests.sh` 在当前工作树也是既有红测（用改前 route.c 复跑仍失败），不能宣称全绿。
- 边界：**未烧录、未实车复测**。烧方案 8 后车必须放在环岛北侧 x=345、y≈110 并朝南再 START；放别处锚点仍不匹配，代码无法自动推断物理位置。环岛固定几何/打滑/IMU 漂移未验证；第 1 行 STOP 依赖底部 T 口 (345,220)。外部仿真器仍是固定 P 起点与 `h-π/2` 换算，未同步。

## 2026-11-11 PC13 蓝灯：上电/复位后陀螺仪初始化成功常亮

- 用户要求“上电或复位后，等待陀螺仪初始化，若初始化成功，PC13 蓝灯常亮”。本轮只改状态灯与相关文档/回归，未访问硬件、未烧录。
- 新增 `include/status_led.h` / `src/status_led.c`：`status_led_init()` 先预置**灭灯电平**再把 PC13 切成低速推挽输出（避免初始化瞬间闪灯，`Error_Handler` 路径也不会误亮）；`status_led_set_imu_init_result(bool)` 只在初始化阶段调用一次。`board_config.h` 新增 `STATUS_LED_PORT=GPIOC`、`STATUS_LED_PIN=GPIO_PIN_13`、`STATUS_LED_ACTIVE_LOW`（默认 1，低电平点亮，可用 `-D` 覆盖）。
- `src/main.c`：`sensor_gpio_init()` 之后 `status_led_init()`（熄灭），随后用既有 `mpu6050_init(&imu)` 的返回值并确认 `imu.ready` 后点亮；此后不再改引脚。灯仍只表示**上电/复位时**的初始化结果，运行中降级到编码器航向不会熄灭（当前帧可用看 `g_diagnostics.imu_ready`）；`MPU6050_ENABLED=0` 时保持熄灭。控制律、阈值、路径表、速度、编码器、`ControlDiagnostics` 布局均未改。
- 验证：新增 `test/test_status_led.c` + `run_status_led_tests.sh`（两极性 × ASan/UBSan，已入 `run_host_tests.sh`）：复位态不亮、输出模式前已写好灭灯电平且速度为 LOW、初始化期间熄灭、成功后常亮且重复调用不变、`false` 分支保持熄灭。`pio run` SUCCESS（Flash 53104 B / RAM 11180 B，RAM 不变）；`git diff --check` 通过；README 未使用引脚小节与状态图新增说明。完整 `run_host_tests.sh` 跑到新套件 PASS 后仍停既有 `test_hexagon.c:63`，不宣称全绿。
- 边界：未烧录、未实车确认核心板 PC13 LED 极性；若烧录后灯语义相反，把 `STATUS_LED_ACTIVE_LOW` 设为 0 后重编译，不要改初始化流程。证据 `docs/evidence/2026-11-11-status-led/`。

## 2026-11-10 Q13前短连接停车：前一弯到角搜索拒绝位置+3窄出口（最新）

- 用户报索引9 `{1,28,CUSTOM_TURN,80,-90,false,25,30,TURN_TRANSISTOR_STRAIGHT_CM}` 处停车。只读DAP halt→读→resume→detach→结束受管OpenOCD，未复位/烧录/写内存/START/操作电机，不检查固件一致性。读取了RAM和steps[8]/[9]指针指向的Flash常量表行，仅解释参数；未做Flash镜像转储/比较。证据 `docs/evidence/2026-11-10-q13-short-link-stop/`，读取时ELF和旧route.c已归档。IMG_1111.HEIC成功转换查看。
- 实停index8/EXECUTING/turn_exit_search，已左转约89.4°；STOP_ROUTE/EXIT_RECAPTURE，IMU正常、速度故障无、recoveries0。搜索39755ms/d1094.814→40510/d1106.690（755ms/11.876cm未到1200/12）；forward19.738579、lateral9.272799，30−max(7,lateral)−forward=0.988622<1触发停车。40405起mask0x70/valid/单区3路/position+3，被旧±2拒绝，未交给索引9。
- 仅route.c update_turn_exit_search对正跟踪且下一行short_link_cm>0的出口采用新JUNCTION_SHORT_LINK_EXIT_POSITION_LIMIT=3.0f（探头观测中心约±1.65cm）；每帧同时要求出口轴航向差≤原0.30rad、valid单区≤3路、邻接采样，连续3帧。普通search±2不变。1200ms/12cm、lead≤14、remaining<1先停（恰好1仍允许），投影/入口实速/控制律/表值全保留；不重走14cm、不加新硬件动作。
- 新test_short_link_exit_capture两极性12组ASan/UBSan PASS，真实128帧输入检查点重放第三帧40415交给9，remaining2.5190cm、航向差0.007449rad；合成续行2.5525cm后目标0/19.46向左。旧route.c对应6正向FAIL/6反例PASS，已入host入口；含左右镜像、无link/未tracking/无下一行、形状/采样/航向中断和期限/几何截止优先。相邻exit_search16、bottom_right2×2826、pose_node4×24302、bar_hold38 PASS。完整入口仍停既有test_hexagon.c:63，不宣称全绿；pio run SUCCESS Flash53776/RAM11180（+60B/结构体不变）。README两幅Mermaid与navigation同步、未渲染。
- 边界：仅从索引8已授权搜索检查点重放，不证明前面整圈。有效偏侧线不保证语义识别/实际横偏已消除，航向保持接管也不主动横向校正；Q13起转/出弯和入环仍需实车复测。未烧录、未实车复测、未改外部仿真器。

## 2026-11-10 方案1索引7右下角：左转未授权，单行段距275→265（最新）

- 用户报 `{5,28,CUSTOM_TURN,80,-90,false,275,0,TURN_RIGHT_ANGLE_STRAIGHT_CM}` 本应左转却右偏。按要求仅DAP只读halt→读→resume→detach→close，不检查固件一致性、不读/比较Flash、不复位/烧录/写内存/START/操作电机。证据 `docs/evidence/2026-11-10-bottom-right-left-turn/`，读取前ELF已保留。附件IMG_1110.HEIC本机未能打开，结论依据日志。
- 现场index7/FOLLOW/FAILURE_NONE，count6，navigation_recoveries=0；原点730.679443，角点d970.293396（进度239.613953），mask0x1f/position-3/CLEARING、目标28/28。旧门禁275−27.85=247.15，晚7.536 cm；角点被判通过而非执行左枢轴。最终LINE_STOP_LOST/GAP_HOLD，最后128帧81363–81998ms均raw255/line0、FOLLOW。短窗口不能重建整段右偏，不能说完整90°反向命令已被证实。
- 仅方案1索引7段距275→265（基于动作完成原点的实车标定值），门禁237.15，角点余量2.464；前节点205.564仍提前31.586 cm，只计数。不改负角、计数、速度、9cm接近、全局前瞻或控制律，不改其他方案/外部仿真器、不运行生成器。生成器仍会覆盖回275，需先复核全部手工表。段长影响该行及后续waypoint，沿本段方向移动10cm，后续环岛/整圈未验证。
- 新test_bottom_right_turn链接真实表/controller/灰度滤波/编码器，检查点从index7进度200、count4开始；两极性ASan/UBSan各2826 PASS，前节点不执行、角点授权、9.042cm后目标0/28向左。临时只回退265→275，两极性均在角点授权处失败（CLEARING/count6/28:28）。已入host入口。相关pose_turn_distance4×3794、pose_node4×24302、exit_search16、straight11486、bar_hold38 PASS；pio run SUCCESS（Flash53716/RAM11180）。完整入口仍停既有test_hexagon.c:63，不能宣称全绿。未烧录/未实车复测。
- 诊断纠正：当前turn_exit数组只有2个元素；历史文档以turn_exit[2]等越界垃圾值推断未执行并不成立。新诊断只依据有效状态/轨迹/计数，禁止继续读取数组越界。

## 2026-11-10 方案1第2行（135 cm、-90°）不转弯：角点节点被段距门禁判成过口（最新）

- 用户行 `{ 2, 28.0f, CUSTOM_TURN, 80, -90.0f,false, 135.0f, 0.0f, TURN_RIGHT_ANGLE_STRAIGHT_CM}` 报“转弯失败”，要求只读 DAP 日志（**不检查固件一致性**）并修复。本轮只读：openocd(DAP,1MHz)→gdb halt→读→resume→detach→close；**未复位、未烧录、未写内存、未请求 START、未操作电机、未读/比较 Flash**。证据 `docs/evidence/2026-11-10-row2-turn-gate/`（`turn-state.txt`、`read-diag.gdb`、`read-time.elf`、前后回归日志）。
- 现场：`LINE_STOPPED / LINE_STOP_LOST`，`state_before_stop=LINE_GAP_HOLD`，`ROUTE_FOLLOW / FAILURE_NONE`，`index=2`、`junctions_seen=3`、`origin_cm=510.646`、段进度 **141.745**（表内 135 已过）、`distance_cm=652.39`、`search_pending=true`、`candidate=none`、`heading_source=HEADING_IMU`。`turn_exit[2]` **未写入**（垃圾值）⇒ 索引 2 从未进入 EXECUTING。片上 `steps[0..5]` 与当前表逐字段一致（`-90`/135/`turn_approach_cm=9`），START 已接受。最后 128 帧（640 ms）全部 `raw=0xFF/line=0`（无任何线）、以约 18–20 cm/s 保持航向盲行；`reliable_age_ms=1785`、`route_phase_age_ms=1765` ⇒ 命中 2000 ms/30 cm 有界丢线窗口。
- 根因（源码 + 现场数字一致）：`route_target_ready()` = `d+ROUTE_GATE_LOOKAHEAD_CM-origin_cm>=segment_length_cm`，旧 `ROUTE_GATE_LOOKAHEAD_CM=GRAY_FORWARD_OFFSET_CM=24` ⇒ 门禁在 `510.646+135-24=621.65`；角点节点实际在 **d=620.28** 确认（`turn_trace` 最后一帧，`mask=0x1f`、`position=-3`、`route_state=CLEARING`、`d=620.279`），比门禁早 **1.37 cm** ⇒ 按 `passing_junction` 计数丢弃（`junctions_seen` 2→3），门禁随后才打开但角点横线已在杆后，**再无节点**；车越过角点进入 `v_55_dashed`(5/5 cm 虚线) 后 30 cm 全黑 → 丢线停车。旧设计余量只有约 1 cm（表长=几何−5 给 5 cm，但杆半跨 3.85 cm 未计）。
- 修复（`include/motion_config.h`）：新增 `GRAY_SENSOR_PITCH_CM=1.1f`、`GRAY_SENSOR_HALF_SPAN_CM=(3.5f*GRAY_SENSOR_PITCH_CM)`=3.85（与仿真 `map_data.ts` 的 ±0.55…±3.85 一致），`ROUTE_GATE_LOOKAHEAD_CM` 改为 `GRAY_FORWARD_OFFSET_CM + GRAY_SENSOR_HALF_SPAN_CM`（**27.85 cm**）。语义不变（正段距先达标 + 之后确认的灰度节点才授权，计数不提前放行），只是把“距离”挪到杆最外通道位置；本例复算门禁 617.80，余量 2.48 cm。枢轴位置不动：`turn_approach_cm` 从**节点确认**起算。未改表值、宏、控制律、阈值、速度、通过型计数/2 cm 去重、`search_pending`/制动包络。
- 回归：`test_pose_turn_distance.c` 新增 `test_corner_node_authorizes_before_probe_gate`（按本现场数字：135 cm 行、节点 109.2 cm 出现→确认约 109.6）。旧常量 `-DROUTE_GATE_LOOKAHEAD_CM=24.0f` 断言失败退出 134（`regression-before-lookahead24.log`）；新常量 4 配置 3794 项 PASS（`regression-after.log`，ASan/UBSan）。同时保留“门禁后 1 cm 必须授权”“比门禁再早 20 cm 仍只计数”“段前 40 cm 只计数”。
- 验证：`run_pose_turn_distance` 4×3794、`run_pose_node_authorization` 4×24302、`run_pose_exit_search` 16/16、`run_straight_gray_steer` 11486、`run_route_capacity` 8、`run_transverse_bar_hold` 34 全 PASS；`pio run` SUCCESS（Flash 53552 B / RAM 11180 B，常量改动不增 RAM）。完整 `run_host_tests.sh` 仍停在**既有** `test_hexagon.c:63`，不能宣称全绿。
- 边界：**未烧录、未实车复测**。本修复只保证角点不再被判过口，不保证整圈：出口残余偏差、枢轴蠕行（90° 约 10.5 cm，已计入 `origin_cm`）、`v_55_dashed` 段、以及 `turn_approach_cm`（普通 9/三极管 14/19）与逐行表长仍需实车复核。若烧录后“开始转弯但与出弯线平行偏移”，属枢轴起点/蠕行，不要再把门禁压回 24 cm 或改成计数优先。仿真器 `src/sim/config.ts` 的 `ROUTE_GATE_LOOKAHEAD_CM` 仍为 24，需单独同步并重建 `dist/`（本轮未改外部工程）。

## 2026-11-10 三极管正面横线：首帧锁航向直走、暂停灰度PID（最新）

- 用户反馈三极管正面横线后两个斜分支会把车继续带走（左侧分支直接偏航，右侧分支也让角度偏），明确要求“检测到正面一横就保持位姿走完设定距离、暂停PID”，并指出上一轮仅冻结 `turn_approaching` 的修改无效。本轮未访问硬件、未烧录。
- 缺口（只读审查）：上一轮只覆盖“节点已授权→EXECUTING接近段”。多发路径是 横线确认但正段距未达标→`passing_junction`→CLEARING（位姿2cm）→FOLLOW→单区域斜笔画→位置PID 重新接管；另有候选取消/侧别重建直接回FOLLOW，以及 `gray_is_component_pattern()` 不含全排`0xFF`（单区域宽线仅5~7路）无法充当首帧锁存。
- 实现：`RoutePlanner` 新增 `bar_hold_state`(NONE/PENDING/PASS/TARGET)、`bar_hold_index/origin_cm/heading_rad/ms/clear_count`、`bar_hold_complete`，对外只加 `route_bar_hold_active()`。适用行为 `turn_approach_cm>0` 且非圆弧/非显式短连接/LEFT|RIGHT|CUSTOM_TURN；**新建**锁存只允许 FOLLOW/CANDIDATE/passing CLEARING，判据为滤波后 `line_mask==0xFF`，不等节点确认；EXECUTING 只能维持已有保持，不能新建（已授权动作不会因后到横线重算距离或航向）。候选取消/侧变/非目标过口 → 只解绑（PENDING→PASS），继续直走、仍正常计一次数并走原2cm去重。只有“原横线候选连续确认且 `route_target_ready()` 为真”才 PENDING→TARGET，把首帧 d/h 传给 `begin_action()` 的 `turn_approach_origin_cm/entry_heading/action_start_heading`（确认前与BRAKING行程都计入）；旧非目标横线永久失去绑定，新目标不得借用。
- 控制：`line_follow.c` 在姿态FOLLOW分支之前新增统一保持分支，复位位置PID、锁存航向+`JUNCTION_YAW_DAMPING` 走 `straight_targets()`，最终双轮≤`min(base_speed,turn_speed,JUNCTION_SETTLE_SPEED_CM_S)`；位置/笔画方向/短暂居中/多区域/无线都不参与转向；BRAKING仍零输出优先。保持期间置 `abnormal`（不更新可靠线时间、不扩大丢线豁免），原2000ms/30cm丢线与入口时限照旧。
- 时限与重武装：`bar_hold_complete` 一次锁存，未完成时先查首帧总时限（`JUNCTION_APPROACH_TIMEOUT_MS`）再接受当帧到距——同帧到限必须先停车；已完成等待重新武装时不被迟到超时误停。连续横线不刷新窗口；走满后需连续3帧居中窄线(≤3路)才重新武装。START/RECOVERING/真正起枢轴/换行清除。
- 验证：新增 `test_transverse_bar_hold.c` + `run_transverse_bar_hold_tests.sh`（17用例×2极性，ASan/UBSan，已入 `run_host_tests.sh`）**34 PASS**；归档 `--before`（route/line_follow旧源码，头文件与其余依赖为工作树）**16 PASS/18 FAIL**（两种极性的 first_sample/early_pass/heading/bound_target/repeated_bar/cancelled_candidate/side_change/deadline/deadline_completion），日志 `docs/evidence/2026-11-10-transistor-bar-hold/{before.log,archived-before.log}`。`run_straight_gray_steer_tests.sh` 11486 PASS（其中“航向输入回零瞬间”旧断言改为允许滤波角速度阻尼衰减并要求最终收敛）；`run_pose_exit_search_tests.sh` 16组、`run_pose_turn_distance_tests.sh` 4×3790、`run_pose_node_authorization_tests.sh` 4×24302 PASS。完整入口仍停既有 `test_hexagon.c:63`，不能宣称全绿。`pio run` SUCCESS（Flash 53552 B / RAM 11180 B），`git diff --check` 通过，README 两幅 Mermaid 同步未渲染。
- 边界：未烧录、未实车复测。判据是滤波后全排 `0xFF`；实物横线若只覆盖4~7路仍会按普通巡线处理，需实测后改判据，不要放宽成任意宽线。保持期上限沿用28/表内turn_speed，若仍被推歪先查IMU航向漂移与该上限，不要恢复灰度PID纠偏。STOP/STRAIGHT/HEXAGON/圆弧/显式短连接分支未改；显式短连接仍用投影几何，其 `turn_approach_origin_cm` 不被横线里程覆盖。

## 2026-11-10 IMU 降级时 90° 过转到 ~105°：编码器估角系数 0.641→0.748（最新）

- 用户现场：同一条 `{1,28.0f,CUSTOM_TURN,80,90.0f,false,105.0f,0,TURN_RIGHT_ANGLE_STRAIGHT_CM}`，**有时车体正好 90°、有时约 105°**，怀疑 IMU 初始化失败，要求检查并修复编码器估角算法。本轮只改“轮差→航向”的换算系数与文档/回归，未访问硬件、未烧录。
- 根因：两个分支控制律完全相同，只差航向来源。IMU 正常时 `turn` 是 MPU6050 实测相对航向；IMU 初始化失败/失效后 `heading_source=HEADING_ENCODER`，`turn=(Δl−Δr)/WHEEL_TRACK_CM×ODOMETRY_HEADING_SCALE`（`src/odometry.c:82`）。所以“估角 90°、车体 105°”只能是估角只有真值的 `90/105=0.857`。`ODOMETRY_HEADING_SCALE=0.641` 来自 2026-11-07 一次**单点目测**（估角 90.05°、目测实际≈75°），与本次差分实测矛盾；2026-11-08 审计（`docs/analysis/2026-11-08-stability/01-hardware-io.md:502`）本就标注它“单点目测、IMU 失效后转向角系统性偏小”，即本次现象。
- 修正：`include/motion_config.h` `ODOMETRY_HEADING_SCALE` **0.641f→0.748f**，`新系数=旧系数×实测/命令=0.641×105/90≈0.748`（等价于真实打滑增益：轮差只有约 75% 变成车体转角）。注释补现场标定步骤：读 `turn_exit[i].handoff_turn_rad` + 量车体实际角 → `新系数=当前系数×A/(handoff×180/π)`，合理区间 0.65~0.85。未改 `WHEEL_TRACK_CM`、距离系数、控制律、门限、路径表；IMU 正常时该系数不参与。
- 回归：新增 `test/test_encoder_heading_scale.c` + `run_encoder_heading_scale_tests.sh`（已入 `run_host_tests.sh`）。显式车体真值模型：轮速一阶跟随 τ=40 ms、计数由轮程量化、**车体真实转角=0.748×(Δl−Δr)/track**；同一条 90° 行分别跑 IMU 与首帧即 `imu_valid=false` 的编码器轨迹，要求 IMU 交棒角≈90°−`ROUTE_WAYPOINT_EXIT_ANGLE_RAD`(6.9°)±3°、两条轨迹交棒角差 ≤4°、编码器交棒角 <90°、左右符号正确，并卡住系数与实测打滑增益之差 ≤0.06。旧 0.641：左转 IMU 82.0°/编码器 **95.8°**，差 13.8° → 失败（`docs/evidence/2026-11-10-encoder-heading-scale/regression-before-0.641.log`）；0.748：82.0°/82.0° → PASS 18103 项。修复后交棒角 82° 而非 90° 是设计（0.12 rad 提前交棒，剩余 ~7° 由离口灰度位置 PID 吃掉，IMU 分支实测正好 90° 即证据）。
- 验证：`sh test/run_encoder_heading_scale_tests.sh` PASS；`pio run` SUCCESS（Flash 52884 B / RAM 11160 B）；复跑 `run_straight_gray_steer_tests`(11502)、`run_pose_turn_distance_tests`(四配置)、`run_pose_exit_search_tests`(16 组)、`run_pose_node_authorization_tests`、`run_route_capacity_tests`、`run_timing_guard_tests` 全 PASS。`sh test/run_host_tests.sh` 跑到新套件 PASS，聚合仍停在**既有** `test_hexagon.c:63`，不能宣称完整主机套件通过。
- 边界：**未烧录、未实车复测**；0.748 由一次差分实测反推，非量角器标定值，地面/胎压/电压会改变打滑增益，改后应复测同一条 90° 行并重算。外部仿真器 `src/sim/config.ts` 仍为 0.641（该仓库有未提交改动，本轮未触碰），C/TS 同名常量一致性需单独同步并重建 `dist/`。该系数同时影响位姿 x/y 积分：对枢轴可忽略，对 `corner_arc_enabled=true` 的滚动圆弧行更直接（`arc_diff_cm_s=v·track/(2R)` 是几何差速，打滑让实际曲率变小）——当前表内圆弧行全为 false，将来启用要另标一轮，别把 0.748 直接除进差速。若仍偏，先查 `WHEEL_TRACK_CM`(14 cm 用户给)/`ODOMETRY_DISTANCE_SCALE`(1.0 无负载实测) 再动此系数。

## 2026-11-10 185 cm距离优先确认 + 到角后有界出口搜索（最新）

- 用户更新方案1前四行，并明确索引3 `{3,28,CUSTOM_TURN,80,90,false,185,0,TURN_TRANSISTOR_STRAIGHT_CM+5}` 必须距离先达标、再由下一个确认节点授权，计数3不能提前放行。route_target_ready未改（与本轮归档逐字一致），沿用探头基准=车轴段进度+24cm；表值和19cm接近保留，不运行生成器/仿真器。
- 两次只读DAP现场（halt→读→resume→detach，无复位/写变量/烧录/Flash比较）：均index3/count6进入EXECUTING，转出约+90.45°后EXIT_RECAPTURE。第二次授权进度175.95cm，接近后194.99cm起转；出口投影已50.42cm、侧移9.04cm，下一行30cm短连接剩余−29.46cm。不能据此说“从未右转”；也没有前五个节点完整历史证明实物目标何时识别。证据与读取时ELF/SRAM见docs/evidence/2026-11-10-count3-no-right/。
- 修复源码可复现的独立缺口：pose普通非arc±90°枢轴在旧近角点出口未命中且已转满角时，进入EXECUTING内部turn_exit_search；索引保留、不伪造出口、不盲授权短连接。冻结灰度PID，以目标出口航向+角速阻尼直行，最终双轮≤min(turn_speed,16)。搜索后连续3帧居中单区≤3路才交原enter_clear；1200ms/12cm先到停车且截止先于恢复帧。原动作超时限制搜索开始前，已搜索独立预算不刷新；短连接投影含搜索行程、空间不足仍停车。START清标记。近角点旧出口、非90°、arc、HEXAGON、gray-only保持。
- 验证：新增ASan/UBSan8组×2极性16组PASS；归档旧route/controller（其余依赖为工作树）授权2组PASS、搜索14组FAIL。pose_turn_distance四配置各3790、straight_gray_steer11502、pose_node四配置各24302等PASS。完整入口仍停既有test_hexagon.c:63，不能宣称全绿。pio run SUCCESS（Flash52884 B/RAM11160 B），diff检查通过；README两幅Mermaid同步未渲染。修复后未上板/未烧录；不保证预期物理节点已正确触发或整圈成功。

## 2026-11-10 三极管横线后按航向直走，非90°也使用表内距离（最新）

- 用户给行 `{2,28,CUSTOM_TURN,80,-110,false,135,0,TURN_RIGHT_ANGLE_STRAIGHT_CM+5}`，明确横线让灰度全排识别后，应保持位姿直走设定距离，不应跟随三极管笔画。沿用“先不要写仿真”，未访问硬件、未烧录。
- 根因：`begin_action()` 的 `turn_approaching` 原先仅允许±90°，导致非90°即使第9列为正也跳过直走。新增回归在旧代码分别失败于 `turn_approaching` 和“确认后行程>=设定距离”；修复为普通转弯配置正值即可接近，零值保持旧语义，圆弧/HEXAGON/STRAIGHT/STOP不新增接近阶段。
- 直走沿用 `line_follow.c` 原有 `straight_targets()` + `action_start_heading` 航向反馈，灰度PID始终复位，灰度偏侧/全排/多区域/无线不参与转向；BRAKING后的航向基准现在保留确认节点时的入口航向。按编码器里程走满后才执行表内角度，不新增盲节点授权。
- 用户当前宏为9/14 cm，保留；方案1第1行用户已改引用三极管宏，保留；第2行按用户给定改为 -110°、第9列保留普通宏+5（当前14 cm）。未运行生成器，避免覆盖手工表或写入仿真；生成脚本已支持非90°字段。
- 验证：`run_pose_turn_distance_tests.sh` 四配置各3790项PASS；`run_straight_gray_steer_tests.sh` 11502项PASS（左右±110°、横线全排确认后14cm航向保持、偏侧笔画/多区域/无线不纠偏、航向偏离仍回正）；均ASan/UBSan。`pio run` SUCCESS（Flash52316 B / RAM11160 B）。未重跑完整主机套件，未验证实车偏移是否消除。

## 2026-11-10 路径表配置转弯前直走总距离（最新）

- 用户要求在 `route_table.c` define：普通直角 4 cm、三极管 6 cm，随后明确“先不要写仿真了”。本轮只改固件及生成脚本/文档，未修改外部仿真器、未访问硬件、未烧录。
- `RouteStep` 第 9 列由追加量 `pivot_lead_cm` 改为总量 `turn_approach_cm`；`route_table.c` 定义 `TURN_RIGHT_ANGLE_STRAIGHT_CM=4.0f` / `TURN_TRANSISTOR_STRAIGHT_CM=6.0f`，方案 0–7 活动转弯行引用对应宏。Q11 在方案 2/6 是转弯角点，标为三极管；仅经过的三极管不改变该行出口类型。
- 正值直接作为灰度路口确认后的直走总距离，包含入口 BRAKING 行程，不叠加 `TURN_PIVOT_APPROACH_CM`，不被位姿 late 缩短。0 为旧表兼容值，保留全局接近距离。显式短连接仍按原几何投影定位；STOP/STRAIGHT/HEXAGON 不使用此列。负值/非有限值判表非法。
- 生成脚本已更新新列/宏，未运行生成（保留当前手工表值，也不写仿真）。仿真器仍是旧追加量语义，后续同步时需连类型、解析器、执行逻辑和内嵌表一并更新。
- 验证：`run_pose_turn_distance_tests.sh` 四配置各 2146 项 PASS（ASan/UBSan，左右镜像、4/6 cm、入口减速行程计入、位姿 late 不缩短）；`pio run` SUCCESS（Flash 52276 B / RAM 11160 B）；`git diff --check` 通过。未重跑完整主机套件，不宣称完整套件通过；未实车验证。

## 2026-11-10 A：段距门禁改按探头里程 + 圆枢轴接近 17 cm（最新）

- 用户先报“`{1,28,CUSTOM_TURN,80,90,true,50,0}` 不转弯”，随后要求“圆弧开关全部改成 false”，并提出三极管斜线问题；本轮按用户批准的 **方案 A** 实施，未烧录。
- **授权根因（两次实车读数一致）**：8 路杆在轮轴前 24 cm，角点总是先被探头看到；但 `route_target_ready()` 只按轮轴里程算 `d-origin_cm>=segment_length`，于是目标角点在门禁前约 24 cm 就确认、并按 `passing_junction` 计数丢弃，动作永不授权。第 1 行：`junctions_seen=0`、门禁 d=180.36 比丢线晚约 23 cm；第 0 行：角点节点在 d=86.7 被当成过口（`turn_exit[0].valid=false`、`turn_trace` 只有 `state=3` CLEARING，没有一次 EXECUTING），车直线冲出赛道、30 cm 盲行后 `LINE_STOP_LOST`。
- **A 实现**：`include/motion_config.h` 新增 `ROUTE_GATE_LOOKAHEAD_CM`（默认 = `GRAY_FORWARD_OFFSET_CM`，设 0 恢复旧判据），`src/route.c:route_target_ready()` 改为 `d + ROUTE_GATE_LOOKAHEAD_CM - origin_cm >= segment_length`；仿真 `config.ts`/`route.ts` 1:1。语义仍是“距离先达标 + 确认的灰度节点才能授权”，只是把里程量在探头位置。
- **同时纠正错误记录**：2026-11-08“起转延迟 17→10 cm”那条写的是“用户要求”，**用户 2026-11-10 明确否认**；`TURN_PIVOT_APPROACH_CM` 已恢复几何推导值 `GRAY_FORWARD_OFFSET_CM - WHEEL_TRACK_CM/2 = 24-7 = 17 cm`，代码注释与 AGENTS 旧条同步更正。
- **三极管斜线（用户新增需求）**：`RouteStep` 新增第 9 列 `pivot_lead_cm`，叠加在“检测到路口之后还要多走”的里程上；由 `test/sync_new_track_routes.py` 按“角点是否落在三极管坐标”自动标注。仿真 `map_data.ts` 的 7 个三极管里 Q4/Q6/Q13/Q16/Q18/Q22 恰在角点、Q11(150,170) 在直段（不标注），取值 **4.0 cm**（V 形斜臂沿导线提前约 3.5~4.9 cm）。C 端在 `src/route.c` 普通/短连接三处枢轴接近距离里生效。
- **圆弧开关全部 false**：方案 0–7 全表 `corner_arc_enabled=false`（仿真内嵌表同步）；生成器 `arc_flag()` 改为恒 false，避免重跑又变回去；内嵌表默认方案仍为 0（`firmware_sync.test.ts` 约定）。
- 验证：`pio run` SUCCESS（Flash 52224 B / RAM 11160 B）；主机套件仍停在**既有**红测 `test_hexagon.c:63`（不涉及 HEXAGON 枢轴），其余含 `pose_node_authorization` 4×24302、`pose_turn_distance` 4×1022 全 PASS；新增回归 `test_corner_node_authorizes_at_bar`（角点节点在旧门禁前 1 cm 必须授权；提前 40 cm 仍只计数）与 `test_transistor_pivot_lead`（+4 cm 确实把起转推后 3.0~4.8 cm，回退新列即失败）。仿真 `tsc` 通过，`firmware_sync`/`pivot_lead` PASS，`firmware_parity` 逐帧 FSM/轮速一致。
- 仿真整圈：方案 1 从“卡在 index 0”变为 **index 0→2 都转过**，但仍在 index 2 失败（位姿 (79.2,141.2)，x=55 那一侧偏东约 24 cm，`ROUTE_FAILURE_NONE`）。**未完成整圈、未烧录、未实车复测。** 下一步应在仿真里定枢轴出口残余偏差（起转点已按 track/2 改到角点前 7 cm，实测仍差 24 cm，说明出口/离口段还需一轮标定），再上板。
- 夹具同步：`test_pose_node_authorization.c` 与仿真 `distance_node.test.ts` 里写死 50/105 cm 门禁的两处断言改为按 `ROUTE_GATE_LOOKAHEAD_CM` 表达（契约不变，只换基准）。

## 2026-11-10 方案 1 第 1 行不转弯：授权从未发生

- 用户报“本该执行 `{1, 28.0f, CUSTOM_TURN, 80, 90.0f, true, 50.0f, 0.0f}` 但不转弯”。本轮**只读 DAP 诊断**（halt→读→resume→detach），未复位、未烧录、未写内存、未操作电机，**未比对 flash 与本地 bin**（用户要求）；固件源码/表/参数未改。原始 dump 与结论：`docs/evidence/2026-11-10-route-row1-no-turn/`。
- 片上 `steps[1]` 与用户行逐字段相同（0～7 行 = 方案 1 表），START 只 1 次 → 不是旧构建/表不符。现场：`LINE_STOPPED/LINE_STOP_LOST`、`ROUTE_FOLLOW/FAILURE_NONE`、`index=1`、**`junctions_seen=0`**、`origin_cm=130.36`、停车 d=188.21（进度 **57.85 > 50**、`search_pending=true`、base 43.9≈搜口限速）。
- 最后 128 周期（640 ms）每一帧都是 `raw=0xFF/line=0x00`（整杆全黑＝无线），双轮 44～46 cm/s 盲行；最后可靠线在 705 ms 前（d≈157.6，进度≈27）。命中 `POSE_BOUNDED_LOSS_MS/CM = 2000/30` ⇒ 30 cm 有界丢线到限停车，不是路口超时/速度/几何故障。
- 根因：**该行从未被授权**（`turn_approaching=false`、`arc_active=false`、`candidate=0`）。`route_target_ready()`（`src/route.c:620`）要求 `d-origin_cm≥50` 且必须有确认的灰度节点；门禁点 d=180.36 比丢线晚约 23 cm，打开时杆下已无线可确认。
- 结构性冲突（第 0 行转得完美也会撞上）：杆前伸 24 cm ⇒ 角点 K=(55,0) 的灰度窗口在车轴 x≈31（进度≈22）；此时即便确认节点，`passing_junction=!route_target_ready(...)`（`src/route.c:903`）也只按“通过型”计数、不授权。`origin_cm` 取上一动作交棒点（出弯切点 x≈13），故 50 cm 门禁落在 **x≈63（角点后 8 cm）**，比灰度窗口晚约 32 cm 车轴行程；滚动圆弧本应在 E=K−R·u（x=42，进度≈33）起转，门禁也已晚于 E。
- 第 0 行另有独立问题：`turn_exit[0]` 的 `line_confirmed_exit=false`、`clearing_mask=handoff_mask=0`、`handoff_turn_rad=1.708`（目标 1.571）⇒ 纯位姿交棒、过转约 10°，CLEARING（mask=0）仍给 11/40 右转差速再推 4.5°，随后段内一直离线。
- 旁证：停车后滑行 9 cm，灰度变 `line_mask=0xFF`（整杆全白）＝杆停在 x=95 竖线上，与 x=55…95 之间 y=0 无导线的表内几何一致。该现场与仿真器同型：2026-11-10 授权规则同步后，方案 1 完赛检查卡在第 0 项 FOLLOW、(0.1,−7.9)、未确认灰度路口。
- 未证明：未比对 flash；丢线瞬间真实横偏只有编码器/IMU 位姿估计；第 0 行过转是打滑还是 80 cm/s 入弯过快未定。**未烧录、未实车复测。** 可选修法（A 仅圆弧行恢复前杆到 E 授权／B 圆弧行段距再减 R／C 锁存末节点待段距／D 先修第 0 行离口）已在证据 README §8 列出，等用户决定，本轮未改。

## 2026-11-10 DAP 无法烧录：探针已枚举但字符串描述符 stall

- 用户报“DAP 无法烧录”。本轮只做主机端只读诊断 + 一条工具改进；未烧录、未复位、未写内存、未操作电机，固件源码/路径表/参数未改。
- 结论：不是端口占用也不是 OpenOCD 配置问题。ps 无 openocd/pyocd/gdb，3333/4444/6666 全空闲；ioreg 能看到 CMSIS-DAP（0x0d28:0x0204，bcdDevice 0x0202，serial CH570RF0002，vendor string WCH，挂在 VIA Labs USB2.0 Hub 之后），但 libusb 对 EP0 的 serial/product/interface 三类字符串请求全部 Pipe error，OpenOCD 因此报 unable to find a matching CMSIS-DAP device。
- 与后端、速度、序列号无关，均复现：usb_bulk / hid（无 HID 接口，预期失败）/ adapter speed 500·1000 / adapter serial CH570RF0002。system_profiler SPUSBDataType 完全不列出该设备，只有 ioreg 的枚举缓存字符串 ⇒ 枚举之后才失效。
- 判定为探针固件/USB 链路状态，而非主机软件：典型成因为两级 hub/扩展坞供电不足、线材或非数据线、目标板 3.3V/5V 侧短路或过流、或上一轮烧录后 WCH-Link/DAPLink 固件异常。
- 改动：tools/free_dap.sh 的 verify_probe() 新增 Pipe error / could not read ... string 分支，直接输出上述判定与 4 步排查（退出码 5），不再笼统提示“检查 USB 线”。sh -n 通过，--check 实测输出新分支。
- 待用户执行：拔插探针并直插 Mac 口 → free_dap.sh --check 看到 Interface ready → pio run -t upload；仍 Pipe error 则换线/断开目标板排针/换口，全部口都这样则是探针固件需恢复。
- 证据：docs/evidence/2026-11-10-dap-upload/README.md。

## 2026-11-10 位姿不再否决可见窄线（换赛道第 1 条，最新）

- 用户先要求审查换赛道硬编码，再明确“只修改第一条”。本轮只改这条控制判据；路线数值、阈值、转弯几何、授权规则均未动；未访问硬件、未烧录。
- 改动：`src/line_follow.c:gray_plausible()` 删除 `expected=-pose_cross/0.55` + 4 权重带宽的否决，改为**单区域窄线一律可信**；位姿只否决 `!route_is_narrow_line()`（宽线/多区域/空心图形/无线）。`JUNCTION_POSE_GRAY_SPREAD` 停用（保留常量与仿真器同名对应），头文件与 README 同步。
- 动机与实测：表内没有动作的折线在 24 cm 前视杆上是“线滑到边沿”（3 路、position ±5），旧规则把它判不可信→按位姿直行。探针：position=+4 差速 17.0、+5 差速 0.00 进 `LINE_GAP_HOLD`，之后 **35.1 cm 丢线 `LINE_STOP_LOST`**。修复后弯道序列 +5→+4→+3→+2→+1→0 全程 TRACKING、最大差速 23.1 cm/s、未停车。
- 回归：`test/test_straight_gray_steer.c` 新增第 5 组（左右镜像贴边窄线，要求 TRACKING、|差速|≥3 且符号正确、索引不推进）；回退本改动后在第 230 行 `follow.state==LINE_TRACKING` 断言失败。该套件 10030 项 PASS。
- 验证：`pio run` SUCCESS（Flash 51052 B / RAM 11160 B，比上轮少 112 B）。主机套件仍停在既有 `test_hexagon.c:63`（旧夹具与新授权冲突，非本轮）；`hexagon_entry` 只编译 route.c、`short_link` 只编译 route.c、`maneuver_loss`/`total_distance`/`pass_heading` 走 `POSE_NAV_ENABLED=0`（该分支新旧两版 `gray_plausible` 都恒为 true，且用 HEAD 控制器复跑 `pass_heading` 同样失败）→ 均为既有红测。
- 边界：印刷笔画/环岛斜边若只露 1~3 路会被短暂当作线跟随（元件窗口/出口证据未改）。HEXAGON 动作内部走独立多边形 FSM，不受影响；风险集中在进环前/出环后的普通直段。若实车被带入环岛斜边，应做“按行标记是否允许贴边跟随”，不要恢复全局位姿否决。未烧录、未实车复测。

## 2026-11-10 换赛道硬编码审查 + 表行数上限修复（最新）

- 用户问“还有没有死板问题，换一个赛道就可能出错”。本轮=**审查 + 一条修复**；未改控制律、阈值、路线数值；未访问硬件、未烧录。
- 修复：`ROUTE_MAX_STEPS` 32→**64**；`src/route.c:route_init` 增加 `count<=ROUTE_MAX_STEPS`。旧实现只在 `pose_valid` 里比较上限，表超限时仍判合法但位姿导航（滚动圆弧、弯前包络、环岛校验、位姿横偏回线）被**静默**关闭。主机实测旧实现 33 行表 `valid=1 pose_mode=0`；新回归在旧实现下 `pose_nav_alive(33)` 断言失败。
- 新增 `test/test_route_capacity.c` + `run_route_capacity_tests.sh`（4 配置各 8 项 PASS），已入 `run_host_tests.sh`。
- 审查发现的未修硬编码（README “更换赛道移植清单”有完整表）：
  1. **非表内动作的折线会被位姿否决**（最高风险）：**同日已修**，见上一条。
  2. 段距达成立即 `search_pending` 把基础速度封到入口上限，直到路口出现 → 距离设短就长距离低速爬行。
  3. `route_start()` 的 waypoint 链是累加的：单行段距改动会平移其后所有角点，影响弯前包络/圆弧/环岛。
  4. 起点位姿、六边形圆心/边长/角度、`CORNER_ARC_RADIUS_CM=13`、路口确认窗口（3 帧/0.1 cm、100 ms、1.5 cm/250 ms、2 cm 去重）都是当前赛道的绝对值。
  5. 死常量 `ROUTE_WAYPOINT_CONFIRM_CM/MAX_PASSED_LAG/FALLBACK/RING_CONFIRM`、`JUNCTION_APPROACH_SPEED_CM_S`、`JUNCTION_SEARCH_MAX_CM` 已无引用（头文件标注停用）；`JUNCTION_POSE_GRAY_SPREAD` 旧注释与代码不符，已改正。
- 验证：`pio run` SUCCESS（Flash 51164 B / RAM 11160 B，+256 B 来自 waypoint 数组）；`git diff --check` 通过；主机套件跑到既有 `test_hexagon.c:63` 夹具（仍旧红，与本轮无关）为止全 PASS。仿真器无对应行数常量（TS 无固定数组），本轮不需要同步。

## 2026-11-10 普通转弯必须距离达标且确认灰度路口（最新，优先于历史位姿交棒）

- 用户给定普通调试行 `{2,20,CUSTOM_TURN,50,90,false,50,0}`，反馈圆弧 true/false 都在直线上提前转弯；明确本次不是短连接。修复后用户反馈“效果很好”，随后要求同步仿真器。
- `src/route.c` 删除 FOLLOW 中前杆到 waypoint／距离 fallback 独立授权。普通行正段距必须先达到，再由确认的灰度节点授权；计数不能提前放行。距离0保留计数授权。灰度确认后的旧 pose_matches 取消，防止错过表内角点后否决下一个真实路口。
- 用户路线数值、短连接流程、转弯控制律、入口轮速门禁、丢线及其他保护均保持。前伸24 cm不再单独授权普通动作。
- 回归：精确用户行 arc off/on，完整控制器走过80 cm仍 TRACKING、轮目标差近0，后续灰度路口才 EXECUTING；route级直线至250 cm不动作，距离前节点只通过，距离后节点可在漂移位姿下授权。旧route.c在新回归 no_blind_turn 失败；当前 straight_gray_steer 10004项、pose_node四配置各24302项、pose_turn_distance四配置各1014项通过（ASan/UBSan）。pose_node已加入默认入口。
- `pio run` SUCCESS：Flash51160 B / RAM10904 B；diff检查通过。完整主机套件当前停在 test_hexagon.c:63：旧夹具仅以位姿+窄线、里程0期待入环，与新授权冲突，未为全绿回退授权规则；不能宣称完整主机全绿。
- 仿真器 `/Users/zhendong/Documents/stm32car_simulator` 已同步 route.ts 授权；内嵌表方案0两行及方案0–7活动字段与固件一致，默认选0；190个同名有效数值常量一致，无额外调参；line_follow.ts原有全黑保护保留。tsc/build、定向授权与firmware_sync通过，dist已重建。
- 仿真默认npm test和正常parity的方案1完赛检查失败：第0项仍FOLLOW、位置约(0.1,-7.9)，未确认灰度路口；后续方案未执行。parity:legacy（不要求完赛）方案0–7相同输入回放全一致，最大目标差约0.0002 cm/s。不得把后者说成整圈完赛。正式路线仍需在新授权下复核几何/触发。
- 本轮未访问硬件、未烧录；“效果很好”为用户实车反馈，并非助手独立实测。

## 2026-11-10 位姿模式全黑不再豁免丢线停车（当前最新，优先于下方历史记录）

- 背景：用户要求审查固件、降低出错率（漏元件罚 30 s、离线会提前结束比赛）。本轮为**纯审查 + 一条修复**，
  未访问硬件、未烧录、未操作电机；所有速度/容差数字来自仿真器回放（**非实车**）。
- 缺陷：`src/line_follow.c` 位姿直行分支只在 `|pose_cross_cm| > ROUTE_WAYPOINT_GATE_CM`(12 cm) 时
  置 `abnormal`，而 `gray_loss_expired`（丢线 2000 ms/30 cm 停车）**要求 `abnormal` 为前提**。
  于是 8 路全黑、位姿仍自认在线段上（cross≈0 或 cross 无效）时，`abnormal` 永不置位 →
  丢线保护整段失效，车按航向以巡航速度一直开。主机复现：理想直行 + 全黑 600 帧，行驶 34 cm
  且 `abnormal=false`、不停车；仿真实车回放里同样表现为长距离盲行。**这是唯一"必然导致比赛提前结束"的缺陷。**
- 修复：`obs.line_mask==0U` 时**无条件 arm** 有界丢线窗口（原 `pose_cross>gate` 条件保留为并集）。
  C/TS 1:1（`src/line_follow.c` 与仿真器 `src/sim/line_follow.ts`），未改任何阈值/控制律/参数。
- 回归：`test/test_straight_gray_steer.c` 新增第 4 组（396 项，含旧实现对照——回退本次改动后
  在 `armed` 断言失败）。窗口是"时间或距离先到"，实测 2000 ms 时走 31.5 cm 后 `LINE_STOP_LOST`。
- 验证：`pio run` SUCCESS（Flash 51924 B / RAM 10904 B）；主机套件跑到既有红测 `test_motor_hal`
  （电机极性夹具，改动前即红）为止全 PASS；仿真 `run.mjs` **52 PASS**（方案1 仍 72.4 s、27/27 元件）；
  `firmware_parity.mjs` 七组全 PASS；`dist/` 已重建。**未烧录、未实车复测。**
- 边界与后续（本轮审查发现，**未修**）：
  1. **默认编译的是方案 0 调试表**（`src/route_table.c:14-16` 默认 0，`platformio.ini` 无 `-D` 覆盖），
     直接烧录只跑 4.2 s。比赛前必须选定正式方案并覆盖。
  2. **位姿横向对位容差仅 ±2 cm**：仿真实测横向偏 3 cm 或纵向偏 4 cm 就整圈失败
     （失败点为 `ROUTE_FAILURE_EXIT_LOST`，多发生在环岛）。START 只对齐 IMU 航向、不对齐 x/y。
  3. **元件覆盖余量不足**：按 6 cm 门槛复核，方案 2 的 r26 最近 27.6 cm、方案 4 的 r14 最近 25.8 cm
     —— 都会罚 30 s。提速前应先复核这两处几何。
  4. 速度项：`JUNCTION_SETTLE_SPEED_CM_S` 28→40→60 与 `TARGET_RISE_CM_S2` 400→800
     **完赛时间均不变**（瓶颈在转弯几何/出口证据，不在速度上限）；`CORNER_ARC_SPEED_CM_S=45`
     是物理上限（实测改 60 直接失败），**不要动**。
  5. 死代码：`JUNCTION_APPROACH_SPEED_CM_S` 0 处引用；`g_diagnostics.route_recovery_window_*` 恒为 0。

## 2026-11-09 23:3x 转弯点改由表内段距决定 + 非 90° 自定义角必须转到设定角

- 用户实车（方案 0，调试表第 0/1 行 62°/122° 自定义角、`arc=false`）：“未达距离就转弯 / 没检测到
  路口就转弯，无论距离设置多少都在那里转弯”，随后“已修复，但是转弯未达到设定角度”。
- **DAP 只读现场（22:52，未复位/未烧录/未写内存/未操作电机）**：新增 `tools/read_route_state.sh`
  + `tools/read-route-state.gdb`（openocd 前台受管、gdb halt→读→resume→detach、无孤儿）。
  探针正常，但 **板上镜像 ≠ 当时本地构建**（`cmp` 从 0x4 起即不同、0x3000–0xC000 整片不同，
  0xCDF0 后才 0xFF；sha256 也不等于 calib/其它工程 bin）→ 用本地 ELF 解释 RAM 全是垃圾值
  （`state=LINE_IDLE`、`control_count=1`、`distance≈4e-45`、`navigation_trace.next=6784`）。
  改为直接解码 flash 里的路线表：0xC4D8 起 3×32 B + `route_count=3`，内容 = 当时调试表
  （第 0 行角度 122°）→ **板上是旧构建；改表后必须重新 upload，否则怎么设都在同一点转**。
- 代码根因（两条叠加）：
  1. 位姿交棒只按 24 cm 前杆判“前杆压到 waypoint”就 `accept_target`，车轴离角点还有 ~24 cm，
     且**不需要任何灰度节点**；没有接近段的动作（非 90° CUSTOM_TURN、STOP）交棒即动作 →
     车轴在角点前 ~24 cm 起转（主机复现：seg=62、62°、arc=0 时 d=40.8 cm 就 EXECUTING）。
  2. `route_target_ready` 是“计数 OR 距离”，灰度节点一确认就 `passing_junction=false` 直接起转，
     表内距离不生效。
  3. 距离门禁生效后暴露：`ROUTE_WAYPOINT_EXIT_CM=14`+`ROUTE_WAYPOINT_EXIT_ANGLE_RAD=0.12` 的
     位姿提前退出只适用于普通直角；枢轴改到角点前 5 cm 后车轴一直在 14 cm 窗口内，
     `turn>=target-0.12` 立即交棒 → 设 62° 只转 55.3°、122° 只转 115.1°（主机复现）。
- 改动（C/TS 1:1）：
  - `src/route.c` 位姿交棒加 `immediate_action` 距离门禁：**只有非 90° CUSTOM_TURN** 必须先走满
    `segment_length_cm`（表=几何−5）；滚动圆弧（切点 E=K−R·u）与 90° 枢轴（有
    `TURN_PIVOT_APPROACH_CM`）保持前杆提前量；STOP/LEFT/RIGHT/HEXAGON 不变。
  - 灰度 `passing_junction` 加同一门禁（**仅位姿模式**、非 HEXAGON/STRAIGHT）：距离未到的节点
    只按“通过型节点”计数，不授权动作；纯灰度模式保留原计数容错。
  - 位姿提前退出加 `pose_ordinary_exit`：非 90° 自定义角不再吃 0.12 rad，必须转到目标角。
  - 新增 `test/test_pose_turn_distance.c` + `run_pose_turn_distance_tests.sh`（接入
    `run_host_tests.sh`，4 组极性/IMU 各 143 项）：无灰度时 20/62/120 cm 段的起转点=段距；
    弧线/90° 仍按前杆交棒；段距前的真实灰度节点只计通过；62°/122°/镜像 62° 实际转出角=设定角。
- 验证：`pio run` SUCCESS（Flash 51864 B / RAM 10904 B）；主机套件跑到既有红测
  `test_motor_hal`（极性夹具）为止前全 PASS；仿真 `node tests/run.mjs` **52 PASS**、
  `firmware_parity.mjs` **七组全 PASS**（scheme 4 曾因门禁误含 STRAIGHT 行卡在 index 10，
  豁免 STRAIGHT/HEXAGON 后恢复完赛）、`dist/` 已重建。**未烧录、未实车复测**。
- **追加（23:5x 现场读数，修“不达设定角”）**：用新增 `tools/read_turn_state.sh`
  （`tools/read-turn-state.gdb`，只读 halt→读→resume）读到失败运行的 `follow.turn_trace`：
  枢轴确实到过 turn_rad 1.07–1.14 rad（61–65°），但**全程 mask=0**，路由因灰度退出条件
  `exit=narrow&&中心` 出不了 EXECUTING，随后反向拧到 turn_rad=-3.716 rad、EXIT_LOST 停车。
  即第三条根因：8 路杆在车轴前 24 cm，枢轴扫不到线时“到角也不交棒”。修复：位姿出口按动作
  给角度余量——直角维持 0.12 rad；**非 90° 自定义角 0.02 rad 且不要求灰度出口线**，转到设定角
  即交棒，CLEARING/重捕线接手。回归加“枢轴全程 mask=0 / 有居中窄线”两种情形（62°/122°/镜像
  均落在设定角 ±1°，4 组×146 项 PASS）；`pio run` SUCCESS（Flash 51868 B / RAM 10904 B）；
  仿真 52 PASS、parity 七组全 PASS、`dist/` 重建。**仍未烧录**。
- **追加（2026-11-10 00:0x，“角度到了但位置提前/出弯平行丢线”）**：现场二次读数
  `actual_turn_rad=1.083`（62° 已到）但 `EXIT_LOST`；`turn_trace` 末尾两轮目标 ≈20/19.6，
  `turn_rad` 只从 1.064 爬到 1.08 —— 最后 1–2° 是“两轮都 20 cm/s 边直行边拧”（940 ms 走 18 cm），
  随后灰度只在边沿（mask=0x03/position −6）看到线、再全黑丢线。原因两条：①枢轴起点仍早 5 cm
  （表=几何−5，旧门禁用段距）；②`turn_targets` 的 `mean=outer−|corr|` 在比例尾段把两轮都放到
  `outer`，尾段几乎不产生差速。修复：位姿交棒门禁改为 `段距+ROUTE_WAYPOINT_MARGIN_CM`
  （=waypoint=物理角点，即“灰度看到路口后走到角点再转”）；新增
  `JUNCTION_SETTLE_MAX_ERR_RAD=0.06` / `JUNCTION_SETTLE_MIN_DIFF_CM_S=6.0`，位姿枢轴尾段保留
  最小差速，最后几度在几厘米内转完。C/TS 1:1，`dist/` 重建；`pio run` SUCCESS（Flash 51952 B /
  RAM 10904 B），主机新套件 4×154 项 PASS，仿真 52 PASS、parity 七组全 PASS。**未烧录**。
- 边界：起转点现由表内段距决定（非 90° 自定义角≈物理角点前 5 cm），实车仍偏就微调该行
  段距±1 cm，别回到“前杆提前 24 cm”；90° 直角仍保留 0.12 rad 提前退出（残余由离口位置 PID
  修正），若 90° 也明显少转需另立任务标定。证据：`docs/evidence/2026-11-09-turn-before-distance/`。

## 2026-11-09 21:3x 方案 0 第一步转弯晚 4 cm（出弯平行错线）（当前最新）

- 用户实车（`ROUTE_SCHEME_SELECT=0`，当前调试表第 0 行：右转 90°、`arc=true`）：**第一步转弯后
  小车与出弯线平行、整体偏在线内侧约 4 cm**（照片 IMG_1103），灰度压不到线，比赛会被判离线
  提前停车。要求“转弯前应再行驶 4 厘米”。
- 机制：滚动转弯的角点 `K = waypoint[0] = 起点 + (段距 + 5) cm`（修正前 235），入弯切点
  `E=K−R·u`、出弯切点 `X=K+R·o`。起转早 δ → 整条圆弧和 X 少走 δ，出弯后与真实出弯线平行错 δ。
  因此“再走 4 cm”必须**移动角点**（只调 `CORNER_ARC_ENTER_TOL_CM`/触发阈值无效：期望航向按固定
  圆心 C 的切线算，会自洽回到圆上，残差只有 δ²/(2R)≈0.6 cm）。本行同时受距离判据/位姿角点/弧几何
  三处使用，改段距一个数即可。
- 改动：`src/route_table.c` 方案 0 第 0 行 `segment_length_cm` **230→234**（表约定几何−5，即物理
  239 cm）；仿真器 `src/sim/route_parser.ts` 内嵌 `DEFAULT_ROUTE_TABLE_C` 与
  `tests/firmware_sync.test.ts` 断言同步 234。未动任何控制律/参数（`TURN_PIVOT_APPROACH_CM`、
  `CORNER_ARC_*`、加速/制动包络、环岛均未改）。
- 验证：`pio run` SUCCESS（Flash 51624 B / RAM 10904 B）；主机 waypoint 核对 `waypoint0=(0,-129)`=
  距起点 **239 cm**（原 235），滚动转弯起转点 221.5→**225.5 cm** 车轴里程（晚 4 cm）；
  仿真 `node tests/run.mjs` **52 PASS**、`npm run build` OK（`dist/` 重建）、
  `node tests/firmware_parity.mjs` **七组全 PASS**。主机 `test_route_schemes.c` 仍红且**改动前就红**
  （HEAD：total_len 不符；当前 WIP 2 行：count≠4；期望值仍是旧调试表），与本次无关。
- 边界：**未烧录、未操作电机**；234 是手搭调试赛道的距离标定，复测若变成“偏晚/出弯在线外侧”就
  回调 233/232（±1 cm 微调，别再动弧参数）。正式方案 1–7 未改；若正式赛道每个弯都早转 4 cm，
  属位姿里程/角点标定或出弯动力学问题，要另立任务按实测偏移校准，不要逐行改距离。
  另：`test/sync_new_track_routes.py` 仍按旧 `debug_rows` 生成方案 0，未先同步它就不要跑生成器，
  否则会覆盖本行与用户 WIP 调试表。证据：`docs/evidence/2026-11-09-turn-late-4cm/README.md`。

## 2026-11-09 提速 A1–A3：连续减速包络 / 加速包络 / 通过型节点

- 用户要求"少损失稳定性地减少完赛时间"，在仿真量化后直接实施 A1–A3（不等台架）。本轮只改速度
  包络与通过型节点的速度钳，**未烧录、未连板、未操作电机**；所有秒数为仿真回放。
- 改动（固件与仿真 1:1）：
  1) **A1** `src/line_follow.c` 弯前减速由"进入 `v²/(2a)+8` 窗口就压到入弯速度并保持"改为连续包络
     `base_speed ≤ sqrt(vt² + 2·a_safe·d)`（`d = pose_gap_bar_cm`），最后
     `BRAKING_ENVELOPE_MARGIN_CM=4 cm` 仍硬压到 vt 保证 `entry_speed_ready`；删除不再引用的
     `ROUTE_WAYPOINT_SLOW_CM`。
  2) **A2** `TARGET_RISE_CM_S2` 160→**400**、`BRAKING_TARGET_JERK_CM_S3` 800→**2000**。
     **未上板标定**：实测只有滑行减速度（144–168）与稳态增益（1.33）；台架若测出驱动加速度只有
     ~250 cm/s²，把 `TARGET_RISE_CM_S2` 回调 300 即可，其余不动。
  3) **A3** `COMPONENT_RECOVERY_SPEED_CM_S` 16→**60**：通过型节点不再 16 cm/s 爬行。
  4) **配套（必须一起改）**：`line_follow.c` 出弯低速的**速度钳**加 `&& !passing_junction`
     （只对真实转弯生效）；`route.c` 的 `post_turn_slow` **证据条件保持不变**。只去掉速度钳、
     不动证据条件才成立：两者一起改会让方案 4/5 在 Q6 出弯丢线；只保留证据条件则方案 3 底边
     不会从 130 cm/s 硬刹到 18 cm/s 后丢线。
- 实测（`verify_course`，改前→改后 s）：1=81.02→**74.84**、2=74.84→**68.56**、3=31.33→**27.09**、
  4=66.97→**61.90**、5=78.87→**73.42**、6=73.95→**68.67**、7=20.21→**17.45**；七组全 FINISHED，
  灰度杆元件覆盖逐组不变。`node tests/run.mjs` 全 PASS；`firmware_parity.mjs` 七组全 PASS
  （逐帧最大目标误差 ≤0.055 cm/s）；`pio run` SUCCESS（Flash 51504 B / RAM 10900 B）；
  仿真 `npm run build` 已重建 `dist/`。主机 `straight_gray_steer / timing_guard / hexagon_entry` PASS；
  `turn_angle_exit / short_link` 在 HEAD 上同样 abort，属既有红测。
- 边界：A2 的 400/2000 没有实车依据；A1 只用已标定的 `a_safe=115`（0.8×实测 min）。上板顺序：
  80 cm/s 直道 → 单个 90° 弯 → 整圈，盯 `ROUTE_BRAKING` 之后是否报 `ENTRY_SPEED` 以及
  `braking_accel_min_cm_s2` 的量级。证据：`docs/evidence/2026-11-09-speed-without-stability/`。
### 追加（同日）：环岛提速 24→28 + 直边 45（环岛 13.35→10.28 s）

- 用户指出"环岛的圆弧速度应该还能提升"，实测确认：环岛一步 13.35 s 占方案 1 的 18%，其中
  ~70% 是 6 条 35 cm 直边在跑 24 cm/s——`HEXAGON_SPEED_CM_S` 本是**枢轴速度**，被当全程速度用。
- 改动：`HEXAGON_SPEED_CM_S` 24→**28**；新增 `HEXAGON_LEG_SPEED_CM_S=45`（直边，每周期用
  `v ≤ sqrt(28²+2·a_safe·gap)` 向下一顶点做包络）、`HEXAGON_PIVOT_LEAD_CM=4`、
  `HEXAGON_TURN_KP=40`、`HEXAGON_TURN_DAMPING=2.0`（原借用 24/2.5，高速 settle 太慢，
  30 cm/s 会丢线）。`route.c` 的 `hexagon_update()` 写 `HexagonNavigation.speed_cm_s`，
  `line_follow.c` 环岛分支直接采用（旧 `min(turn_speed,HEXAGON_SPEED,settle)` 留作兜底）；
  `include/route.h` 加该字段，仿真 `types.ts/route.ts/line_follow.ts/config.ts` 1:1 同步。
- 实测（`verify_course`）：环岛 13.35→**10.28 s**（−23%，均值 20.5→26.9 cm/s）；整圈
  1=74.84→**71.84**、2=68.56→**65.44**、5=73.42→**70.39**、6=68.67→**65.55** s；3/4/7 不变。
  七组全 FINISHED、杆覆盖不变；`run.mjs` 全 PASS、`firmware_parity` 七组全 PASS；
  `pio run` SUCCESS（Flash 51688 B / RAM 10904 B）；仿真 `dist/` 已重建。
- **为什么停在 28/45**：r14 最近通过距离 4.04→5.02 cm（判据 6 cm），余量 ~2→~1 cm；
  30/50、32/55 只再快 0.2–0.3 s 而余量降到 0.7 cm。实车先看顶点 settle 残余角速度再决定。
- 证据：`docs/evidence/2026-11-09-speed-without-stability/README.md` §0「追加：环岛提速」。

- **顺带发现（未改，待用户决定）**：`src/route_table.c` 的 `ROUTE_SCHEME_SELECT` 默认 0（4 行调试表），
  `platformio.ini` 也没有 `-D` 覆盖，所以当前 `pio run` 编进固件的是方案 0；而表内方案 1 的 cruise
  是 80、`test/new_track_routes.json` 写 160。改速度前先定"跑哪组、什么速度"。

## 2026-11-08 实测标定写回：满速 190 / a_safe 115 / 弧速 45（当前最新）

- 数据来源 `car_stm32_calib` 9/9 有效：a=144.5–168.7（a≈119+0.34v）、断驱点
  `pwm/v≈1.33`（111/81.2、150/113、186/140.5）→ 满 PWM≈190 cm/s，不是 500。
- 改动（主工程 `include/motion_config.h`）：`VEHICLE_MAX_SPEED_CM_S` 500→**190**、
  `SPEED_FEEDFORWARD` 随之 0.51→**1.34**、`BRAKING_SAFE_DECEL_CM_S2` 250→**115**、
  `CORNER_ARC_SPEED_CM_S` 70→**45**、删除死常量 `CORNER_ENTRY_DECEL_CM_S2`。
  仿真 `src/sim/config.ts` 同名常量同步，plant `MOTOR_MAX_DECEL_CM_S2` 500→**150**；
  并把 `route_parser.ts` 内嵌的 scheme 0 夹具与 `firmware_sync.test.ts` 断言同步到
  用户当前调试表（5/230/arc=true，4 行）。
- 验证：`pio run` SUCCESS（Flash 51484 B / RAM 10900 B）；仿真 `node tests/run.mjs` **52 PASS**；
  `firmware_parity.mjs` 七组全 PASS（含 5/6）；七组回放全部 FINISHED：
  1=81.0、2=74.8、3=31.3、4=67.0、5=78.9、6=74.0、7=20.2 s；`dist/` 已重建。
- 边界：测量时前馈还是 0.51（车只能到 141），改 1.34 后能到 160，**需满电复测 120/160 档**再定
  cruise；满速 190 时 220/260 不可达，表内标称速度应下调。主机套件仍被既有 `test_motor_hal`
  夹具阻断；`total_distance` 在 HEAD 基线同样失败（tracking-lead 夹具未喂计数），与本轮无关。
- calib 工程已同步新 `motion_config.h`（`pio run` SUCCESS），下次测量用同一套速度环。

## 2026-11-08 新建标定工程 car_stm32_calib（当前最新）

- 用户要求在上级目录新建项目测试制动/参数；已建
  `/Users/zhendong/Documents/PlatformIO/Projects/car_stm32_calib`。
- 与主工程共用 `board_config.h`/`control_config.h`/`motion_config.h` 与
  `motor.c`/`motor_command.c`/`encoder.c`/`odometry.c`/`speed_control.c`/`pid.c` 的**拷贝**；
  只把 `main.c` 换成自动标定 FSM：80/120/160 加速 → 保持稳态 250 ms → 断驱滑行（或短路刹车）
  → 记录 v0、里程 d → `a=v0²/(2d)` → 停稳 → 下一组。结果在 `g_calib`（magic 0xCA11B000），SWD 读。
- 顺手修正拷贝里的 `motor_short_brake()`：TB6612 短路制动需要 IN1=IN2=1 且 PWM 满占空比，
  原实现给 PWM=0 只是关断输出（等于滑行）。默认 `CAL_BRAKE_ENABLED=0`，硬件电流/温升未验证。
- `pio run` SUCCESS（RAM 1412 B / Flash 18616 B）；未烧录、未连板、未操作电机。
  用法/边界见该工程 `README.md`，`tools/read_calib.sh` 一键起停 openocd + gdb 读结果。
- 注意：是复制而不是引用；主工程改速度环或标定常量（`SPEED_*`、`COUNTS_PER_WHEEL_REV`、
  `ODOMETRY_DISTANCE_SCALE`、`WHEEL_TRACK_CM`）后要同步拷过去，否则测出的 a 不能直接写回。

## 2026-11-08 制动标定准备：a_safe 测量字段 + P0-3 操作手册（当前最新）

- 用户要求先做 P0-3（P0-1/P0-2 暂缓，P0-4 已烧录）。本轮只改**诊断**并写手册，
  **未烧录、未读板、未操作电机，也未改 `BRAKING_SAFE_DECEL_CM_S2`**（等实测值）。
- 代码（只加诊断，控制律与目标轮速不变）：`include/line_follow.h` 新增
  `LineFollow.braking_accel_min_cm_s2`；`src/line_follow.c` 在 START 清零，并只在
  “速度包络真正限速（`plan.allowed_speed < 路段cruise − 0.5`）且车速 >20 cm/s”时记录最负的
  `braking_accel_cm_s2`；`include/main.h`/`src/main.c` 暴露
  `g_diagnostics.braking_accel_cm_s2`、`braking_accel_min_cm_s2`。
  `pio run` SUCCESS（Flash 51484 B / RAM 10900 B）。定向回归 `run_straight_gray_steer_tests.sh` PASS
  （`run_turn_angle_exit_tests.sh` 仍是既有过期夹具 abort，与本改动无关）。
- 手册：`docs/evidence/2026-11-08-braking-calibration/README.md`（方法 A 读 min、方法 B 用
  `stop_snapshot` 的停车帧做 v²/(2d) 滑行法、取值 0.8×min、写回点、验证判据）与
  `read-brake.gdb`。方法 B 不需要新固件，可先做。
- **关键结论（写回前必须知道）**：`a_safe` 不只决定制动距离，还是滚弯的物理上限
  （内轮要降 `v·track/(2R)`，降速距离 `0.538·v²/a` 必须 ≲8 cm）：
  `v_arc ≤ sqrt(14.9·a)`。滑行实测若为 ~96 → 弧速只能 ~38，**当前 70 物理上不成立**；
  要保 70 需 a≥330（短路/反向制动，P1-1）。仿真副本实测（未改项目文件）：
  plant 96/a_safe 77 + arc 70 → 方案 1 第一弯外抛失败；arc 40 → 方案 1 80.3 s 完赛、方案 3 30.5 s；
  plant 300/a_safe 250 + arc 70 → 方案 5@220 69.0 s 完赛、方案 3 28.3 s（方案 1 idx4 失败）。
- 下一步：烧录本次诊断构建 → 跑**方案 0**（当前只有调试赛道；方法 B 滑行法不需要新固件）读
  `braking_accel_min_cm_s2` 或 `stop_snapshot`＋终点 `distance_cm`（3 次）→ `a_safe=0.8×min`
  写 `motion_config.h:392`，删死常量 `CORNER_ENTRY_DECEL_CM_S2`（`:329-331`），
  同步仿真 `config.ts` 的 `BRAKING_SAFE_DECEL_CM_S2` 与 plant `MOTOR_MAX_DECEL_CM_S2`。
- 方案 0 适配已写入手册 §3.5：该表 4 行全是枢轴（`corner_arc_enabled=false`），
  只能测制动 a、枢轴入口门禁与 START/STOP，**不能验滚弯**；80 cm/s 的 `d→a` 对照表
  （`a=3200/d`）与"改两行 cruise 到 160 再测"的做法都在手册里。

## 2026-11-08 黑线晃动：正常巡线混速突变修复（当前最新）

- 用户实测黑线晃动严重。本轮只改软件并运行主机/仿真/构建，未访问目标、未烧录、未操作电机，未取得本次RAM；不能认定实车根因已被现场证据确认。
- 确定代码机制：`outer_targets` 的内轮二次限速把共同欠速放大为差速。目标160、两轮反馈19.6155、position=+1时，原混速器目标160/18.929（差141.071）；灰度左右切换会交替砍轮。新回归在仅恢复原混速器的临时C副本上失败，当前实现PASS。
- 正常 `LINE_TRACKING` 绕过这层单轮补偿，保持位置PID+角速度阻尼的半差；共同欠速改由 `TRACKING_SPEED_LEAD_CM_S=10` 限制外轮共同目标，最多领先较快实测轮速10 cm/s（未实车标定初值）。非TRACKING动作/保持策略保留。不要只删除补偿而不加共同速度约束：中间版本使仿真方案1 idx4 EXIT_LOST；最终约束版恢复整圈。
- C/TS已同步、仿真dist已重建。定向ASan/UBSan回归381项PASS；仿真套件PASS；七组parity全部FINISHED（含之前失败的5/6），方案1约74.0 s、27/27元件。主机聚合仍被既有motor HAL极性断言阻断，不宣称全绿。构建与证据见 `docs/evidence/2026-11-08-black-line-oscillation/README.md`。
- 仍需实车复测目标差、实测差与横摆；若两轮欠速，预期共同目标随实测下降，而非一轮目标骤降。位姿丢线分支的abnormal门禁/单帧恢复问题另记证据目录，本轮未混入修复。

## 2026-11-08 21:2x DAP 被残留 openocd 占用：已结束，以后按 tools/free_dap.sh 处理（当前最新）

- 现象：用户报“DAP 端口被占用”。排查发现 **pid 3713 的 `openocd -f interface/cmsis-dap.cfg
  -f target/stm32f1x.cfg -c adapter speed 5000 -c init` 是 18:37 起的孤儿**（PPID=1，已挂
  2 h 44 min），独占 CMSIS-DAPv2 `CH570RF0002`（0x0d28:0x0204）并监听 3333/4444/6666，
  stdout/stderr 都重定向到 `/private/tmp/ocd.log`（已涨到 **272 MB**）。
- 处理：`kill -TERM 3713` 后进程立即退出，三个端口全部释放；随后用“只开 adapter、不带 target cfg”
  的 `openocd -f interface/cmsis-dap.cfg -c "transport select swd" -c "adapter speed 1000"
  -c init -c shutdown` 验证输出 `CMSIS-DAP: Interface ready`（serial 仍为 CH570RF0002），
  探针可正常独占打开。**本次未连接 target、未 halt、未复位、未烧录、未操作电机**，只结束主机端进程。
- 以后统一用 `sh tools/free_dap.sh`（默认=列表→结束→验证；`--dry-run` 只列不杀；`--check` 只验证探针）：
  ① `lsof -nP -iTCP:3333 -iTCP:4444 -iTCP:6666 -sTCP:LISTEN` 看端口，`ps -Ao pid,ppid,etime,command
  | grep -E 'openocd|pyocd'` 看进程（PPID=1 即上次会话的残留）；
  ② 孤儿或调试器关窗后残留的 openocd/pyocd 先 `kill -TERM`，3 s 仍在再 `kill -KILL`；
  ③ 端口释放后用上面的 adapter-only 命令确认探针能打开（这一步不碰目标芯片）。
- 关键规则：**CMSIS-DAP 是 USB HID/libusb 设备，`lsof` 看不到“设备被占用”**，占用者一定体现为持有
  3333/4444/6666 的 openocd 进程；所以不要一上来就拔插 USB。若端口全空但仍报 `open failed`/
  `unable to open`，才是 USB 层或别的用户态进程（pyocd、VS Code Cortex-Debug/IDE 内置调试器、
  后台 gdb）在占用：先 `--dry-run` 看清单再决定。
- 预防：openocd 一律前台或受管后台运行，结束时 `-c shutdown`（或 telnet 4444 里 `shutdown`）退出；
  **不要 `nohup openocd … > /tmp/ocd.log &` 后不管**（本例留下 272 MB 日志 + 孤儿进程）。
  `pio debug`/gdb 会话结束后确认 `ps` 里没有残留 openocd；端口约定 3333=gdb、4444=telnet、6666=tcl。
- 工具实测：`sh tools/free_dap.sh --check` 通过（探针 ready）；注入一个 `nc -l 3333` 假占用者后，
  `--dry-run` 只列不杀、kill 模式结束后端口释放且探针验证通过。

## 2026-11-08 直行不纠偏：灰度 PID 被位姿航向顶替（优先级最高）

- 用户报告“直行时线偏离了也不纠偏；前面设置陀螺仪保持行驶方向只是防止抖动，不代表不用灰度 PID”，
  并要求读取 CMSIS-DAP。本次只读现场（CMSIS-DAPv2 `CH570RF0002`，1 MHz SWD，halt→读→resume）：
  未复位、未烧录、未写变量、未操作电机。板上 flash 前 51332 B 与读取时刻本地 `firmware.bin`
  逐字节相同（sha256 `de3b90b2…`），故用本地 ELF 解释 RAM 可信。**固件当前未烧录修复。**
- 现场（修复前）：`state=LINE_STOPPED`、`stop_reason=LINE_STOP_LOST`、`route=FOLOW/index 0`、
  `pose_mode=1`、**`pose_cross_cm=-16.52`**、`pose_gap_bar_cm=60.14`；`stop_snapshot` 为
  `state_before_stop=LINE_GAP_HOLD`、`mask=0x04 position=-3`、`base=10`、`left/right target=20/0`、
  `left/right speed≈19.3/0`、`reliable_age=2000 ms`；`navigation_trace` 最后 128 周期（640 ms）
  全程 `mask=0x04`、左轮 ≈21 cm/s 右轮 ≈0、原地打转后丢线停车。
- 根因：位姿直行分支把“位姿线段”当控制对象，灰度只按 `POSE_GRAY_TRIM=0.25` 微调横偏，
  `position=3` 仅产生 **±0.16 cm/s** 轮速半差（≈不纠偏），转向实际由 IMU 航向决定；
  `gray_plausible()` 又用位姿横偏否决灰度，位姿一漂就把可见窄线判成“不可信”，
  车按航向直行直到丢线，随后 `GAP_HOLD` 只剩位姿横偏项饱和成 `20/0`。
- 修复（`pio run` SUCCESS，Flash 51080 B / RAM 10888 B；**未烧录**）：
  - `src/line_follow.c` 位姿直行分支一分为二：灰度可见（单条窄线）→ 与“仅巡线”相同的
    位置 PID（`pid_update(position, dt, 0.5*next_outer)`）；灰度不可用（丢线/宽线/多区域/印刷图形）
    → 保留位姿线段保持 + 横偏回线。两条分支都只用实测横摆角速度做阻尼：
    出弯/离口用 `CORNER_ARC_EXIT_DAMPING`，其它直行用新增 `STRAIGHT_YAW_DAMPING=1.2`。
    从异常恢复时复位位置 PID 与速度控制器。
  - `gray_plausible()` 收紧否决权（第一次改成“窄线一律可信”后仿真暴露环岛问题，故保留闸门）：
    非窄线 → 不可信；居中窄线 → 可信；**位姿自身横偏 > `ROUTE_WAYPOINT_GATE_CM`(12 cm) → 可信**
    （现场故障即此：位姿漂到 -16.5 cm 还在否决 mask=0x04 的真线）；位姿仍在线段上且窄线与位姿
    对不上 → 不可信，按位姿保持。
  - `include/motion_config.h` 新增 `STRAIGHT_YAW_DAMPING`；`POSE_GRAY_TRIM`、
    `JUNCTION_POSE_GRAY_SPREAD` 标注遗留（不再参与转向）。
  - 回归 `test/test_straight_gray_steer.c` + `run_straight_gray_steer_tests.sh`（43 项，ASan/UBSan，
    已接入 `run_host_tests.sh`）：直行 position=±3 的半差 ≥3 cm/s 且符号正确、居中后收敛；
    位姿横偏 >12 cm 时窄线仍 `LINE_TRACKING` 并纠偏；完全丢线才保持航向。
    旧实现（HEAD 的 `line_follow.c`）在该测试第 1 组即失败（0.33 < 3），修复后 PASS。
  - 主机套件跑到既有红测 `test_motor_hal`（`MOTOR_LEFT_IN1` 夹具未随 2026-11-09 极性反转更新）为止，
    新增套件在第 2 行 PASS，其余 line_follow/route/pose 用例全 PASS；`pio run` SUCCESS。
- 仿真器同步（sim-parity 执行，`/Users/zhendong/Documents/stm32car_simulator`，2 文件 +91/−32）：
  `src/sim/line_follow.ts` 直行分支 1:1 镜像 + 新增 `STRAIGHT_YAW_DAMPING=1.2`；
  `grayPlausible()` 同规则。`npx tsc --noEmit` 通过；**`node tests/run.mjs` 52 PASS 全绿**
  （`full_lap`：方案 1 在 P(-2.4,136.3) 完赛 76.7 s、27/27 元件；`hexagon_entry` PASS）。
  `node tests/firmware_parity.mjs` 的 C/TS 锁步数值完全一致（FSM 事件序列相同、每帧 |Δ目标| 均值
  ≤1.6e-3 cm/s、无 ≥6 cm/s 帧），但**“七组都要跑完”的合同对方案 5/6 失败**：5 在 Q13 出弯
  `ROUTE_FAILED/11`（220 cm/s 巡航，40.6 s），6 在 idx 21/27 `LINE_STOP_LOST`（54.8 s，(366,162)）。
  方案 1–4、7 仍完赛。原因是 5/6 的 220 cm/s 巡航原本靠“位姿线段”追线，位置 PID 在 220 cm/s 的
  纠偏权限（`POSITION_KP=1.8` cm/s per 权重）只够 160 cm/s 以内；恢复灰度控向后的代价是方案 1 从
  66.4 s 变 76.7 s。**未调参**：若要救快速组，应做“灰度增益随速度缩放”或重新标 5/6 速度，不要
  回退成位姿控向。**用户 2026-11-08 决定：先保留现状**——5/6 暂不修，等实车把 1–4 跑通再处理；
  不要为了 parity 全绿而回退灰度控向或放宽 parity 的 finish 合同。
  仿真器 `dist/` 纳入版本库，已 `npm run build` 重建（浏览器版同步为新控制律）。
  另：直行居中变好后，方案 1 的印刷 **R3** 笔画被判成节点（(55.6,37.3) CANDIDATE → 计数 1→2），
  每圈多一次计数与 ~2.5 s；这是“居中窄线可信”的已知副作用，待给元件窗口加窄笔画判据。
- 边界：未上板验证。上板后直行仍偏，先读 `follow.state`（应为 `LINE_TRACKING` 而非 `GAP_HOLD`）、
  `follow.observation.position` 与 `left/right_target_cm_s` 差值（position=±3 时约 8–12 cm/s）。
  `STRAIGHT_YAW_DAMPING` 为未标定初值（抖动未消可试 1.5–2.5，摆振则降到 0.8）。
  位姿不再否决窄线后，若某印刷元件只遮出 1–3 路窄笔画，PID 可能短暂跟随笔画；
  出现“过图形被带偏”应给元件窗口加窄笔画判据，不要再让位姿否决灰度。
- 证据：`docs/evidence/2026-11-08-straight-gray-steer/`（现场 dump、解码、回归、构建记录）。

## 2026-11-08 在线上启动就左转：位姿在 d≈0 交棒 + 航向零点未对齐（当前最新，优先级最高）

- 用户报告“在线上启动就左转，而不是先直行”，要求检查并修复。现场只读 ST-Link（此前已断开，
  本次以代码复现为主，最后恢复为未改硬件）：未复位/未烧录/未操作电机。
- **两个独立触发条件**，都会让位姿“已过角点”在里程 d≈0 成立，直接把第 0 行的 -90° 左转交给动作层：
  1. `src/route_table.c` 第 0 行 `segment_length_cm` 在 11:35 被手工改成 `0.0f`。段长 0 时
     `route_start` 的 waypoint 链只加 `ROUTE_WAYPOINT_MARGIN_CM`，waypoint[0] 落在起点前 5 cm；
     探头在车轴前 24 cm，于是 `bar_proj≈-19 ≤ 2.5` 且横偏 0 → `passed=true` → 立即 `accept_target`。
  2. START 时相对航向不是 0：位姿换算写死 `world = h − π/2`，而上电后再把车搬上赛道会转动车体。
     搬动前后车头差接近 180° 时，位姿把第一行 corner 判到车后（`lateral` 也小），同样 d=0 交棒。
     （旧实现主机复现：START 后立刻 `ROUTE_EXECUTING`/`LINE_JUNCTION`、里程 0.00 cm。）
- 修复（`pio run` SUCCESS，Flash 51056 B / RAM 10888 B；**未烧录**）：
  - `src/line_follow.c`/`include/line_follow.h`：新增 `imu_heading_offset_rad`。每次接受 START 时
    把 IMU 相对航向对齐到 0、里程位姿 x/y/heading 清零，并把该偏移从后续 IMU 航向中减去；
    START 由此成为真正的位姿原点（`START` 前搬车/转车不再污染导航）。
  - `src/route.c`：`segment_length_cm==0` 的行**禁止位姿交棒**，也不再套用角点灰度闸门
    （退化为“只按灰度节点计数”，与“距离 0 忽略距离”的既有语义一致）；
    “已过角点”新增 `ROUTE_WAYPOINT_MAX_PASSED_LAG_CM=30 cm` 滞后上限，位姿错位时不会把
    几十厘米以外的角点判成已过。
  - `src/route_table.c`：第 0 行段长从误改的 `0.0f` 恢复为 `100.0f`（第 2 行保留用户的 70 cm）。
- 回归：新增 `test/test_start_pose_realign.c`（4 组上电航向 0/3.0/π/-2.0 + 段长 0 行，共 5 组），
  旧实现（HEAD 的 `route.c`/`line_follow.c`）在航向组和 0 段长组均失败，修复后全 PASS；
  `test/test_imu_heading.c` 基准航向由写死 4.0 rad 改为 START 后的 0-based 当前航向。
  主机套件跑到既有红测为止：`test_motor_hal`（电机极性 `MOTOR_LEFT_IN1` 夹具未随 2026-11-09 极性反转更新）、
  `test_floor_seam`（纯 gray_sensor 掩码夹具）、`test_route_schemes`（期望总长 480 cm 对应已提交表，
  与用户 WIP 表 100/220/70/220 不一致）——三项均与本次改动无关，属既有红测。
- 边界：未上板验证。烧录后若仍出现“启动即转”，先看 `route.state` 是否 START 后立刻
  `ROUTE_EXECUTING`，再看 `pose_gap_bar_cm`（应≈81 cm）与 `imu_heading_offset_rad` 是否等于 START 时的相对航向。

### 追加（同日 12:0x）：起转延迟 17 → 10 cm

- **2026-11-10 用户更正：从未要求过该值**（原文“用户要求检测到路口后走 10 cm 起转”是当时会话的推断，作废；
  同日已按几何推导恢复 24 − track/2 = 17 cm）。板上只读实测（本次 dump 与本地 ELF
  逐字节一致，即含上面 START 修复的固件）：第 0 行左转的 `turn_trace` 显示动作开始 `entry_cm=95.42`、
  起转（0/28 cm/s 枢轴）≈95.4、`turn_rad` 到 −1.51 rad（90°）在 108.6 cm，CLEARING 在 107.8 cm；
  该段全程 `mask=0`（枢轴期间灰度没看到线，纯位姿/航向完成），之后在 157.6 cm 丢线停车
  （`LINE_STOP_LOST`，路径已推进到第 1 行）。
- 即“灰度确认路口 → 起转”= `TURN_PIVOT_APPROACH_CM` = **17 cm**，与用户“10 cm 更合适”的差距一致。
- 改动：`include/motion_config.h` `TURN_PIVOT_APPROACH_CM` 17 → **10**（单旋钮，回到 17 即恢复旧行为）。
  `pio run` SUCCESS（Flash 51056 B / RAM 10888 B），未烧录。**仿真器同名常量需同步改 10 才保持 C/TS parity。**
- 边界：起转点因此比原来早约 7 cm（车轴 ≈88 cm，距 (0,0) 约 22 cm），90° 转完也会早约 7 cm；
  若出现出口线捕获变差/丢线，把该值回调到 14–17 之间即可，不要改弯道其它门限。

## 2026-11-08 黑线无法启动：控制周期计时误锁故障（当前最新，启动/计时规则以本条为准）

- 用户报告“小车在黑线上无法启动，ST-Link 已连接”：按启动键完全没反应（电机不响不动），
  车摆在黑线上、约 2–3 路见黑。要求检查并修复。下方 2026-11-09 路径表记录仍有效，但
  启动门禁/计时保护以本条为准。
- **本次没有新的硬件读数**：两次 `openocd -c init`（用户“重连”前后各一次）都在
  `stlink_usb_usb_open(): open failed`（-4）；stlink 9 组 VID/PID 全未匹配；`ioreg`/`system_profiler`
  无 0x0483 设备，USB 树与重连前逐项相同，无 VCP 串口、无进程占用 → ST-Link 没枚举在这台 Mac。
  未 halt/读写内存/寄存器、未 reset、未发 START、未烧录，车保持原状。
- **离线解码上一次会话 00:02 的现场核心**（`docs/evidence/2026-11-07-start-on-black/read-time.elf` +
  `ram.core`，本次结果存 `docs/evidence/2026-11-08-start-fix/snapshot-00-02-decoded.txt`）：
  `state=LINE_STOPPED`、`stop_reason=LINE_STOP_FAULT`、`start_result=REJECTED_FAULT`、
  `button_press_count=start_request_count=3`、`start_raw_mask=start_line_mask=0x18`（灰度门禁本可通过）、
  `stop_snapshot.valid=true`、`state_before_stop=TRACKING`、`sample_ms=route.segment_ms=2864`、
  目标 0/0.002 cm/s、`speed_fault=NONE`、`observation=GRAY_VALID 0x08`。
  → **START 被接受后在同一控制周期锁存 LINE_STOP_FAULT；此后每次 START 都被 locked() 拒绝，
  电机从未使能**，所以现象是“按了没反应”，不是灰度拒绝。
- 根因：旧实现用 `HAL_GetTick()` 的 1 ms 分辨率判断“控制计算耗时达到 5 ms”，无容错且故障不可解除；
  接受 START 的周期最重（`route_start` 重算 27 行 waypoint、首次位姿、清 trace），
  真实 4.x ms 跨 tick 边界即被读成 5 ms 并永久锁故障。
- 修复：新增 `include/timing_guard.h`/`src/timing_guard.c`，`main.c` 用 `DWT->CYCCNT`（1/64 µs）
  精确测量并写 `g_diagnostics.task_duration_us`；**单周期 ≥5 ms 只记录、连续 2 周期超预算或单次
  ≥10 ms 才锁存**；只在 TRACKING/GAP_HOLD/JUNCTION（受控行驶）arm，IDLE/STOPPED 只留峰值
  `task_overrun_peak_us`，触发值 `task_timing_fault_us`；被拒 START 新增请求帧快照
  `start_observation`/`start_valid_count`。另修真 bug：`valid_count` 含平行双线但
  `start_allowed` 只认单线，新增 `LineFollow.single_line_count` 供启动门禁（不放宽任何既有门禁）。
- 验证：`pio run`（clean）SUCCESS，Flash 52444 B / RAM 10884 B，无新增告警；新增
  `test/test_timing_guard.c`（9 组场景，ASan/UBSan）与 `run_timing_guard_tests.sh` PASS；
  `test/test_configured_start.c` 修正 2026-11-09 极性反转后过期断言并新增“0x23 平行双线
  valid_count=3 / single_line_count=0 → REJECTED_LINE”断言 PASS。逐脚本回归与“回退本次改动文件、
  保留工作树 WIP”的基线逐项相同：`run_hexagon_entry/parallel_lines/pass_heading/short_link/
  turn_angle_exit/timing_guard` PASS，`run_distance_node_contract/maneuver_loss/total_distance/
  smooth_center_branch/pose_node_authorization` FAIL（既有红测，源于未提交的
  `src/route.c` pose_node_ready 与 `src/route_table.c` 手工调试值未同步测试，本次未改）。
- 边界：**未烧录、未实车验证**（ST-Link 不在这台 Mac）。上板后若仍不能启动，读
  `state/start_result/stop_reason/task_duration_us/task_overrun_peak_us/task_timing_fault_us/
  start_observation`：`task_timing_fault_us>0` 说明计时保护仍触发；`REJECTED_LINE` 看
  mask/宽度/极性；`start_result=NONE` 且按键计数不涨看按键/时序。若实测启动周期真的接近 5 ms，
  下一步是把运行期 IMU 的两次 I²C 事务（INT_STATUS + 14 字节 burst）合并成一次 15 字节 burst，
  把最坏阻塞从 4 ms 降到 2 ms（本轮未改）。
- 证据：`docs/evidence/2026-11-08-start-fix/README.md`（现场、证据链、修复、验证边界）。

## 2026-11-09 路径表扩到 8 组（当前最新）

- 用户要求新增 4 组路径：走虚线不进六边形环岛（普通版）+ 前三组（1 走虚线含环岛 / 2 不走虚线 /
  3 外框）的**快速版**；快速版要尽量提速（直线速度上限、转弯外轮速度、基础最低速度），
  减速可允许用**反向减速（负 PWM）**。
- `test/new_track_routes.json` 现在是 0 调试 + 7 正式：
  1 走虚线含环岛（160/28）、2 不走虚线（160/28）、3 外框（160/28）、
  **4 走虚线不进环岛（160/28，环岛那行改 `STRAIGHT` 直行过叉）**、
  **5/6/7 = 1/2/3 的快速版**（速度参数见 docs/evidence/2026-11-09-fast-reverse/）。
- 生成器 `test/sync_new_track_routes.py` 新增：每 scheme 可写 `cruise_speed_cm_s`/`turn_speed_cm_s`；
  步骤行第 5 元素可显式给动作名（`STRAIGHT`）；`arc_flag()` 与固件 `corner_arc_row()` 同步。
- 覆盖口径（verify_course 已内置豁免集）：1=27/27、2=26（跳 r26 虚线件）、3=14（外框只过 14）、
  4=26（跳 r14 环岛中心）、5=27、6=26、7=14。
- 已实测（最终）：1=66.42 s（27/27）、2=62.69 s（26/27）、3=11.32 s（14/27）、4=55.70 s（26/27）、
  **5=65.70 s（220/64，27/27）、6=62.69 s（160/28，26/27）、7=10.46 s（260/64，14/27）**；
  `verify_course` 七组 overall PASS；parity 七组全 PASS；仿真器套件 24 PASS；主机套件 **97 PASS**；
  `pio run` SUCCESS（只编译 ROUTE_SCHEME_SELECT 选中那一组，加组不涨 flash）。
- 快速版的速度上限与卡点：方案 5 的 cruise 被 Q18 覆盖锁在 ≤220（240/260 掉到 26/27）；
  方案 6 在 cruise ≥180 时环岛入口失稳（枢轴残留 5–8 cm 横偏 + CANDIDATE/CLEARING 无位姿横偏修正），
  所以 6 暂时与普通 2 同速；方案 7 到 260/64 仍 14/27。
- 反向减速（负 PWM）：固件脚手架 + 仿真器 1:1 实现已合入，**默认开关仍为 0**
  （`MOTOR_REVERSE_BRAKE_ENABLED=0` / `BRAKING_REVERSE_HARDWARE_CONFIRMED=0`）；
  关闭时七组回放 CSV 与改动前逐字节相同。已新增按组门控 `REVERSE_BRAKE_MIN_CRUISE_CM_S=200`
  （只有表内 cruise≥200 的快速行才会 arm，普通组 1–4 永远不受影响）；用默认反转参数试开时
  七组仍全过但方案 5 变慢（67.76 s），所以维持关闭。要真正吃到收益需要
  SAFE_DECEL≈450 / MIN_SPEED≈30 / MAX_MS≈120，且环岛入口敏感，等硬件实测后再开。
  未烧录、未操作电机。
- 证据：`docs/evidence/2026-11-09-four-new-routes/README.md`、`docs/evidence/2026-11-09-fast-reverse/`。

## 2026-11-07 位姿（编码器+IMU）导航：两条参考路线整圈完成（当前最新，优先于下方历史记录）

- 用户决定：环岛走“北进南出”（方案 1，x=345,110 进、绕环后 x=345,220 出继续沿底边）；触发方式允许
  “灰度优先、位姿兜底”。仿真器与固件已同步实现。
- 完成情况（仿真器回放，非实车）：**方案 1 = 29/29 步、27/27 元件、66.42 s；方案 2 = 27/27 步、
  26/27 元件（R26 在虚线上，按参考图 2 设计跳过）、62.69 s**；`verify_course.mjs` overall PASS。
  （2026-11-07/08 两轮提速：① cruise 100/turn 28 + 位姿枢轴 + 位姿盲行 2000 ms·30 cm + 短段横向 14 cm
  + 出弯角 0.12 rad + “居中窄线直接可信” → 107.7/104.7 s；② **滚动转弯**（普通 90° 走 R=13 cm 相切圆弧、
  差速 v·track/(2R)、预测出弯 0.05 s，单动作 1445→470 ms）+ cruise 160 + 安全减速度 250 cm/s²
  → 66.4/62.7 s，相对最初 159/154 s 快 58%/59%。）
- 电机改为 MG310 **1:10 减速比 + 12 V**：输出空载 ≈1622 RPM → 空载轮速 ≈5.5 m/s（额定 ≈4.4 m/s），
  扭矩随速比减半（堵转 ≈0.75 kgf·cm/轮）。因此 `COUNTS_PER_WHEEL_REV` 1560→**780**、
  `ODOMETRY_DISTANCE_SCALE` 3.05→**1.525**（乘积不变，纯记账）；仿真 plant 加减速 500/500、
  制动规划安全减速度 250（均为估值，上板需实测）。赛道单段 190 cm 内 5 m/s 不可达（需 2.5 m 加速距离），
  顶点速度受段长限制 ≈2–2.5 m/s；真正瓶颈是转弯。证据见 docs/evidence/2026-11-07-motor-mg310-12v/
  与 docs/evidence/2026-11-08-rolling-turn/。
- 核心机制：`route.init/start` 由起点 + 表内累积（几何−5 cm、角度）推导绝对转角 waypoint；
  FOLLOW 用“线段方向 + atan2(−横偏,30)”位姿巡线（灰度仅在 ±4 权重内按 25% 微调）；灰度节点确认加
  12 cm 位姿闸门（环岛 3 cm）；位姿触发晚于转角时按晚到量缩短枢轴接近段；位姿出弯（14 cm/0.12 rad）
  与 2 cm 位姿离口；出弯低速直到出弯线连续居中 3 帧；丢线时位姿容错但有界（2000 ms/30 cm，
  且 |横偏|>12 cm 立即恢复有界丢线窗口）；环岛用 30°+5×60°+30° 姿态多边形（含反向/超转保护）。
- 起点锚定：`start_x_cm/start_y_cm/start_heading_rad`（默认 P(0,110) 朝北），waypoint 在 START 时算，
  里程→赛道坐标用 `world = start + R(start_heading)·(odom.x, odom.y)`；位姿导航可用
  `pose_enabled=false` 关闭（旧灰度-only 回归夹具用）。**注意**：里程/IMU 航向角是赛道绝对航向，
  换算 `world = h − π/2`，不要按起点航向再旋转。
- 验证入口：仿真器 `node tests/replay.mjs 1|2 <dir>`、`node tests/firmware_parity.mjs`（C/TS 锁步：
  三个 scheme 全过，事件序列一致、目标轮速平均误差 <0.002 cm/s）、`node tests/run.mjs`（24 PASS）；
  固件 `sh test/run_host_tests.sh`（93 PASS，旧夹具 `-DPOSE_NAV_ENABLED=0`，HEXAGON 两个测试按新
  FSM 重写）与 `pio run`。
- 提速状态：已合入“推荐配置”（cruise 100 / turn 24 / settle 24 / 环岛 24 / 位姿盲行 2000 ms·30 cm /
  短段横向 14 cm / 出弯角 0.12 rad），两方案各快 26%。参数调优已到边界：位姿追线在高速会发散，
  28 个直角动作各约 1.6 s，5 m/s 不可达属结构问题；下一步应做滚动转弯 + 按速度缩放的前视/增益，
  详见 `docs/evidence/2026-11-07-speed-sweep/README.md`（含 234 组实验表与激进配置 B）。
- 权威进度、命令与证据：`docs/evidence/2026-11-07-pose-navigation/README.md`（含每轮试错记录）。
  未烧录、未操作电机；所有结论来自仿真器/主机测试。

## 2026-11-06 距离 -5 cm + 节点触发规则（最新，优先于下方历史记录）

- 用户最新规则原文：路径参考已给图片；路径表每行**总段距离比实际尺寸减小 5 cm**，让距离
  提前达标，再在**下一个路口**转弯；`junction_count` 表示“含本路口前经过的最多路口数”，
  用于提高容错。
- 实现：`route_target_ready()` 改为**最多计数达标 OR 总段距离达标**（C `src/route.c`、
  TS `src/sim/route.ts` 同步）；动作仍必须由随后确认的灰度节点触发，距离不盲转、不补计。
  计数 0 忽略计数、距离 0 忽略距离、两者皆 0 判无效。
- 同时落地的两条防盲转保护：BRAKING 中 `line_mask==0` 超过 400 ms 转 `ENTRY_SPEED`
  有界恢复；只有“入口轮速合格且有线”才接受目标开始枢轴。CUSTOM_TURN 转向符号改为取自
  配置角（负角=左转），此前后者被当成右转。
- 路径表改为**生成式**：几何长度/动作/计数初值在 `test/new_track_routes.json`，
  `test/sync_new_track_routes.py` 生成 `src/route_table.c` 与仿真器内置表，并支持 `--check`。
  每行自动减 5 cm（只减一次）。方案 1 = 参考图 1 走虚线 30 步/2570 cm；
  方案 2 = 参考图 2 不走虚线 28 步/2600 cm；方案 3 = 外框测试圈；方案 0 = 四步调试路线。
- **电阻/印刷图形参与计数**（用户明确要求）：`junction_shape()` 接受“两区域且至少 3 路”
  与“两区域、中心两路全空、两侧外组”的空心图形；三区域以上、外侧单边弱证据仍拒绝。
  转弯后已被传感器扫过的近邻节点不进入下一段计数，已按回放校准 R2/Q4/R19/R17 四处。
- 验证：`sh test/run_distance_node_contract_tests.sh`（2 极性 × 2 IMU，各 19 项断言）、
  仿真器 `tests/distance_node.test.ts`、固件聚合 `sh test/run_host_tests.sh` 退出 0（84 PASS）、
  `node tests/run.mjs` 退出 0、`pio run` 成功（Flash 43272 B / RAM 10388 B）。
- 主机夹具本轮同步：接近段 17 cm、距离 OR 授权、外侧弱边/双侧桥接不再计数、空心图形判歧义、
  制动丢线转恢复、入口预算 24 cm/2000 ms。仍按旧语义书写、已移入
  `test/run_pending_rewrite_tests.sh` 的：`test_pass_heading.c`、`test_junction_evidence.c`、
  `test_turn_speed_switches.c`、`test_turn_settling.c`（重写待办，不计入聚合通过）。
- **整圈仍未完成**：走虚线方案卡在第 3–4 步 `Q6(245,140)` 右转后（`EXIT_LOST`）；不走虚线
  方案卡在第 18 步底边进入环岛一侧（`EXIT_RECAPTURE`）。
- **第 5 轮实测根因（勿重复试错）**：Q6 右转时枢轴实际发生在 x≈240.3，比真实转角早约
  4.7 cm——转角由 8 路杆最外侧通道先看到（半跨 3.85 cm），确认瞬间车轴仍在转角后方；
  转完沿 x≈241 南行，传感器中心距导线 4 cm，恰在杆半跨之外 → 持续丢线。已验证并回退的
  无效实验：下一段起点改锚到确认点；枢轴改 `entry_cm+24 cm`；再加半跨 3.85 cm
  （该值修好 Q6 但让第一个转角 (0,0) 冲过）。**保留**的有效改动：转弯转过 45° 后的
  带中心支路证据累计为 `turn_branch_samples/sides`，在探头距离已达下一段表长时用它补齐
  相邻交接样本。下一轮应让枢轴依据几何出口（确认点 + 半跨 + 制动滑行）或转弯后有界回找，
  不要再调全局常数。
- **第 6 轮**：提取 `TURN_PIVOT_APPROACH_CM=17.0f`（原内联 `24−7`）与
  `JUNCTION_EXIT_REWIND_RAD=0.17rad`（C/TS 同步）。CLEARING 确认出口后再丢线时，
  保持航向朝弯内侧回 9.7°，补偿“枢轴早于转角”的 4 cm 横向偏差；`test_turn_handoff.c`
  已按新语义更新。轮轴接近距离 17/19/21/23/25 cm 扫描均无法通过 Q6，保持 17 cm。
  **仍缺**：失败轨迹里 EXECUTING 全程 `mask=0`、从未进入 CLEARING，故回正逻辑不生效；
  下一轮需在“到角后丢线 150 ms”也开启同样的有界回正（RoutePlanner 加
  `turn_rewind_active`，line_follow 转弯控制器使用），跨 4 个文件的小改动。
- 权威进度、命令与证据见 `docs/evidence/2026-11-06-distance-margin/README.md`。
  未烧录、未操作电机。


## 2026-11-06 新版赛道改造与首个完整闭合圈（历史，已被上方距离/节点规则取代）

- 用户提供新版赛道图（375.00 × 220.00 CAD 尺寸图 + 电路板渲染图），要求先改仿真器：
  赛道尺寸/走线更新，元器件做成可采样的实体（干扰项/记分项，大小按图片比例），
  然后再把固件与预设路径修到能跑完全程。
- **新版几何（取代旧版）**：中线左半 y=140（x=55..245）、右半 y=110（x=245..375），
  旧 y=120 不再存在；x=95 为 0..140/170..220；x=245 为 0..170；x=275 为 0..110；
  y=50 延伸到 x=375；x=345 为 0..50/110..220；六边形中心 (310,165)、右顶点 (345,165)；
  起终点 P 在左边框 (0,110) 电池符号处，起点朝北。x=55 的 y=140..220 仍为 5/5 cm 虚线。
  依据：用户新版 CAD 逐线提取（y=110/y=140、x=245 止于 170 等均由像素测量确认），
  电路板渲染图仅用于元件位置/形状比例（其整体长宽比 3:2 与 375×220 不一致，不用于尺寸）。
- **仿真器**（工作区外 `stm32car_simulator`）：`map_data.ts` 重写线段/六边形/27 个印刷元件
  （19 电阻 + 7 三极管 + 1 电池）；`isWhiteAt()` 让元件 footprint 遮住导线、只保留符号白笔画，
  `physics.ts` 8 路灰度改用它；`track_renderer.ts` 按真实 cm 画空心电阻、V+基极条、电池极板与
  新版尺寸标注。元件图样换算约 14.7×7.1 cm，超过 8 路传感器跨度 7.7 cm 无法穿越，
  故按图样比例缩至 55 %（电阻 8.0×3.8、V 口 7.0/深 3.6、笔画 1.3 cm）——**仿真标定假设**，
  实物尺寸须实测后调整。
- **固件**：`route_table.c` 方案 1/2/3 按新图重写，方案一 = 新版最小闭合圈（5 步、1190 cm），
  计数由实跑复核（顶边 55/245/275/345/右上角=5；右边框 y=50/y=110/右下角=3；
  底边 150/95/左下角=3；P 处电池=1）。路口证据与印刷元件解耦：新增
  `gray_is_component_pattern()`，删除“多区域无中心=SEPARATED”和“EDGE 窄线单侧”旧弱节点；
  `line_follow.c` 增加元件穿越锁存窗口（20 cm/1000 ms，真丢线仍 400 ms/8 cm）；
  入口降速预算 10 cm/1200 ms→24 cm/2000 ms，BRAKING 不再因单帧 mask=0 直接失败；
  `gray_sensor.c` 对“两侧外边+中心空白”不再按连续性选边。
- **验证**：仿真器 `node tests/replay.mjs 1 <dir>` 读取固件真实路径表，新赛道**首次完整闭合圈**：
  10394 周期 / 51.97 s，最终 ROUTE_FINISHED，P 处电池极板确认 STOP（数据在
  `docs/evidence/2026-11-06-new-track/`）。仿真器 `node tests/run.mjs` 退出 0（含新赛道整圈与
  “印刷元件不计数”回归），`npm run build` 成功；固件 `pio run` 成功（Flash 43300 / RAM 10388）。
  **主机测试套件未全绿**：`host-tests-continue.log` 中 56 项 PASS 后仍有夹具按旧语义
  （接近段时序、旧 EDGE/多区域弱节点、CLEARING 进入时机）需要同步；未完成前不宣称主机套件通过。
- **下一步**：把内部支路（y=140/y=170、y=40/80 方框）、虚线段、六边形环岛并入方案一
  （相距 30 cm 的前后节点在 24 cm 前伸传感器上会重叠：x=245 的 30 cm 折线、x=345..375 的
  30 cm 段必须绕开或改为直行通过，计数逐段用 replay 复核）；同步主机夹具；实测实物板尺寸与
  元件大小。未烧录、未操作电机。


## 全程目标进行中：2026-11-06（优先于下方历史实验）

用户明确允许修改两个项目、预设路径微调，并要求一直修到完整跑完。当前保留物理惯性（驱动120ms、滑行350ms、短刹80ms、有限加减速度），不再为通过旧轨迹测试回退物理模型。编码器/车身用同一轮程，GUI STOP后先滑行再自动暂停。C/TS普通90°动作有17cm轮轴接近阶段、接近目标角才完成；删去不符合纯计数授权的段末回退。方案1前8动作无恢复、底边真实4口后转弯；仍错过x345的30cm短段，随后环岛失败。新原生几何测试与仿真物理测试通过；完整C套件尚失败（旧夹具假定立即起转/0.8rad完成），不能宣称全绿。C/TS刹车距离/安全减速度尚有待对齐的原有及原型差异。失败的路口缓存/大屏蔽窗口/内轮预降速原型已撤销。权威进度、命令与下一步见 `docs/evidence/2026-11-06-full-course/README.md`；下一轮直接续做30cm段/HEXAGON，勿重试已否决的简单宽线缓存。不访问硬件、不烧录。

## 当前工作边界

本项目是 STM32 八路数字灰度巡线小车，完整方案见 `README.md`。

**2026-10-14 用户明确授权进入 C/HAL 固件编码阶段，并授权决定接线。** 用户确认 MCU 为 STM32F103C8T6、驱动为 TB6612FNG、八路灰度为 GPIO 数字输出。

- 允许创建/修改固件、测试、项目配置与文档，并执行主机逻辑测试和 PlatformIO 构建。
- 当前交付不烧录、不操作电机或写入硬件；硬件验证按后续实际授权与接线确认推进。
- 引脚分配已落实到 `include/board_config.h`，真实接线、电平、轮向和赛道效果仍未验证。
- 晶振未知，使用 HSI/2 × 16 的 64 MHz 系统时钟；不假定本板外部晶振为 8 MHz。
- 控制参数为未标定初值。源码实现、主机测试、交叉构建及实车验证必须分别报告。


## 2026-11-05 不数路口/见到路口就转（当前优先）

- 用户报告“不数路口、检测到一个路口就直接转弯”，授权 ST-Link 只读且不要求固件一致性。短暂停核读取 SRAM 16 KiB 与 route 表/关键函数后 resume；未复位/烧录/请求 START。现场 index=0、junctions_seen=4、三次 ACTION_TIMEOUT 恢复；首项 CUSTOM_TURN -90 在约63°捕获出口线后被位置PID拉平，到不了90°，超时恢复保留计数1已满足，随后每个路口都被立即当目标。
- 源码修正：`junction_count>0` 时计数是动作唯一授权，`segment_length_cm` 只用于速度/减速包络和距离耗尽后的低速搜口，不再提前转向；计数0旧表项仍按长度。`CUSTOM_TURN ±90°` 与 LEFT/RIGHT 几何相同，捕到连续居中窄出口后立即停止强转、交回位置PID并进入CLEARING；非90°自定义角仍要求到角，避免越过出口线丢线。普通转弯/直行/HEXAGON/计数索引/入口门禁/阶段时限/丢线恢复及全部反馈保护不变。
- 回归：`test_total_distance` 覆盖距离耗尽后第2、3个路口仍直行、第4个才执行；`test_race_review` 间距矩阵改为仅计数授权；`test_turn_settling` 覆盖自定义90°捕线后交回位置PID并离口、135°仍保留角度门禁。生产表仍为用户工作树的 CUSTOM_TURN -90、计数1/4/2/3、长度60/180/60/200，未改表值。
- 现场只读、未烧录、未操作电机；完整主机套件退出0（97行PASS），项目内 core `pio run` 成功，Flash42604B/RAM10356B；实车待复测。

## 需求与控制结构

- 8 路传感器必须分别使用 8 个 GPIO 数字输入，不擅自改成 ADC、I²C、SPI 或 GPIO 扩展器。
- 2026-10-19 用户进一步授权双环控制、预设路径表 + 编码器定位、路口 FSM 和元器件图形干扰保持航向；STOP 也须在距离窗口内确认路口。轮径、输出轮四倍频计数与轮距暂未知；编码器模式保留标定门禁。用户随后要求增加编译开关 `ENCODER_CONTROL_ENABLED`，默认 0 为普通 PWM 模式，1 启用编码器和双环。
- 开关为 0 时，白线位置 PID 直接输出非负 PWM，不初始化/读取编码器，不要求尺寸标定，不运行厘米路径/路口动作或表中 STOP callback；干扰仅做限时历史 PWM 差值衰减，不能称为航向闭环。
- 开关为 1 时，使用白线横向位置 PID 外环，输出左右目标速度差（cm/s）；左右轮各自速度 PID 内环通过编码器反馈输出非负 PWM。干扰阶段冻结位置 PID，使用编码器航向保持。
- 2026-10-22 新增独立 `PRESET_ROUTE_ENABLED` 编译开关，默认 0 为仅巡线；1 启用预设路径/路口/STOP，须同时开启编码器，否则编译报错。仅巡线不校验或运行路径表，不采用表中速度、不受路径窗口/路段超时限制，也不分派路径成功回调；编码器仅巡线使用 `LINE_FOLLOW_SPEED_CM_S`，保留标定门禁、双环、干扰航向保持及所有非路径停车保护。
- 差速底层参考 `/Users/zhendong/Documents/RemoteCar_wifi/remote_car`，重点阅读 `src/main.c`、`include/main.h` 及其配置。
- 可借鉴 `drive()`、`set_wheel()`、指令限幅和 PWM 映射；不要直接搬入遥控链路和串口命令超时逻辑作为巡线条件。
- 当前配置是 `genericSTM32F103C8` + `stm32cube`。参考工程的 `bluepill_f103c8`、晶振和 PWM 时钟不是本项目已确认配置。
- README 的接线表与固件一致，是用户授权选择的接线方案；接入硬件前仍需确认模块电平、实际接线及轮向。

## 不可混淆的数据语义

1. 原始 `raw[i]` 白色为 0，黑色为 1；深蓝底预期为 1，但必须用真实材料确认。
2. 2026-10-22 新增 `include/control_config.h` 中的 `GRAY_INVERT_ENABLED`：默认 1 巡白线，传感器层执行一次 `line[i] = 1 - raw[i]`；0 巡黑线，执行 `line[i] = raw[i]`。随后统一以 1 表示目标线。下文沿用的白线/全白语义在黑线模式对应目标黑线/全目标线；`white_count` 保留字段名但统计目标线路数。两种极性独立于编码器与路径开关，修改后均须重编译。
3. S0 到 S7 固定为从车体前进方向看左到右。等间距初始权重为 `[-7, -5, -3, -1, +1, +3, +5, +7]`。
4. 仅对有效、可确定目标的观测计算加权平均。没有有效通道时禁止除零；全白、多分离区域不能简单当成居中。
5. 采用 `error = position - target`，目标为 0；正值表示白线在右侧。
6. 对应差速混合为 `left = base + correction`、`right = base - correction`。编码器模式混合 cm/s，PWM 模式混合 PWM 指令；轮向确认后，正修正应使左轮目标速度或 PWM 较大、右轮较小，车向右转。
7. 保留有符号运算和足够的小数精度，避免无符号负权重或整数截断破坏位置计算。

## 编码阶段的实现约束

- 用 C 与 STM32Cube HAL，保持传感器、PID、电机、巡线状态机及初始化职责清楚。
- 集中配置引脚、通道顺序、权重、PID、周期、PWM 边界、轮向、滤波和超时参数，避免散落魔数。
- 固定控制周期；PID 明确使用 `dt`。先以 P、PD 调参，再视需要启用积分；不把调参步骤误写成取消 PID 需求。
- 必须有积分限幅/抗饱和、微分滤波及启动/停止/丢线/重获白线时的历史处理。
- 正常巡线先使用非负且限幅的 PWM；反转、原地旋转和高 PWM 需有后续明确需求与验证。
- 左右轮静态修正及死区补偿属于开环校准，不能描述为速度闭环；零输出须始终保持停车语义。
- 保留 SWD，引脚与定时器分配必须检查冲突。驱动器刹车、滑行和待机行为按实际真值表及架空验证确定。
- 上电默认停止；初始化失败、采样/控制任务异常、持续丢线或歧义超时应停车。
- 控制链避免阻塞式等待。中断工作量保持有限，调试输出不可阻塞控制；共享数据与时基使用方式须明确。

## 虚线与丢线规则

- 无白线不是零误差，不用无效观测继续更新普通 PID。
- 当前运行状态为 `IDLE / TRACKING / GAP_HOLD / LINE_JUNCTION / STOPPED`；仅巡线只使用普通巡线/丢线状态，路径为 `ROUTE_DISABLED`。开启预设路径时路口采用 `FOLLOW → CANDIDATE → EXECUTING → CLEARING → 下一项`，最终轮 STOP 确认则停车后回调一次；非最终轮末项 STOP 直行并离口去重后回到第 0 项。
- 虚线、未确认全白/宽线/多区域与元器件图形按丢线处理，冻结位置 PID；编码器模式降速保持估计航向，PWM 模式降低基础 PWM、保留并衰减历史差值。均不进入旧的 SEARCH 寻线。
- 编码器模式航向来自左右编码器距离差；异常保持始终有终止时限，预设路径另有限制路口确认/执行/离口的时限；2026-10-23 按用户最新要求直接取消整段行驶时间限制。仅巡线不设路径路段超时，打滑误差需实车验证。
- 孤立噪声不能无限刷新无白线/歧义计时；恢复巡线需连续有效观测，并重建 PID 历史。
- 2026-10-23 最新用户要求：预设路径模式下，LEFT/RIGHT 在距离窗口内遇连续窄线后的整排骤变，优先按表强制转向，不要求当前仍在线或指定侧分支，不等待普通候选确认；其他路口在路径距离窗口、中心与目标分支、连续帧和前进距离联合确认后执行；多区域即使在传感器层选择了区域也不进入普通位置 PID。相同形状的图形仍可能误判，不宣称语义识别。
- 未检测到可靠白线时不启动盲行；进入 `STOPPED` 后需明确重启，不自动恢复电机输出。
- 距离用 cm、目标速度用 cm/s；编码器比例、轮径、轮距和方向须标定。PWM 仍是驱动强度，不是速度或距离。

## 后续验证与交付

- 实施顺序遵循 README：硬件确认 → 底层 → 位置 → PID → 实线 → 虚线/丢线。
- 逻辑验证至少覆盖：输入反相、中心/左右符号、无白线除零、全白与多区域歧义、PID 复位/饱和、差速限幅、虚线恢复及持续丢线停车。
- 架空验证左右轮与实际停车行为后，才进入低速赛道调参。
- 检查真实深蓝底、白线、虚线间隙与电量变化；逻辑测试不能替代实车验证。
- 编码后按实际 PlatformIO 环境构建。报告分别说明文档状态、编译/逻辑验证和实车验证，不宣称未执行的检查已通过。
- 功能、引脚或参数变更同步更新 README，说明依据与验证边界。参考工程仅作为只读依据，除非用户另有要求，不修改它。
- README 使用 Mermaid 维护总体架构与运行状态流程。模块、数据流、转向符号或状态策略变更时，同步修改图示及文字；图中明确区分正常 PID、间隙/歧义处理与独立停车路径，反馈来自白线位置。

## 当前实现与验证入口

- 固件使用 `gray_sensor`、`pid`、`speed_control`、`motor`、`encoder`、`odometry`、`route`、`line_follow` 分层；开关为 1 时左轮 PA8/PA9 使用 TIM1、右轮 PB6/PB7 使用 TIM4 TI12 四倍频，TIM3 始终保留 PWM；配置见 `board_config.h`、`control_config.h` 与 `motion_config.h`。
- 2026-10-23 用户要求“代码是什么就编译什么”：PlatformIO 只保留 `genericSTM32F103C8`，构建使用 `pio run`，一键上传遵循头文件；主机逻辑测试为 `sh test/run_host_tests.sh`，不需要连接开发板。
- 固件模式以 `include/motion_config.h` 为准，颜色以 `include/control_config.h` 为准，不增加通过编译环境覆盖模式的入口。当前编码器/路径均为 1、巡黑线为 0、标定确认已按用户要求设为 1；轮径 4.8 cm、每圈计数 1560、实测轮距 14.5 cm、方向 -1/+1，左侧依据启动后原始计数 65527 的回绕现象修正，修正后实车待复测。主机测试仍独立覆盖三个模式组合。
- 上电为 `IDLE`，PB10 接地按键一次按下请求启动/停止；启动必须有连续有效白线。不增加自动启动。
- 停车通过 STBY 拉低进入待机，不能称为已验证短刹；左右单轮零 PWM 与全车停车的电气行为不同。
- 控制周期 5 ms，PID 使用实际间隔；单次控制间隔大于 15 ms 锁定故障停车。控制计算耗时用 DWT 周期计数器精确测量（`g_diagnostics.task_duration_us`）：单周期 ≥5 ms 只记录，连续 2 周期超预算或单次 ≥10 ms 才锁存故障，且只在受控行驶时 arm（2026-11-08 修正，详见文首新条目）。
- IWDG 提供任务卡死后的复位退路，实际 LSI 超时和硬件复位停车效果待验证；不得冻结看门狗后宣称调试暂停会安全停车。
- 2026-10-23 用户要求 START 后 1 s 加速、提高路径目标及优化直角转弯；当前保留用户表内 40 cm/s 并同步轮目标上限至 40 cm/s，按实际 dt 用 1 s 启动包络规划目标，未证明实测轮速达成时间。在路口距离窗口起点前 5 cm 按速度平方随剩余距离插值开始减速，到窗口起点基础目标不超过 10 cm/s，转弯仍不超过 6 cm/s；转弯/连续中心出口线确认后进入离口即按 160 cm/s² 向下一项目标加速（6→40 目标约 0.213 s），保留 3 cm 去重后再推进路径索引与重建里程基准；下一段低速及短段减速包络仍生效；转弯内轮目标 0、外轮目标 12 cm/s，1.25 rad 后外轮降到 6 cm/s，0.70 rad 后若出现单一窄出口线则用位置 PID + ±90° 航向捕获，基础目标上限 6 cm/s；至少 1.35 rad 且连续中心线才退出。未倒转、不烧录。
- 丢线/干扰从最后稳定观测起 400 ms 停车；编码器模式另有进入异常后 8 cm 上限，任一先到即停。孤立有效帧与原因切换不能续时，先检查截止时限再接受恢复。路口确认 100 ms、至少 3 帧且前进 0.1 cm；动作与离口累计 4500 ms。整段行驶不设时间限制，不保留固定或按长度计算的超时预算，route_elapsed_ms 仅供诊断；距离窗口仍独立生效。route_failure 区分越窗、候选/动作超时及异常转角，旧编号 3 停用，其余编号保持；此次直线停车尚无快照，不能将源码修复视为实车根因已确认。明确 START 仍重置路径到第 0 项。
- 以上数值为初值；修改后同步逻辑测试和 README，仍需实车标定。

- 2026-10-23 用户补充转弯后沿出口线低速直走后停车，仅一次成功加速。继续保留快速恢复修改，新增软件停车前锁存 `g_diagnostics.stop_snapshot`（阶段/原因/灰度/计数/转角/时间/清零前目标与实测轮速）及速度故障子码/轮侧。快照首次停车后保持至接受 START，拒绝 START 不覆盖；复位/断电丢失，硬故障/初始化失败不保证有快照。主机复现了中心线与前进计数存在但转角未达 1.35 rad 时持续低速捕获、最终 4500 ms 超时的可能过程；没有实车快照，不能认定该过程就是实车根因，不擅自取消转角/丢线/反馈保护。

- 2026-10-23 用户在独立 `encoder_distance_test_stm32` 工程实测旧比例下目标 1 m 实走 1.53 m；加入 `ODOMETRY_DISTANCE_SCALE=1.53` 后用户确认距离正确，并要求同步当前工程。主工程里程层统一将左右每计数距离乘 1.53，连同轮速反馈与估计航向使用同一尺度；轮径 4.8 cm、每圈计数 1560、轮距 14.5 cm、方向 -1/+1 及路径表/速度/保护配置保持原值，不能再重复补偿路径距离。用户确认的是独立直线测距，主工程完整路径及转角效果待实车复测。

- 2026-10-23 用户确认中途停止已解决，反馈直角边缘不转弯就停车；本次 LEFT/RIGHT 支持至少 3 路中心+分支，或窗口内连续 3 帧中心窄线后、250 ms 内且前进不超过 1.5 cm 的至少 2 路目标侧单一边缘分支，再经原连续帧/前进距离确认。孤立/过期/反向证据拒绝，STOP/STRAIGHT 仍要求同时中心+分支至少 4 路。实车根因与修正效果待复测。
- `ROUTE_REPEAT_COUNT` 位于 `motion_config.h`，当前 0 无限循环，1 单轮、N 共 N 轮。非最终轮末项 STOP 确认计轮后按直行/离口去重返回第 0 项，重建首段里程，不重置启动包络、不回调；最终轮 STOP 才停车回调。START 清零轮数，循环需要赛道实际闭合且首段距离适配末项离口完成点。

- 2026-10-23 整排骤变入口使用极性转换与多数滤波后的 line_mask；前一帧须为连续 3 帧窄线之一且间隔不超过 15 ms。本帧全丢线，或至少 2 路目标且翻转至少 4 路/目标数增加至少 2 路/至少两路翻转后宽线或多区域/窄线位置跳变至少 4 权重，立即按当前 LEFT/RIGHT 执行；平滑 2 权重横移不命中强制分支，普通候选规则仍独立生效。STOP/STRAIGHT、距离窗口、故障及入口已到期的丢线保护保留；转弯退出仍需转角与中心线确认。route_turn_forced 诊断保持到切段或 START。形状阈值不代表曲线语义识别，窗口内虚线丢线或干扰也可能触发，未烧录/实车验证。


2026-10-23 路口间距离修正：用户确认表内后续距离为两个路口中心间距离。动作触发点暂作路口参考点，转弯与离口用 `ds × sinc(dheading/2) × cos(中点航向 - 出口航向)` 积分出口方向位移（LEFT/RIGHT 为入口方向 ±90°，STRAIGHT 为入口方向）；离口中预看下一段实际进度，切段基准为当前累计里程减出口位移。离口去重仍至少 3 cm，但不再丢弃这段进度。轮轴中点圆弧已在原始里程内，不应再重复加整段弧长。该模型不补偿触发点与几何中心的偏移或打滑，第二次失败的实车根因待快照/复测确认。入弯前减速区间为 5 cm、基础低速上限 10 cm/s，转弯动作仍保留原速度。


2026-10-23 实车停车快照与捕获修正：第二次 LEFT（索引 1）停车原因为 `LINE_STOP_ROUTE` / `ROUTE_FAILURE_ACTION_TIMEOUT`，4500 ms 时仍在 EXECUTING，估计左转 1.346519 rad，小于最小退出 1.35 rad；出口单线 position=+1，左右目标约 5.9976/6.0024 cm/s。位置 PID 与航向项抵消是源码可复现的停滞机制。捕获阶段未到最小退出角时，增加期望方向半差下限 `JUNCTION_CAPTURE_MIN_TURN_CM_S=0.8`，并受当前基础目标限制；仍须达到 1.35 rad 且连续中心线才进入离口，保留反转角/最大角/动作超时与速度反馈保护。实车修正效果待复测。

`include/control_config.h` 新增 `LOST_LINE_STOP_ENABLED`（默认 1）：1 保留丢线/歧义保持的 400 ms 或编码器 8 cm 超限停车；0 继续低速保持至连续有效线恢复，位置 PID 保持冻结，PWM 历史差值衰减到零后钳位，避免长时间保持后反向增长。开关不允许无线启动，不自动重启 STOPPED，不关闭路径窗口/路口动作时限/编码器与控制时序故障/按键停车；关闭时车辆可能持续离开赛道，需要人工停车条件。修改头文件后重编译，不增加 PlatformIO 环境入口。


2026-10-23 第二次实车停车复测：索引 1，ACTION_TIMEOUT，动作 4500 ms；转角 -1.347363 rad，出口 line_mask=0x30、position=2、单区域；左右目标 5.2/6.8 cm/s，实测 5.958171/6.087713 cm/s。上次最小差速已体现在目标里，但实际轮差不足，仍可能停滞在严格 1.35 rad 门槛之前，不能把理想目标跟随回归当成实车修复证据。

新增有界出口退出条件：原来的转角至少 1.35 rad 且连续 3 帧中心线仍可直接退出；另外允许转角至少 `1.35-0.05=1.30 rad`（约 74.5°），且单一区域窄中心出口线连续至少 100 ms、期间前进至少 0.5 cm，然后再经原连续帧确认退出。角度不足、静止、宽线/多区域、证据中断均不能使用该条件；任何一次中断清空出口候选，动作 4500 ms、反向和最大角度保护保留。进入离口后仍立即预看下一段目标加速。前进距离来自车轴中心编码器里程，不代表已验证真实出口几何。仍需实车验证侧滑/偏航与出口捕获。

丢线开关保持用户当前 `LOST_LINE_STOP_ENABLED=0`，不自动改回 1；本次停车为路径动作超时，该开关不控制它。


2026-10-23 第三次相同现象：短暂停核读取并恢复，路口代码 Flash 0x08003900 起 2048 B 与当时本地固件完全匹配，确认包含上一轮有界退出逻辑。第二次 LEFT 仍 ACTION_TIMEOUT，动作 4500 ms，角度 -1.346344 rad，line_mask=0x30，position=2，左右目标 5.2/6.8，实测 6.822185/5.900695 cm/s。RoutePlanner 中出口候选 pending=1，起点时刻 23900 ms，快照采样时刻 23910 ms，候选仅 10 ms、累计前进约 0.06656 cm；无法满足 100 ms/0.5 cm。快照未保存整段传感器历史，不能断言此前每次清零的具体原因。

源码修正：近角度出口候选累计使用单一区域窄线（不再要求每帧中心位置），角度下限仍为 1.30 rad，持续 100 ms、前进 0.5 cm；最终退出仍要求原连续 3 帧中心线（|position|≤2）。因此中心附近位置 2/3 横移不会反复清空“已捕获出口”证据。无线、宽线、多区域或角度低于下限仍清空证据；超时/转角保护保留。不再以增大差速或延长超时替代退出确认。快照新增 exit_candidate_pending、exit_candidate_age_ms、exit_candidate_progress_cm、exit_confirm_samples，供后续明确哪个门禁未满足。当前丢线开关 0、第四项 RIGHT 保留。


2026-10-23 第四次停车快照：板上路口代码与读取前本地最新版本对应区域匹配。第二次转弯已从 EXECUTING 成功进入 CLEARING，软件停车前状态 TRACKING，基础目标已升至 14 cm/s（不是实测车速）；左右目标 17.600002/10.400002，实测 7.516083/4.566621 cm/s。出口候选累计 900 ms、5.539398 cm、确认 3 帧；进入离口后仅 0.288437 cm，却耗尽动作和离口共享 4500 ms，触发 ACTION_TIMEOUT。此前出口修正确已生效，但共享预算导致晚完成转弯后无法离口。

最新阶段时限：EXECUTING 保留 JUNCTION_ACTION_TIMEOUT_MS=4500 ms；确认出口转入 CLEARING 时 phase_ms 重新建立一次，并使用 JUNCTION_CLEAR_TIMEOUT_MS=1500 ms。离口更新不会反复刷新计时，仍需至少 3 cm + 连续窄线才推进表项。两个阶段合计最多约 6000 ms；故障号 ACTION_TIMEOUT 保留，通过停车前路径阶段区分转弯/离口超时。route_phase_age_ms 为当前阶段年龄。入口/出口、里程、速度配置和当前 LOST_LINE_STOP_ENABLED=0/第四项 RIGHT 均保持。

新增晚完成转弯（4400 ms）后跨过旧总时限仍可离口的回归，同时验证离口独立超时仍停车。实测轮速在快照时低于目标，不能把目标升速当成实测跟随已达成；本次未标定速度 PID 或验证实车效果。


2026-10-23 用户反馈连续数弯成功后在 IMG_0996 位置停车，暂时没有本次快照，原因未确证。按要求改为表内路口标称位置前 5 cm 才开始减速（不再减 tolerance，首段 99 cm 开始、104 cm 到 10 cm/s）；提前在窗口内确认路口仍立即低速动作。出口正常转角 1.30 rad，有界出口下限 1.25 rad、连续单一区域窄线 50 ms 且净前进 0.25 cm，最终仍需 |position|≤2 连续 3 帧；无线/歧义/不足角度清空候选。确认出口即按下一段加速，保留 3 cm 去重、动作 4500 ms 与离口 1500 ms 独立时限。保留用户已有路径表 50 cm/s，并将轮目标上限同步到 50，避免路径校验拒绝。LOST_LINE_STOP_ENABLED=0 保留。未烧录，停车根因、出口精度与实际减速效果待实车验证。


## 2026-10-30 路口计数与动态减速重构（当前规则优先）

依据用户指定计划：https://app.notion.com/p/3f8c2c8fcde6800783fee3745c60f292 。在 `new` 分支实施，先落本文再改固件。以下取代历史距离窗口、距离直行通过点和自动恢复跳段规则。

- RouteStep 使用 junction_count、action、angle_deg、cruise_speed、turn_speed、corner_arc_enabled、final_segment_length_cm。junction_count 从上个动作离口确认后计数，至少为 1；所有方向路口均参与计数，STRAIGHT 和 STOP 也必须确认真实路口。距离永不触发动作或补计。
- 通用检测采用中心历史和左右任意分支的多帧/位移证据；真实失线、单帧骤变仅是异常，不直接计数。每个路口确认一次后锁定，稳定窄线、时间、少量位移共同离口才能解锁。经过非目标路口保持直行且不推进路径索引。
- 最后一段长度基准为上个路口离口确认点到目标路口灰度触发点。junction_count > 1 时仅在倒数第二路口离口后启用规划。0 禁用距离规划，不据历史中心距离臆造该测量值。
- braking_planner 仅输出速度上限/失败信息，使用 sqrt(v_turn²+2*a_safe*s)；安全减速度未实测时禁止启用距离规划。距离耗尽保持低速搜口，独立搜索超时/超距停车。目标路口确认后实际轮速过高先减速，超时或越过停车，不能高速强转。
- 转向继续用 MPU6050 相对航向，编码器速度闭环和灰度出口连续确认；自定义角须满足角度和出口证据，不允许动作超时在线豁免角度。保留错向、过转、出口失效、数据失效、俯仰和任务故障停车。
- 路径模式强制有界丢线停车，历史 LOST_LINE_STOP_ENABLED=0 只适用于非路径实验。停车后不自动续跑，人工 START 重置路径和计数。
- 反向制动默认禁用；本次不以未验证的负 PWM 制动替代安全速度规划。短路制动接口须保持与 STBY 待机语义区分，硬件效果待测。OPPORTUNISTIC_FALLBACK_ENABLED 默认 0，按计划待主方案实测后另行实施。
- 修改 README 总体架构/状态 Mermaid 和回归测试。覆盖方向无关计数、去重、连续短弯、失线不计数、距离耗尽不转向、搜索界限、过速入口、自定义角、STOP/循环、IMU/速度故障和三个控制模式。仅运行主机测试与 pio run，不烧录、不操作电机。

## 2026-10-30 成绩优化审查修正（当前规则优先）

用户要求全面审查并以提高疯狂电路成绩为目标修复；确认小车最高可能达到 5 m/s（500 cm/s），`ROUTE_REPEAT_COUNT` 保持 0。电机/编码器极性与 dev 分支逐项一致（左 IN1 低/右 IN1 高、编码器 +1/−1、YAW_SIGN +1），仅 `ODOMETRY_DISTANCE_SCALE=2.15` 与 dev 的 2.21 不同（此前有意修正）。

- 速度体系按 5 m/s 修正：新增 `VEHICLE_MAX_SPEED_CM_S=500`；`WHEEL_TARGET_MAX_CM_S=500`、`ODOMETRY_MAX_SPEED_CM_S=650`（1.3 倍余量，超限仍按计数跳变故障）；`SPEED_FEEDFORWARD=255/500≈0.51`（旧 3.0 会在约 85 cm/s 饱和使差速失效）。均为待实测重标初值。
- `targets()` 改逐轮 [0,MAX] 限幅：基准等于天花板时不再把差速钳零，转向方向永远保留；GAP_HOLD 航向保持在满速基准下恢复有效。
- 转弯混合改 `turn_targets()`：外轮定速（表内 turn_speed），内轮=外轮−2|半差|，圆弧几何比不变，航向修正可正向加强到内轮为零；外轮不超 turn_speed。反向仍受限，不引入负轮速。
- 路过路口提速：新增 `JUNCTION_PASS_SPEED_CM_S=60`，CANDIDATE 仅目标路口降到 turn_speed，CLEARING 直行按过路速度且可靠单线时用位置 PID 居中；STRAIGHT 动作不设入口轮速门禁。转弯/STOP 入口门禁保留。
- 入口 BRAKING 限界放宽为 1200 ms / 10 cm（原 500 ms / 2 cm）；仍撤去正向输出滑行降速，不能及时降速仍停车，反向制动保持禁用。
- 出口增加有界角度余量：目标角 95%（`JUNCTION_EXIT_ANGLE_MARGIN_RATIO=0.05`）凭加倍出口证据（100 ms / 0.5 cm）可离口；满角度仍 50 ms / 0.25 cm。动作超时仍不能豁免角度，错向/过转/超时保护不变。
- 离口去重 `JUNCTION_COUNT_CLEAR_MS/CM=50 ms / 2 cm`（原 30 ms / 0.5 cm），防同一路口尾缘重复计数；相邻路口间距不足 2 cm 时可能漏计，须实测核对。
- 歧义（宽线/多区域）限速 `AMBIGUOUS_SPEED_CM_S=80`；完全丢线仍按 `HOLD_SPEED_CM_S=40`。路径模式丢线保护不变。
- IMU 数据失效停车不放宽（与 2026-10-30 计划及 spike-rejection 测试一致）。`ROUTE_REPEAT_COUNT` 按用户要求保持 0。
- 主机测试全数通过（导航用例 clear 证据同步为 40 帧），`pio run` 成功。未烧录、不操作电机；所有新数值为初值，需实车标定。

## 2026-10-30 快速出口切回巡线（当前规则优先）

- ST-Link 停车快照显示首个 LEFT 过转保护，20 ms 抽样中出口线从位置 -2 到 +1 后离开中心；未检查固件一致性。用户要求此时切回巡线。
- 满目标角后连续 3 帧居中单区域窄线即进入 CLEARING 并切回位置 PID，不再附加 50 ms/0.25 cm；95% 至未满目标角仍需 100 ms/0.5 cm 和连续帧。CLEARING 的 50 ms/2 cm 去重、角度/超时保护保留。更快切换可能误捕图形，实际轮速响应及效果待实车验证。未烧录。

## 2026-10-30 初始化速度与失败重试

- 上次只读诊断为 IMU 校准失败阶段 7，中位数 -2006、中央跨度 2305 LSB；未检查固件一致性，噪声来源未知。
- 校准每窗 32 样本（160 ms），最多 5 窗，原零偏/跨度门限不变；正常首窗名义 760 ms，五窗名义 1400 ms，不含 I²C 通信及重试。短窗口可能漏掉慢扰动，待实车评估。
- 初始化失败保持 STBY 低，松开后按键重试初始化；成功后必须另一次松开再按才 START。I²C 外设每次完整初始化先复位；无自动运动、不绕过 IMU，运行中的锁定故障不变。初始化及等待重试在 IWDG 启动之前。
- 主机驱动重试测试和完整测试通过，pio run 成功；主机没有模拟 main 按键重试完整流程，未烧录、未实车验证，不保证持续硬件异常下可以启动。

## 2026-10-30 用户授权 IMU 故障降级（当前规则优先）

- 用户明确要求 IMU 初始化失败不阻塞 START，运行途中失效切换编码器测角。本规则取代历史 IMU 失败锁定停车及按键仅重试初始化策略。
- 上电仅执行有界 IMU 初始化，失败后继续建立控制循环；有效线、尺寸标定、路径合法及非 IMU 故障门禁仍保留。START 不触发阻塞校准或自动盲行。
- 运行中首个无效/非有限 IMU 航向使航向来源锁定到编码器；从当前累计航向加当帧轮差，不清零路径角度或里程。本次上电不自动恢复 IMU，START 不解除降级，复位后才重新尝试 IMU。
- 不在运动时初始化 IMU；降级后不继续重复访问失效 IMU。诊断记录来源、降级原因及时刻，停车快照保留来源。IMU 不可用意味着基于 IMU 的俯仰检测不可用；已锁存的俯仰停车不可因降级自动解除。
- 编码器轮差使用现有 0.77 航向比例及 2.15 距离尺度，可能因打滑/速度/地面而偏差；不宣称降级精度等同 IMU。保留按键、编码器、调度、丢线和路径保护。不烧录、不操作电机。
- 验证：完整主机套件退出 0，另行重跑最新 IMU 降级定向回归通过（左右镜像、无效标志/NaN、失败当帧轮差、连续航向、下一段、显式再启动保持来源、编码器/时序锁定、俯仰锁存不解除）；真实 IMU 驱动失败接控制器 START 通过。pio run 成功，Flash 33660 B / RAM 3904 B。未模拟 main 的完整 HAL/按键流程，未验证真实 I²C 超时是否仍满足 5 ms 任务预算；超预算仍停车，不宣称任何 IMU 硬件故障下保证持续运动。

## 2026-10-30 首弯后在线停车：离口去重证据

- 用户授权 ST-Link 读取且明确不检查固件一致性。本次运行中批量 RAM 读取不可靠，弃用；短暂停核读取 SRAM 4096 B 后立即恢复，未读 Flash、未复位、未烧录、未操作电机。按本地 ELF 类型解析，不声称板上固件一致性。
- 锁存停车原因 LINE_STOP_ROUTE / ACTION_TIMEOUT，停车前 CLEARING、索引 0、计数 1；阶段年龄 480 ms、离口 20.0658 cm，命中 20 cm 超距而非 1500 ms 时限。灰度 0x04、单区域位置 -3，速度故障 NONE，IMU 正常。首弯已确认出口，尚未离口推进到索引 1；不能归因于第二项直行路口计数。
- CLEARING 去重使用连续有效单一区域窄线，不再要求每帧 |position|≤2，避免正常位置 PID 横向回线清空已确认的出口证据。仍要求 3 帧、50 ms、2 cm；无线、宽线、多区域、采样中断清空证据，1500 ms / 20 cm 限界不变。EXECUTING 的转角与中心出口确认完全不变，不自动续跑、不跳段。路径表、速度、极性与降级配置保持原值；效果待实车复测。
- 验证：新增回归修正前失败，修正后完整主机测试退出 0；`pio run` 成功，Flash 33640 B / RAM 3904 B，`git diff --check` 通过。原始 SRAM、解码、布局和测试/构建日志归档在 `docs/evidence/2026-10-30-post-left-clearance/`。未烧录，实车效果待复测。

## 2026-10-30 无法启动：右轮反向保护只读诊断

- 沿用 ST-Link 读取授权，短暂停核读 SRAM 4096 B 与 GPIOB IDR/ODR 后立即恢复；未检查固件一致性、未读 Flash、未复位/烧录/请求 START。按本地 ELF 解码。
- 按键与 START 各1次，START 已接受；3657 ms 启动，4472 ms（815 ms后）锁存 LINE_STOP_ENCODER / SPEED_FAULT_REVERSE，右轮 wheel=2。目标0/2.607883 cm/s，反馈0.648664/-0.593796 cm/s；灰度0x08、位置-1，路径FOLLOW/索引0/计数0且无路径故障。该次不是离口或启动门禁失败。
- IMU 地址/身份探测失败（阶段2），1542 ms已降级编码器，未阻止START；俯仰监测不可用。小负反馈来源尚不明，可能低速抖动/回弹/外力或真实方向/信号问题，不据单个绝对计数反转极性、不关闭保护。编码器故障锁定不能由START清除，需排除原因后复位；助手未执行。
- 本次仅归档证据与主机复现，不改固件配置。快照输入触发右轮反向与故障锁定回归、生产配置START测试均通过ASan/UBSan；未重新构建或烧录。证据位于 `docs/evidence/2026-10-30-start-reverse-stop/`。

## 2026-10-30 再次无法启动：单计数量化与有界反向确认

- 新只读快照：IMU 正常，START 于1705 ms接受，1715 ms即右轮 REVERSE 锁定；右目标0、反馈-0.593797 cm/s。按键/START各6次，后续请求为REJECTED_FAULT。与上次815 ms后停车不同，未检查固件一致性、不复位/烧录/请求START。
- 生产比例下，静止速度基线上5 ms内一个反向计数，经30 ms轮速滤波得到约-0.593796 cm/s，足以越过旧-0.5立即锁定阈值。只能确证软件敏感性，不能认定实车计数来自噪声或回弹。
- 反向反馈采用独立左右确认：低于-0.5 cm/s立即撤去双轮驱动并复位速度PID，持续50 ms或累计反向反馈距离0.1 cm任一达到即REVERSE锁定；达到-5 cm/s立即锁定。计时/距离使用实际dt，非负或回到阈值内才清除该轮连续证据，零目标也检测；不翻极性、不取绝对速度、不禁用保护。瞬态未确认只暂时禁用输出，不进入STOPPED；持续故障仍须复位，START不可解除。
- 以上界限为未实测初值，负反馈确认期间为STBY低待机，不是已验证制动；可能延迟低速真实反向的故障锁定，但确认期间不驱动。路径/里程/任务保护继续运行，未烧录、不操作电机。修改README、回归与构建验证后记录结果。
- 验证：新增回归旧逻辑失败，修正后完整主机测试退出0；最终补充用例在反向制动0/1下ASan/UBSan重跑通过。`pio run`成功，Flash34084 B / RAM3920 B，`git diff --check`通过。归档在 `docs/evidence/2026-10-30-start-reverse-retest/`。SpeedControl字段改变RAM布局，归档解码沿用读取前旧布局，不以新ELF覆盖旧证据；未烧录、实车效果待验证。

## 2026-10-30 转弯鲁棒性修正（实施边界）

- 用户反馈转弯时而成功、时而过转；本次没有新实车快照，不认定实车根因。先补回归，再修正源码可复现的到角无线仍强转与出口立即高速加速。
- 接近目标角时降低外轮上限；使用当前航向来源的实际航向增量、实际 dt 和低通估计角速度，近角度以剩余角度比例项与角速度阻尼控制。到角但无线不得恢复固定强转，也不能仅凭角度判成功。参数为待实测初值。
- 转弯确认出口后，在 CLEARING 先按不高于表内 turn_speed 的低速上限位置巡线，完成原连续窄线/50 ms/2 cm 去重后才恢复下一段加速。取代历史“确认出口立即高速加速”，不改非目标路口直行策略。
- 保留满角3帧中心出口确认、95%角度较强证据、自定义角度、错向/过转/动作与离口时限、IMU降级及全部反馈保护；不改路径表、极性、标定、反向制动开关。不烧录、不操作电机。主机模型不能证明抓地/物理惯性或实车成功率。
- 验证：新增到角无线回归在旧源码失败（退出134），修正后完整主机套件退出0（57项PASS），覆盖两种极性和三个控制模式；新增左右镜像/135°/阻尼/低速离口/无线动作超时及真实IMU航向输入与当帧降级测试通过，生产0.77航向比例另行ASan/UBSan通过。近角度独立增益24与阻尼2.5配合，不延长3000 ms动作期限。`pio run`成功，Flash34420 B / RAM3924 B，`git diff --check`通过。证据在 `docs/evidence/2026-10-30-turn-settling/`。LineFollow增加4B字段改变后续RAM布局；历史快照须用读取时布局。未烧录，实车效果待验证；现有200→50的短段制动距离风险未由本修改解决。

## 2026-10-30 START 不稳定：现场并非启动拒绝

- 用户授权本次只读现场诊断，不复位/烧录/启动电机。STBY低预检查后短暂停核读取SRAM4096B并请求resume，未读Flash、未冻结看门狗、未核对固件一致性。
- 当前本地ELF直接解析出现非法字段，结果作废。离线重建删去上一轮角速度4B字段的旧布局候选（LineFollow2712B、诊断候选0x20000cb8），控制器与诊断两份快照/当前时基吻合；不等于确认板上版本，以下结果均以布局适用为前提。
- 按键/START各1次，START接受于950ms，6310ms首弯过转停车，间隔5360ms；索引0/计数1，EXECUTING、动作980ms，TURN_LIMIT，角度-2.10366535rad，无线，目标0/50、反馈4.47961044/42.0388794cm/s，速度故障NONE。停车时IMU正常，21480ms后才降级编码器，不把后续降级当作停车根因。
- 当前无线、STOPPED，无后续START请求记录；不能解释其他间歇性启动失败。本次不改启动门禁或反馈保护；最新转弯修正是否已上板未知，不自动上传。证据/布局模型/解码与主机定向结果在 `docs/evidence/2026-10-30-start-instability/`。

## 2026-10-30 再次无法启动：未收到START

- 沿用只读现场授权，不复位/烧录/请求START/写控制变量。运行态补读全零不可靠，弃用；短暂停核同步GPIO与SRAM4096B后请求resume，未冻结看门狗或核对Flash。
- 本地ELF直接解释此次布局一致，控制器/诊断吻合，但不宣称板上二进制一致。192687ms仍IDLE、START_NONE，按键/START均0、无停车快照和故障；raw/line均0、当前巡黑线无目标线。PB10输入上拉、IDR高、ODR上拉选择高，软件candidate/stable均0，changed_ms仍1537ms。IMU阶段2失败已1542ms降级编码器，未阻塞控制。
- 不能确认按错复位键、初始化前按压、短按还是硬件输入问题；需要确认实际按钮与时机，不改门禁/极性或关闭反馈保护。生产START回归ASan/UBSan退出0，不模拟main完整按键/HAL流程。证据在 `docs/evidence/2026-10-30-start-unable-recheck/`；本次未改固件、不重新构建或上传。

## 2026-10-30 按住START补测：灰度启动拒绝

- 用户确认先RESET再等3秒以上按START，不能以过早按压解释；随后在断电时拔开左右电机插头、控制板供电并按住START，授权只读输入验证。
- 短暂停核同步读GPIO/SRAM4096B后请求resume，无复位/烧录/写变量/控制请求。PB10低，candidate/stable均1，按键/START各1次；当前本地ELF布局解释一致，未核对Flash。
- START结果REJECTED_LINE，请求时raw/line=0x23（S0/S1与S5两个区域），读取时0x01、位置-7、valid_count=3；仍IDLE且无故障。明确请求因灰度门禁拒绝，恢复有效后不排队、继续按住不补启动。不是此次物理按键未识别或IMU阻塞的证据，不据此关闭歧义/无线门禁。
- 仅补回归与文档：0x23请求拒绝、0x01连续有效不自动启动、中心线稳定后新请求接受。板上未改固件；电机插头仍应保持断开，重新接线须先断电。证据在 `docs/evidence/2026-10-30-start-unable-recheck/held-start/`。
- 验证：追加回归后完整主机套件退出0、57项PASS，覆盖两种极性与三个控制模式，`git diff --check`通过；没有修改固件源或生产参数，本次不重新交叉构建/烧录。只能确定此次启动拒绝的灰度门禁，不证明0x23物理成因或所有间歇性启动均相同。

## 2026-10-30 启动即停：速度斜坡被位置曲线钳死（当前规则优先）

- 用户反馈“启动后电机动一下就停止”。沿用只读现场授权，STBY低预检查后短暂停核读取SRAM4096B并请求resume，未复位/烧录/写变量/请求START；本地ELF布局与控制器/诊断快照吻合（stop_snapshot 128B逐字节相等），未读Flash核对版本。
- 现场：START于8087ms接受（请求灰度0x10单线），9282ms停车，间隔1195ms；原因`LINE_STOP_ENCODER / SPEED_FAULT_STALL`，wheel=1；左右目标14.32/10.72 cm/s、实测两轮0、`distance_cm=0`、左右轮程0（编码器全程无计数）；`braking_slew.speed=15.07`、`acceleration=160`已饱和、`startup_elapsed_s=1`。IMU阶段2失败1542ms降级编码器，未阻塞启动。
- 源码可复现根因：`line_follow.c` 把最后路段速度斜坡 `braking_slew.speed` 每周期钳到 `max(左右轮目标)`，而该目标本身又由斜坡 × 位置曲线 `(1-0.35·|pos|/7)` 算出，形成衰减反馈，收敛于 `rise/(曲线损失)`：`pos=1` 约 15 cm/s、`pos=2` 约 8、`pos=3` 约 5。现场 pos=1、斜坡15.07 与理论收敛一致。目标过低使 PWM 只有约三成，车轮未能持续转动，350 ms 堵转保护停车——与“动一下就停”吻合，也解释历史证据中“基础目标仅14 cm/s、离口只走0.29 cm”。
- 修正：删除该钳位，斜坡只跟踪速度包络；包络下降仍由 `braking_slew` 的 cap 即时钳低，CANDIDATE/search/CLEARING 的状态限速仍走 `fminf`，上升仍受 `next_outer/next_base` 的 `rise*dt` 限制，不会跳变。堵转/反向/路径/丢线/时序保护与阈值全部保留。
- 回归：新增 `test_final_leg_ramp`（pos=1 持续加速应超过50 cm/s；包络骤降必须即时降到 turn_speed，该段仅在 `TURN_APPROACH_SLOWDOWN_ENABLED` 下检查）。旧源码该用例断言失败（退出134，`regression-before.log`），修正后通过。`sh test/run_host_tests.sh` 退出0、57项PASS；`pio run` 成功（Flash34392 B / RAM3924 B）；`git diff --check`通过。证据在 `docs/evidence/2026-10-30-jerk-stop/`。
- 本次只证明软件机制可复现并已修复；未烧录、不操作电机。现场两轮编码器计数全0，仍需确认电机插头重新接好后编码器确实计数（手转轮子看 `left_encoder/right_encoder`）；若修正后仍不动，属机械/接线/供电问题，不靠放宽堵转阈值掩盖。

## 2026-10-30 复测根因：编码器 3.3V 电源线脱落

- 用户复测仍“转一下就停”，只读快照显示斜坡已升至71.60 cm/s（旧钳位逻辑只能收敛到约15），证明斜坡修复已在板上生效；停车仍为 `SPEED_FAULT_STALL`，目标37.07/33.47、实测0、编码器计数全程0/0，`startup_elapsed_s=0.545` 说明37 cm/s是启动1秒包络的正常比例。
- 用户现场确认根因：**编码器3.3V电源线脱落**。6芯霍尔插头电机线导通而编码器供电断开，A/B相无脉冲，故“有命令、无反馈”，350 ms堵转保护按设计停车；同时解释此前拔插电机插头后连续三次计数全0、而拔插前编码器正常计数（左2985/右61116、实走72cm）。
- 两个问题独立且都真实：软件斜坡钳死bug已修复且回归证实（旧源码退出134）；本次实车停车由硬件断线引起，不得据此回退软件修复或放宽堵转阈值。证据在 `docs/evidence/2026-10-30-jerk-stop-retest/`。
- 复测顺序：先架空手转轮子确认 `left_encoder/right_encoder` 随转动变化，再架空试运行确认两轮均有正计数，最后上赛道低速验证斜坡与起步。未烧录、未操作电机。

## 2026-10-31 元件处停车与路口识别分型（当前规则优先）

- 用户要求先ST-Link诊断，再实施路口识别计划。短暂停核、STBY低时读SRAM4096B后立即resume；未复位/烧录/冻结看门狗/请求START。按读取前本地ELF解码两份128B停车快照一致，未比较Flash，不证明二进制一致。
- 本次为索引1第二项LEFT、计数4，EXECUTING中9758 ms触发`LINE_STOP_ROUTE / EXIT_LOST`；最后合格捕线9358 ms，时间正好400 ms、其后约5.31 cm，角度-1.71602 rad（左98.32°），灰度0x3b两区域。IMU正常、速度故障NONE。20 ms轨迹先0x01/0x03左边缘，后宽线/多区域，未确认居中窄出口；不是CLEARING去重或转角不足。不能据短轨迹确认上游计数全对或元件物理形状。
- 识别按证据分型：单一区域中心+明显侧分支保持3帧/0.1 cm；2～3路边缘L形、中心组至少2路+独立外侧区域的分离候选采用4帧/0.15 cm，最长100 ms。连续左右分支取交集，侧别不相容重新累计；三块及以上区域拒绝。转弯后短走廊交接保留原三帧门槛并新增同侧连续性。
- 重叠单一区域窄线以每帧不超过2权重逐步向边缘移动，锁存该侧横移抑制，直到稳定中心恢复；不能仅凭该边缘计数，突现L形仍可弱确认。新阈值未实测，可能漏掉与曲线输入相同的L形，不能声称形状语义识别。
- `follow.navigation_trace`路径运行每周期记录原始GPIO/滤波、计数、实际dt、航向来源、轮速、里程与前后路口状态/候选原因；128帧在5 ms下覆盖640 ms，包含停车帧并冻结，拒绝START不清空，接受START才清空。窗口起点缺少之前滤波/控制历史，不能冒充完整行程重放。IMU仅记录辅助信息，不新增未经验证的角速度否决门禁。
- 路径表、速度、标定、极性、IMU降级、转弯出口规则、400 ms/8 cm与其他保护保持；本次现场回放应继续EXIT_LOST，不以多区域强制成功/补计/跳段消除停车。真实最短特征长度和可识别速度尚缺实测，不提高检测速度。
- 原始SRAM/旧ELF/解码/20 ms CSV、修改前失败回归、测试和构建归档在`docs/evidence/2026-10-31-component-stop/`。新增结构改变RAM布局，后续诊断须保留读取时ELF；未烧录、未实车复测。
- 最终源码静止后完整`sh test/run_host_tests.sh`退出0、59项PASS，含两极性、三个控制模式；新定向回归两极性各490项检查。`pio run`成功，Flash36916B / RAM10156B，`git diff --check`通过。编译期间改头文件造成过一次主机布局混用ASan失败，单独归档，不当成通过结果；最终完整重跑通过。新固件完整诊断RAM范围已超过4096B，须按读取时ELF确定读长；实际控制耗时和识别率仍待实车验证。

## 2026-10-31 用户授权元件处有界直行找线（当前规则优先）

- 用户明确要求在元件处暂时找不到线时直走一段距离尝试找线。本条取代上一条“该现场回放仍必须在原400 ms停车”的行为限制，不取消其他停车保护。
- 转弯已捕线、至少目标95%转角后遇超宽/多区域，或转弯已确认出口/直行通过图形的CLEARING遇图形，允许单次低速保持航向恢复。有效转弯单一区域线仍按原出口处理；仅无线、未捕线、角度不足不能取得额外预算。已经过旧失线期限不能迟到开启。短中心走廊加新分支的真实相邻路口交接优先。
- 恢复外轮上限min(turn_speed,16 cm/s)，冻结位置PID，保持进入图形时航向（直行过口为原入口航向），当前IMU/编码器反馈加角速度阻尼保持直走；不追图形边缘、不补计、不推进路径项、不改变转角基准。12 cm或1200 ms先到即EXIT_RECAPTURE=8停车，不因原因切换/噪声续时。
- 连续3帧居中单区域至多3路才回原转弯/离口流程，自定义角度门禁保留。每次动作/过口只一次预算；原转弯时限、离口1500 ms/20 cm、错向/过转、反馈/俯仰/任务保护仍生效。确认离口时可保留已连续证实的中心历史供下一路口，不额外要求3帧空白走廊；非居中或无连续证据不可建立该历史。
- STOPPED不能自动恢复；不烧录、不操作电机。新增恢复年龄/距离快照与定向测试，参数未实测，不能保证在12 cm内越过元件或找到正确出口。证据见`docs/evidence/2026-10-31-component-recovery/`。
- 验证：新定向回归IMU关/开分别1536/1542项检查；完整主机套件退出0、61项PASS，两种极性/三个模式和已有相邻路口计数、速度/IMU/时序保护通过。`pio run`成功，Flash37748B / RAM10204B；`git diff --check`通过。旧路口实现首个恢复活动断言失败（退出134）。本次未重新读板、未烧录、未实车验证；新增快照字段改变布局，历史现场仍用读取时旧ELF。

## 2026-11-02 机械参数更新（当前规则优先）

- 用户明确变更机械尺寸：
  1. 轮子直径变为 65 mm（`LEFT_WHEEL_DIAMETER_CM=6.5f`, `RIGHT_WHEEL_DIAMETER_CM=6.5f`，原 4.8 cm）。
  2. 两轮中心间距变为 14 cm（`WHEEL_TRACK_CM=14.0f`，原 14.5 cm）。
  3. 轮轴中心至灰度传感器中心距离变为 24 cm（`GRAY_FORWARD_OFFSET_CM=24.0f`, `CORNER_RADIUS_CM=24.0f`，原 16.0 cm）。
- 代码、测试用例与相关文档（`include/motion_config.h`, `docs/navigation.md` 等）同步更新。
- 完整主机测试 `sh test/run_host_tests.sh` 退出 0（所有项 PASS）；PlatformIO `pio run` 成功编译构建。未烧录、不操作电机。

## 2026-11-02 左转后扫过出口线停车（当前规则优先）

- 用户授权 ST-Link 只读诊断。PB5/STBY 低时短暂停核读 SRAM 12 KiB 并请求恢复；无复位、烧录、Flash 比对或 START。两份停车快照 148 B 一致，本地 ELF 布局可用于本次解码但不证明板上固件完全相同。原始数据与解码见 `docs/evidence/2026-11-02-left-exit-read/`。
- 首个 LEFT 在估计 0.793 rad 时首次捕左边缘 0x01，右轮实测约 39 cm/s，虽目标已降至 16；估计 0.875 rad 时 0x10 中心线确认进入 CLEARING，右轮仍约 33 cm/s。接下来灰度扫到 0x80 后全失，400 ms 时 `LINE_STOP_LOST`；路径/速度故障均无。IMU 初始化阶段 9 失败，当前角度为使用新尺寸和旧尺度的编码器估计，非实测真角。
- 非直行 EXECUTING 的外轮目标现从动作开始限制在 `min(turn_speed, JUNCTION_SETTLE_SPEED_CM_S=16)`，保留原表内 50 的入口门禁和 STRAIGHT 过路策略；不引入反向制动，不放宽出口确认、动作超时、错向、过转或丢线保护。若实际入口轮速很高，目标提前下降仍无法保证抢到线；新轮和 2.15/0.77 比例仍待标定。
- 新回归在旧代码断言失败（退出 134），修正后完整主机测试退出 0，`pio run` 成功（Flash 39168 B / RAM 10288 B），`git diff --check` 通过。未烧录、不操作电机；架空确认外轮在首次捕线前已减速，再做低速赛道复测。

## 2026-11-02 提前低速入弯与连续捕线（本轮实施边界）

- 用户指出转弯应始终慢速、发现目标路口后应更早开始，捕线后不应因扫过出口而失线。本轮沿用原现场，不再读取或操作硬件；原 640 ms 轨迹不覆盖路口候选初始时刻，不宣称已测出实车识别延迟。
- 入弯前规划、候选目标和实际轮速门禁统一采用非直行目标动作的低速上限 min(turn_speed,16 cm/s)。未测末段长度时只能让该最终一段提前低速；已测长度沿用速度平方包络，不能在未知路口前凭距离盲转。直行/路过路口/最终STOP原规则保留。
- 仅目标 LEFT/RIGHT 的同侧连续强中心+分支可采用两帧/0.05 cm 提前确认，仍须中心历史和前进证据；单帧、跨侧、左右分支桥接、弱边缘/分离图形、无位移不提前。路口计数只在确认后更新，弱证据和STOP/STRAIGHT维持原门槛。
- 有效出口捕获到 CLEARING 继续使用同一个位置PID与速度内环，保留横移微分和反向反馈证据；离口继续角速度阻尼。短暂失线在原400 ms/8 cm预算内向已确认出口航向回正，不把丢线时已偏离的航向锁成新目标。保留连续恢复、路口去重、自定义转角、错向/过转、阶段时限与故障锁定。
- 不启用未实测反向力矩或短刹，不改电机零输出/待机语义。两轮超速时PWM同时为零会进入待机滑行，提前规划与入口轮速门禁用于避免高速进弯，不能把低目标当成真实轮速已下降。
- 验证：旧逻辑三项定向回归均断言失败（退出134），改后完整主机套件65项PASS、退出0；新增两极性/IMU开关与真实IMU航向、当帧降级、反向证据跨阶段保留检查通过。`pio run`成功（Flash39408 B / RAM10288 B），未增加RAM结构字段。README及Mermaid同步；记录见 `docs/evidence/2026-11-02-early-turn-handoff/`。历史理想转弯夹具仅验证持续合成出口下的FSM合作，不证明实际抓线。未烧录、未再次读取或操作硬件，实车时机/轮速及出口效果待复测。

## 2026-11-03 HEXAGON 实施边界

- 用户授权新增显式 HEXAGON 路径动作、独立入环/循环/出口候选/出环 FSM。有符号 angle_deg 与 CUSTOM_TURN 同为右正左负，但 HEXAGON 表示自动作入口开始、沿配置方向的最小净累计航向变化；不取模、不累计抖动绝对值。到角只解锁新出口分支检测，不能单凭到角或持续单线完成。
- 沿环单线用位置 PID；入口/分支选择按方向低速引导，出口假设为当前切线的直行延续且有绕行反侧分支，随后仍需连续中心窄线/时间/前进证据。该拓扑需实车核对；形状相同的矩形干扰仍可能误判。
- 继承计数、入口低速门禁、IMU及当帧编码器降级、图形单次恢复、非负轮目标与全部故障保护；单独配置有界环岛总时限/距离、入口/出口和丢线期限，不放宽普通动作。实际路径表不替换；本轮仅源码、主机测试、pio run，不访问硬件。

- HEXAGON 当前实现完成：正常 FOLLOWING 连续窄线走灰度位置 PID，方向固定引导仅用于入环/异常分支；角度基准在 begin_action 建立（必要入口降速之后），右正左负、净累计不取模，绝对值60～720°，圆弧开关必须 false。到角后的稳定中心窄线才开启新出口资格，旧分支不挪用；反侧分支确认后仍需完整配置角度、连续中心窄线3帧/100 ms/0.5 cm，再走公共离口去重。
- 当前界限：入口3000 ms/30 cm、入口未捕线1200 ms/12 cm、总动作30000 ms/400 cm、出口3000 ms/30 cm；捕线后400 ms/8 cm、单次图形恢复1200 ms/12 cm、公共离口1500 ms/20 cm；错向净角低于-0.35 rad或超过最小配置角再120°停车。均为待实测初值。图中右侧接线须实际满足切线直行延续及绕行反侧分支，到角后须有中心走廊；不是几何识别，示例300°不代表赛道已确认。
- 接续验证：完整主机套件退出0，HEXAGON两极性×IMU开关ASan/UBSan通过并保留普通导航/三个模式回归。全局缓存锁权限阻断普通 pio run 后，使用项目内 PLATFORMIO_CORE_DIR="$PWD/.pio/hexagon-core" pio run 成功，Flash41248 B/RAM10340 B。文档与准确命令见 docs/hexagon.md、docs/hexagon-progress.md，现有路径表不替换，未操作硬件；新子状态改变RAM布局，诊断须保留读取时ELF。


## 2026-11-04 总段距离 + 最多节点导航（当前规则优先）

- 用户授权在 main 接续实现：保留用户四项 LEFT/LEFT/LEFT/STOP、计数1/4/2/3、总段65/70/50/70 cm、表速50/200/200/200、turn_speed均50；只同步注释和行尾空白，不重写表值。不访问硬件。
- RouteStep第7字段更名 segment_length_cm：START或上次目标动作离口确认点至目标灰度触发点的总长，中间节点不重建里程。距离或最多计数任一先到后仍须连续灰度节点确认；计数0忽略计数，长度0未知，二者同时0拒绝。STOP/循环仍确认节点，不以距离盲转。
- <=100 cm（含未知0）默认60 cm/s；>100使用表速和已有安全减速度包络。启动/位置曲线/限幅与实测入口轮速门禁保留。距离耗尽继续等节点并减速，超速只记BRAKE_DISTANCE警告；旧搜口时距不再停车。
- 图案多区域至少3目标通道也可作为弱节点，经中心历史、多帧、位移和去重确认；非目标候选/通过保持当前规划速度、冻结位置PID并保持航向，仍可能误判，不称语义识别。目标节点保留降速和入口门禁。
- 确认/动作/离口超时、错向/过转、入口降速超限转ROUTE_RECOVERING：16 cm/s低速窄线PID或航向保持；连续窄线3帧/50 ms/2 cm回FOLLOW，保留索引、计数、总段起点。不中途宣称成功或跳项。1200 ms/12 cm未恢复可靠线则EXIT_LOST停车，截止先于恢复帧。
- 硬件闭环保护不放宽：计数跳变、堵转、确认反向、速度PID/输入异常、控制任务时序/计算异常、俯仰锁存、标定/路径/规划非法仍停车；持续出口失效11/12/8仍停车。人工STOP/最终STOP保留；STOPPED需人工START，IMU失效降级规则保留。
- 刹车代码/接口/确认门禁保留，反向默认关闭，不启用短刹，不把STBY待机说成已验证制动。新RoutePlanner字段改变RAM布局，后续诊断保留读取时ELF。最新验证命令和局限见docs/evidence/2026-11-04-total-distance/README.md；旧日期证据为历史行为。

- 最终验证：新增专项两极性×IMU开关各1461项检查，完整主机套件退出0（日志73行PASS含重复配置）；截止优先修正后重跑。普通pio run全局锁权限失败，项目内既有core执行 `PLATFORMIO_CORE_DIR="$PWD/.pio/hexagon-core" pio run` 成功，Flash41760 B/RAM10348 B。README两幅Mermaid同步，围栏与diff检查通过，未运行渲染器；未硬件验证。


## 2026-11-04 独立审查三项修正（优先于前述总段规则）

- 用户要求修复目标出口后的距离丢失、非目标离口绕过减速包络和RECOVERING每帧复位PID。在main实施，四项65/70/50/70及表速/计数/转弯值保留，不访问硬件。
- 总段从START或上次目标动作完成点起算，计数解锁独立：普通/自定义转弯在原出口条件通过进入CLEARING时锁存next_segment_origin_cm/ms；HEXAGON保留原角度/新分支/出口证据契约后建立同一锚点；STRAIGHT目标以首次连续3帧居中窄出口为完成点。后续离口行程完整保留，complete_clear不把原点重置为当前d。
- 目标CLEARING预看下一项长度/速度/入口轮速上限和动作完成锚点，切段使用同一基准；非目标CLEARING与其图案恢复始终运行本段总距离包络，跨阈值及时置search_pending，保速指当前规划上限，不能恢复巡航绕过减速。原目标转弯离口低速上限仍保留。
- RECOVERING进入阶段复位位置PID一次，连续可靠窄线保留D/I历史；无可靠线复位并保持航向。1200ms/12cm预算从最近连续3帧可靠窄线起算，孤立一两帧不续；持续可靠线会刷新失线基准，不因阶段总时长/总行程或未满2cm解锁而停车。持续失线截止先于迟到恢复。底层堵转、反向、计数/任务/俯仰硬保护与原刹车门禁不改。
- 该规则替换前文“从进入RECOVERING起独立计时/测距即停车”的表述；只对持续可靠线解除阶段时距停车，不宣称动作成功或推进表项。新字段影响RAM诊断布局。测试/构建/局限见docs/evidence/2026-11-04-navigation-review/README.md。

- 本轮最终验证：新审查专项四配置各698检查、原总段专项各1461检查通过；完整主机套件最终退出0。既有项目内core `PLATFORMIO_CORE_DIR="$PWD/.pio/hexagon-core" pio run`成功，Flash42168B/RAM10356B。静默测试首次被工具超时中断已单独保存，最终实时输出重跑通过；README Mermaid及文档同步，未运行渲染器。用户表值核对和diff检查通过，无硬件验证。


## 2026-11-05 首段入口冲出与有界预算交接

- 用户反馈首段路口冲出、不转后停车，未提供日志；本轮仅源码调查、主机测试和交叉构建，不认定实车根因，不访问硬件。
- 首项仍LEFT/计数1/65 cm，四项全部表值保持。短段当前请求60 cm/s，目标候选和实际入口轮速门禁仍为不高于16 cm/s；不改速度/标定/刹车配置。
- 目标节点确认进入BRAKING后，清除CANDIDATE遗留的普通异常标志，由原入口1200 ms/10 cm/航向边界接管，避免旧400 ms/8 cm抢先停车而跳过软恢复。确认前普通截止优先规则不变，BRAKING仍零目标。
- 实测速度合格而当前全无线时，以ENTRY_SPEED中止本次动作进入原RECOVERING，不无线起转、不在零目标下等线。恢复窄线只回FOLLOW，保持索引/计数/总段原点，之后仍须新灰度节点；原持续失线1200 ms/12 cm和全部反馈/任务/俯仰硬保护保持。
- 两项旧源码定向回归退出134；最初恢复期限夹具被独立STALL保护正确拦下，快照确认后改为低速正计数，另加静止STALL及START锁定断言。最终四配置各2439检查、完整主机套件退出0（81行PASS，含重复配置）。普通pio run全局platforms.lock权限失败，既有项目内core构建成功，Flash42172 B/RAM10356 B。README两幅Mermaid同步，未运行渲染器；证据与局限见docs/evidence/2026-11-05-entry-loss/README.md。未烧录、未验证实车效果。


## 2026-11-05 用户确认：普通转弯及离口不因灰度失线立即停车（当前规则优先）

- 用户明确要求普通LEFT/RIGHT/STRAIGHT/CUSTOM_TURN的EXECUTING与随后CLEARING期间，全丢线/宽线/多区域不得直接触发LINE_STOP_LOST、EXIT_LOST11、CLEAR_LINE_LOST12；此条取代历史“持续出口失效11/12/8仍停车”中与普通动作立即停车冲突的部分，HEXAGON不在本轮范围。
- 普通转弯捕获出口后再失线仍按现有航向源继续转角控制，灰度无效不更新位置PID；出口证据与自定义角门禁不豁免，不仅凭到角成功。目标STRAIGHT也需连续3帧居中窄出口才进入CLEARING，并在该完成点建立下一段原点；非目标通过保持原直接离口策略。离口去重仍3帧/50 ms/2 cm。
- 普通动作内一次图形保持耗尽1200 ms/12 cm时，回原转角/离口控制，不再以8直接停车；机会已用标志、原阶段期限不刷新。普通动作/离口超限仍进RECOVERING，恢复持续失线1200 ms/12 cm仍EXIT_LOST停车。当前普通动作3000 ms（自定义角比例延长）、STRAIGHT4500 ms、CLEARING1500 ms/20 cm保持，未放宽。
- 普通失线到期结果保留到route FSM更新后，再根据前后阶段预算所有权判定；真实节点确认进入普通BRAKING/EXECUTING/CLEARING的当帧可交接，不被残留abnormal抢先停车。未确认CANDIDATE/FOLLOW仍执行普通400 ms/8 cm截止，不因孤立线续时；非路径LOST_LINE_STOP_ENABLED=0行为保持。
- 保留本轮先前BRAKING零目标、实际轮速门禁及1200 ms/10 cm/航向边界，速度合格无线中止至RECOVERING；保持非负轮目标、所有硬保护、四项表值、速度/标定和刹车逻辑。HEXAGON函数及其独立失线/图形恢复停车保持。
- 三项修改前回归退出134。最终定向四配置编码器各9236、健康IMU合成输入各9240检查通过；完整主机套件退出0（85行PASS含重复配置），入口专项各2439通过，三个模式与HEXAGON矩阵通过。普通pio run全局锁权限失败，项目内core构建成功，Flash42268 B/RAM10356 B，第三方HAL有unused-parameter警告。README两幅Mermaid同步，未运行渲染器；证据见docs/evidence/2026-11-05-maneuver-loss/README.md。未访问硬件、未烧录，现场根因及实车效果仍未确认。

## 2026-11-05 左转概率失败与非目标过口失线限速（当前规则优先）

- 用户授权ST-Link读取、不检查固件一致性。PB5低预检查后短暂停核读16KiB SRAM并resume；无Flash读取、复位、烧录或START。读取时ELF解释两份148B停车快照逐字节一致，不能证明二进制一致。现场第二项LEFT、count2，段进度约190 cm的节点未满足当前用户4/219配置，被直行通过；无线仍约77 cm/s目标，CLEARING走满20 cm后RECOVERING，短暂回线后FOLLOW持续失线400ms停止。首弯失败那次无本次快照，不宣称其根因实车确证，不据此改表/补计。
- TURN_APPROACH_SLOWDOWN_ENABLED=1时，短段<=100cm（含未知0）的LEFT/RIGHT/CUSTOM_TURN/HEXAGON，在FOLLOW/CANDIDATE及CLEARING下一段预看按min(turn_speed,16)提前低速；不改STOP/STRAIGHT或关闭开关行为。避免短段先加速、确认节点后零目标等待减速并丢口；BRAKING实速门禁及无线不转规则保留。
- 非目标CANDIDATE非窄/非居中、passing CLEARING未连续3帧合格居中出口或图形恢复活动期间，基础与双轮目标上限16；可靠出口后恢复原总段包络。最后差速混合同比例限制双轮，含已知总段速度平方包络，防GAP_HOLD纠偏突破入口cap；不钳回BrakingSlew引入曲线衰减。计数/索引/原点、RECOVERING与全部软硬保护、阶段时距及刹车门禁保留。
- 当前用户表实际65/219/70/219cm、计数1/4/2/3、LEFT/LEFT/LEFT/STOP、表速50/200/200/200、turn_speed均50；本轮不改表值，仅同步文档。总段本来截至灰度触发点，不再减24cm传感器前置量。降低无线速度不等于修正物理路口拓扑或确认每个节点都计数正确。
- 新专项旧源码short/clear/recovery断言失败；最终四配置各23352检查，完整主机套件退出0（97行含PASS，含重复/辅助输出），既有项目内core pio run成功，Flash42568B/RAM10356B，diff检查通过。README两幅Mermaid同步，未渲染；证据docs/evidence/2026-11-05-left-fail/。不增加RAM字段，旧快照保留读取时ELF。未烧录、未操作电机，低目标不保证实际立即降速，真实抓线/计数/尺寸标定待复测。

## 2026-11-05 三张正式赛道路径表（当前规则优先）

- 用户提供赛道路径图（图一全元件含虚线/环岛、图二不走虚线）与 CAD 尺寸图，要求把三种方案实现进路径表并保留现有已注释赛道。`src/route_table.c` 新增 `ROUTE_SCHEME_SELECT`（0～3，可 -D 覆盖，未定义默认0）经 #if 只编译一张表：0 为原调试四项（默认，回归不变）；1 全元件30步/2710 cm（HEXAGON -300° 逆时针+虚线）；2 不走虚线30步/2680 cm（HEXAGON +300° 顺时针，跳过红X隔离电阻，x2 元件与图注一致）；3 = 方案1去掉进出环岛6步（25步/2550 cm，x=375 北上220 cm 直过 y=120/50 两口）。原三条空注释赛道语义由对应方案表承接。
- 三表按 375×220 赛道图与 CAD 尺寸（垂直 x=0/55/95/150/165/245/275/345/375，水平 y=0/40/50/80/120/170/220，六边形边长35 仅右顶点接主线）逐段推算，转向符号经坐标几何核对，起点 P(0,120) 向上、无180°掉头；junction_count 按段内真实路口（含元件支路）累计，长度为图纸直线段。全部为图纸推算初值，虚线/元件图形可能误判路口，环岛拓扑与角度未实车验证。
- 验证：新增 `test/test_route_schemes.c`（四表合法性与总长）纳入 `sh test/run_host_tests.sh`，完整套件退出0；`PLATFORMIO_CORE_DIR="$PWD/.pio/hexagon-core" pio run` 成功，Flash42604B/RAM10356B；`git diff --check` 通过。README 路径表行与方案选择小节已同步。未烧录、未操作电机。

## 2026-11-06 首弯模拟轨迹：区分固件误计数与仿真器差异

- 用户要求继续修复并区分归属。模拟器首弯后 `0x38→0x30→0x70`（位置1→2→3）及左右镜像为重叠窄线平滑横移；原C固件与TS共有 `smooth` 仅抑制EDGE的缺口，0x70仍含中心通道而分型CENTER_BRANCH，导致切到下一段后立即再计数。不是新实车现场诊断。
- 固件最小修正仅将 `src/route.c` 同侧平滑抑制范围扩为EDGE或CENTER_BRANCH，继承既有锁存形成与连续3帧中心恢复规则；反侧及SEPARATED不屏蔽，不新增参数或RAM字段，不改用户路径表、动作几何、速度/极性/标定、阶段预算和硬保护。该启发式可能漏掉提供相同平滑输入的真实L形，不能称为语义识别。
- 仿真器捕线强制原转向、缺少普通丢线截止、减速重复扣24cm前伸量及元件显示未接传感器采样为独立移植/模型问题；不得据模拟轨迹认定实车根因，也不得把上述独立问题归为本次固件修正。固件任务未改外部仿真器；仿真器随后在独立任务中修复前三项中的前两项及 `LINE_STOPPED` 显示，见下节。
- 新增 `test/test_smooth_center_branch.c` 与独立运行入口，真实转弯/离口后建立下一段状态，覆盖左右镜像、目标计数1/4、不补计/不起动作、噪声后同侧锁存、中心恢复后突现强/弱真分支、反侧与同侧分离分支、两极性原始滤波链。旧实现count=1且EXECUTING，断言失败退出134；修复后两极性各1098检查通过。完整 `sh test/run_host_tests.sh` 退出0（113行输出、103行含PASS），保留并通过用户四路径表专项；项目既有core构建成功，Flash42568B/RAM10356B，HAL既有unused-parameter警告。`git diff --check`通过，README两幅Mermaid文字同步但未渲染。证据见 `docs/evidence/2026-11-06-simulator-repair/firmware/`；未烧录、未操作硬件，需低速实车评估误计/漏计和实际出口轨迹。

## 2026-11-06 外部仿真器首弯修复（当前记录）

- 用户提供 `stm32car_simulator` 运行截图；已将修复写回 `/Users/zhendong/Documents/stm32car_simulator`：`src/sim/route.ts` 的平滑同侧抑制先扩为 EDGE 或 CENTER_BRANCH，后续 Q4 修复再限定 CENTER_BRANCH 宽度≤3路；`src/sim/line_follow.ts` 仅在 `!turn_capturing` 施加最小转向量，并移植普通 400 ms/8 cm 丢线截止与阶段预算所有权；`src/main.ts` 显示 `LINE_STOPPED` 原因并自动暂停。改动前源码、测试、基线/修复日志归档在 `docs/evidence/2026-11-06-simulator-repair/`。
- 仿真器新增 `tests/navigation.test.ts` 覆盖左右镜像平滑序列、捕线反向 PID、普通丢线截止和默认方案1首两弯物理轨迹。日志：旧版四项各自失败（`baseline-*.log`），修复版 10 项 PASS（`staged-tests.log`、`actual-tests.log`）；外部工程 `npm run build` 成功。
- 仍保留的仿真器模型差异：减速使用 `segment_length_cm - 24 cm` 而 C 固件直接用表长；元件仅绘制、不参与传感器采样；后续路段仍可能因路径表/几何或入口速度停车。不得把模拟轨迹当实车根因；固件与仿真器改动均未烧录、未操作硬件。

## 2026-11-06 方案1 Q4 漏计与过口航向（当前规则优先）

- 新截图方案1第3项 count2/2、17.110s、`(259.1,164.6)` 已在仿真器重放为：Q4 x=95 的 `0x0f` 四路分支被上一轮所有 CENTER_BRANCH 平滑抑制误屏蔽；Q6 前竖线端先计1，x=275 尾端再计2并右转。固件与 TS 共有，不是路径表或新实车现场。
- `src/route.c`/`src/sim/route.ts` 的 smooth 对 CENTER_BRANCH 加 `white_count<=JUNCTION_EDGE_MAX_WIDTH(3)` 资格，四路以上恢复原强候选；EDGE/侧别/中心解锁/门槛不变。旧 blanket 实现专项退出134，当前两极性各1554通过。
- `include/line_follow.h` 与 `src/line_follow.c` 新增一次临时几何出口轴 `entry_heading+turn_target`，仅普通±90°捕线后相邻非目标 CANDIDATE/直行通过/图形恢复使用；引用误差≤原 settle band0.6，最近中心3帧且回正0.10或低yaw0.15释放，超24cm/新目标/START/RECOVERING清空，不改角基准/计数/时限/有效出口/回调。新 `test/test_pass_heading.c` 左右镜像3283检查通过，旧controller在candidate反向纠偏失败退出134。
- TS `src/sim/line_follow.ts` 同规则；RECOVERING清空须放在 recoverNavigation 之后（当帧进入也清），有超时真实进入回归。HUD统一世界Yaw（原截图90°却显示3.14rad）。
- 仿真 `tests/q4_q6.test.ts` 三/四/五路镜像、超时清空、方案1/2/3 Q4→Q6；15项PASS，build成功。仿真全轨迹到索引7无recover，但后续图形/表几何仍可能停。完整C主机套件退出0，pio Flash42964B/RAM10368B（新增12B）；未烧录、未操作硬件；24°与0x0f均为仿真几何，需实车灰度回放。

## 2026-11-07 第7步右下角修复与减速惯性（当前记录）

- 第7步越界已修复：`x=150` 可漏计，但 C/TS 共同新增 `JUNCTION_TARGET_FALLBACK_CM=15`——仅当计数仍不足、前探头进入本段最后15 cm、车轴尚未越过段长且非直行动作时，允许最终动作；距离已耗尽的搜索节点仍不能触发动作。右边框 `x≈350` 现在左转并推进到索引8，不把右边框当第3个节点直行到 `(382,220)`。`test_total_distance` 的“距离耗尽不能授权动作”继续有效。
- 仿真器恢复滑行式减速：删除 `JUNCTION_ENTRY_STOP_CM_S≤0.5` 强制停车实验，`ROUTE_BRAKING` 保持零目标并按 `MOTOR_RESPONSE_TAU_S=0.040` 衰减，灰度看到线后带惯性越过线，再按固件入口门禁转弯。18～20 cm/s动作内目标仍在首弯 `x≈14` 早计数，未采用；动作内保持16，出口 CLEARING 保持20。
- 仿真 `tests/q4_q6.test.ts` 新增方案1右下角回归（右边框前必须 EXECUTING、无 recover、索引8且 x<376）；完整16项PASS、build成功。
- 入环前30 cm短段仍误转：第8步 `x=375` 左转完成时轴约 `x=361.8`，第9步目标 `x=345` 已在24 cm前探头后方，随后在 `x≈300` 把环岛左侧当目标。未改用户路径表；需改短段/触发点或短段里程先验。
- 验证：C完整套件、`PLATFORMIO_CORE_DIR="$PWD/.pio/hexagon-core" pio run`、仿真测试/构建见 `docs/evidence/2026-11-07-step7/`；未烧录、未操作电机。
