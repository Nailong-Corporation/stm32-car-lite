# 03 测试 / 可观测性 / 标定流程审计

- 审计时间：2026-11-08 20:1x（本地，主机侧）
- 工作目录：`/Users/zhendong/Documents/PlatformIO/Projects/car_stm32`
- 工作树状态：`git status --porcelain` 显示 `M include/motion_config.h`、`M src/line_follow.c`、`M src/route_table.c`、`M test/run_host_tests.sh`，新增未跟踪 `test/test_straight_gray_steer.c`、`test/run_straight_gray_steer_tests.sh`。**未提交 WIP 直接参与本次实测。**
- 边界：本次只运行主机测试与静态阅读源码；**未烧录、未连接 ST-Link、未操作电机**。所有“实车能不能拿到数据”的结论都来自源码与 `docs/`，不是现场复测。
- 本文件是唯一写入的文件；`src/`、`include/`、`test/` 未改动。

---

## 主机测试实测结果（含失败分类）

### 1. 聚合套件

```
$ sh test/run_host_tests.sh ; echo EXIT=$?
...
PASS: encoder HAL x4, 4 init/start failure paths, cleanup and snapshots
Assertion failed: (!(fake_gpio_b.output & MOTOR_LEFT_IN1)), function main, file test_motor_hal.c, line 85.
test/run_host_tests.sh: line 180: 69731 Abort trap: 6           "$test_binary"
EXIT=134
```

- **退出码 134（SIGABRT），不是 0。**
- 日志共 **37 行 `^PASS`**、**0 行 `^FAIL`**，随后在 `test_motor_hal` 处 abort，**后续全部用例未执行**（含 `test_route_schemes`、`run_total_distance`、`run_maneuver_loss`、`docs/evidence/2026-11-05-entry-loss/run_regression.sh` 等）。
- 即：**“97 PASS”在当前工作树上不可复现**；`AGENTS.md` 里 97 PASS 的说法来自包含既有红测之前的旧状态。

### 2. 默认被跳过的套件（不是红测，但让“全绿”失去意义）

`run_host_tests.sh` 默认输出 7 行 `SKIP`：

| 跳过项 | 触发条件 | 位置 |
|---|---|---|
| `run_pose_node_authorization_tests.sh` | `ROUTE_NEW_ALGO_TESTS!=1` | `test/run_host_tests.sh:21` |
| `run_turn_angle_exit_tests.sh` | 同上 | `test/run_host_tests.sh:22` |
| `run_distance_node_contract_tests.sh` | `ROUTE_GENERATOR_CHECK!=1` | `test/run_host_tests.sh:30-34` |
| `test_left_fail.c`（4 组极性×IMU） | `ROUTE_NEW_ALGO_TESTS!=1` | `test/run_host_tests.sh:38` |
| `run_short_link_tests.sh` | 同上 | `test/run_host_tests.sh:74` |
| `test_turn_handoff.c`（4 组） | 同上 | `test/run_host_tests.sh:104` |
| `test_reverse_feedback.c` | `ROUTE_OLD_ENCODER_TESTS!=1` | `test/run_host_tests.sh:139` |

`run_pass_heading_tests.sh` **完全没有被 `run_host_tests.sh` 引用**（`grep -n run_pass_heading test/run_host_tests.sh` 无输出），它是一份“孤儿套件”。

### 3. 逐脚本退出码

| 脚本 | 退出码 | PASS 行 | 首个失败断言 |
|---|---|---|---|
| `run_distance_node_contract_tests.sh` | **1** | 0 | `sync_new_track_routes.py:111` `AssertionError: out of sync: src/route_table.c` |
| `run_hexagon_entry_tests.sh` | 0 | 4 | — |
| `run_parallel_lines_tests.sh` | 0 | 4 | — |
| `run_pass_heading_tests.sh` | **134** | 0 | `test_pass_heading.c:75` `x->f.route.state==ROUTE_CLEARING` |
| `run_short_link_tests.sh` | **134** | 0 | `test_short_link.c:3x` `p->turn_exit_search && !p->short_link_active` |
| `run_turn_angle_exit_tests.sh` | **134** | 0 | `test_turn_angle_exit.c:37` `p.state==ROUTE_EXECUTING && !p.turn_exit_search` |
| `run_timing_guard_tests.sh` | 0 | 1 | — |
| `run_straight_gray_steer_tests.sh` | 0 | 1 | — |
| `run_maneuver_loss_tests.sh` | 0 | 4 | — |
| `run_total_distance_tests.sh` | 0 | 12 | — |
| `run_smooth_center_branch_tests.sh` | 0 | 2 | — |
| `run_pose_node_authorization_tests.sh` | **134** | 0 | `test_pose_node_authorization.c:39` `p.state==ROUTE_FOLLOW && p.junctions_seen==0` |

另外单独编译运行聚合套件里**没跑到**的 `test_route_schemes.c`：

```
$ cc ... test/test_route_schemes.c src/*.c -lm -o /tmp/... && /tmp/...
Assertion failed: (fabsf(total_len - expected_len) < 0.1f), function verify_scheme,
  file test_route_schemes.c, line 125.
rc=134
```

### 4. 失败分类

#### A. 真 bug（测试基础设施本身错，掩盖覆盖率）

**A1. `run_host_tests.sh` 在 `if/else` 外执行陈旧二进制，重复计数且漏测反向反馈**

`test/run_host_tests.sh:129-141`：

```sh
if [ "${ROUTE_OLD_ENCODER_TESTS:-0}" = "1" ]; then
    ... 编译 test_reverse_feedback.c ...
else
    echo "SKIP (fixture predates current encoder polarity RIGHT=+1): test_reverse_feedback.c"
fi
"$test_binary"          # <- 第 141 行，在 if/else 之外
```

默认分支下 `$test_binary` 仍是**上一个块**（`test_start_pose_realign.c`，`run_host_tests.sh:118-127`）编译出的可执行文件，于是它被**第二次**执行。证据：日志里 `test_start_pose_realign` 的 6 行 PASS 全部出现 2 次：

```
$ sort host_tests.log | uniq -c | sort -rn | head
   2 PASS: START 立即左转回归（4 组上电航向 + 0 段长行）
   2 PASS: boot_yaw=+0.00 rad -> START realigned, 5.4 cm straight, gap=75.6 cm
   ...
```

后果：37 PASS 里 6 行是重复的，**实际不同断言只有 31 条**；而“反向反馈有界确认”（`speed_control.c` 的 `SPEED_REVERSE_CONFIRM_S/CM`）在默认配置下**一次都没跑过**——这恰好是 2026-10-30 两次现场“无法启动即锁 REVERSE”的代码路径。

#### B. 夹具过期（代码语义已变，测试仍按旧语义写）

**B1. `test_motor_hal.c:85` —— 电机极性夹具未跟上 2026-11-09 反转**

```
test/test_motor_hal.c:85:  assert(!(fake_gpio_b.output & MOTOR_LEFT_IN1));
include/board_config.h:19: #define MOTOR_LEFT_FORWARD_IN1_HIGH 1
include/board_config.h:20: #define MOTOR_RIGHT_FORWARD_IN1_HIGH 0
```

夹具断言“左轮前进时 IN1 为低”，而 `board_config.h` 已经把左轮前进改成 IN1 高。夹具过期，不是固件 bug。**这是当前唯一挡住聚合套件继续往下跑的红测**，因此它的优先级被严重低估：它一个文件就让后面 ~60 条断言不执行。

**B2. `test_short_link.c` / `test_turn_angle_exit.c` —— 引用已删除的 `turn_exit_search` 语义**

```
$ grep -rn "turn_exit_search" src/ include/
(无输出)
```

`turn_exit_search` 字段在 `src/route.c` 里已不存在（当前只有 `short_link_active` / `short_link_tracking`，见 `src/route.c:164,257,311,339`）。两份夹具仍断言 `p->turn_exit_search`，属“严格出口合同”被 `600b6e9 full-lap: restore legacy turn-exit contract (C side)` 回退后遗留的过期夹具。

**B3. `test_pose_node_authorization.c:39` / `test_pass_heading.c:75` —— 期望 `ROUTE_FOLLOW`/`ROUTE_CLEARING` 的旧时序**

两者都在“动作交接瞬间的状态机阶段”上断言，而 `src/route.c` 的 `accept_target`/`enter_clear`（`src/route.c:294`、`:319`）在 2026-11-07 之后改了阶段推进时机（`route.c` 已被 `b167058` 提交，与夹具不同步）。需要逐个对照确认是夹具过期还是真回归——**目前没有记录能区分**，这正是分类成本高的原因。

#### C. 期望值来自未提交/未生成的 WIP 表

**C1. `test_route_schemes.c:125` —— Scheme 0 期望总长 480 cm，工作树是 610 cm**

```
test/test_route_schemes.c:58:  verify_scheme("Scheme 0 (debug)", route_scheme_0, route_count_0, 4, 480.0f, false);
test/test_route_schemes.c:60:  CHECK(route_scheme_0[i].cruise_speed == 50 || ... == 200);
```

工作树 `src/route_table.c:19-24`（未提交改动）：

```
{ 3, 50.0f, CUSTOM_TURN, 80,   90.0f,false ,  220.0f, 0.0f},
{ 2, 50.0f, CUSTOM_TURN, 80,  -90.0f,false ,   70.0f, 0.0f},
{ 4, 50.0f, RIGHT       , 80,   0.0f,false,  220.0f, 0.0f},
{ 1, 50.0f, STOP        , 50,   0.0f, false ,  100.0f, 0.0f},
```

220+70+220+100 = **610 cm**，且 `cruise_speed` 出现 80（既不是 50 也不是 200）。而生成器 `test/sync_new_track_routes.py` 对 Scheme 0 产出的是 `55/175/55/195`，合计正好 **480 cm**、cruise 200/50。**测试期望的是生成器输出，工作树是手工调试值。**

**C2. `sync_new_track_routes.py --check` 同样红**

```
File "test/sync_new_track_routes.py", line 111, in <module>
    assert path.read_text() == expected, f'out of sync: {path}'
AssertionError: out of sync: src/route_table.c
```

用生成器逻辑在内存里重算并与工作树对比，差异 **93 行**，全部集中在表体：Scheme 0 整块、Scheme 1 的 `cruise 80 → 160`、Scheme 3 的 `turn 18.0 → 28.0`。**`src/route_table.c` 已经不是生成器产物**，而是被手工改过的 WIP。

> 附带发现（不是红测，但影响完赛）：`test/sync_new_track_routes.py:51` 里 `CORNER_ARC_RADIUS_CM = 15.0`，而 `include/motion_config.h:313` 是 `13.0f`。生成器用 15 判定“下一段是否够长可以走圆弧”，固件用 13 执行。逐行核对后本次所有行的 `arc` 标志恰好一致（阈值区间内没有落在 30–34 cm 的下一段），但这是一个**双源常量**，改半径时会静默错配。

**C3. 更严重的一条：`pio run` 编译的是调试表，不是正式赛道表**

```
src/route_table.c:14-16:  #ifndef ROUTE_SCHEME_SELECT / #define ROUTE_SCHEME_SELECT 0
platformio.ini:22-25:     build_flags = -Wall -Wextra -g        # 没有 -DROUTE_SCHEME_SELECT
$ grep -rn ROUTE_SCHEME_SELECT platformio.ini include/*.h src/*.c
src/route_table.c:14,15  (仅此两处定义)
```

即 **`pio run` 产物里 `route[]` 只有 4 行调试表**（`AGENTS.md` 也记录了现场 dump 的 `route=FOLOW/index 0` 与“第 0 行段长被手工改成 0.0f”正是这张表）。七张正式赛道表（含方案 1–7）**不在编译产物里**。任何“方案 5/6 高速路径”的实车讨论，在默认构建下都无从谈起。这是本次审计里对“完赛成功率”影响最大的单点。

---

## 高风险未覆盖分支清单

统计口径：`grep -rl <符号> test/*.c test/*.sh` 的文件数 + 该符号所在构建开关是否被 `run_host_tests.sh` 默认打开。

| # | 分支（file:line） | 覆盖现状 | 风险 |
|---|---|---|---|
| 1 | `src/main.c` 全文（按键 START/STOP、5 ms 调度、DWT 计时接入、诊断发布） | **没有任何主机测试包含 `src/main.c`**（`grep -rln "src/main.c" test/` 无输出） | 最高。启动门禁、按键去抖/重试、计时保护接线、STOP 循环全部只有实车一条验证路径；2026-11-08“黑线按了没反应”就发生在这层 |
| 2 | 反向反馈有界确认 `SPEED_REVERSE_CONFIRM_S/CM`（`include/motion_config.h:198-201`，`src/speed_control.c`） | `test_reverse_feedback.c` 默认被 SKIP（`run_host_tests.sh:139`），且因 A1 bug 连跳过后还会误跑陈旧二进制 | 高。两次现场“一按 START 就 REVERSE 锁死”的路径，默认套件零覆盖 |
| 3 | `gray_plausible()` 位姿否决（`src/line_follow.c:1189-1201`） | 只有 1 个文件覆盖（`test/test_straight_gray_steer.c`，且是**未提交**新增）；其余主机构建大多 `-DPOSE_NAV_ENABLED=0`，`f->route.pose_mode` 恒假 → 整段直接短路 | 高。2026-11-08 现场丢线即此函数 + 直行分支；修复后仍未上板 |
| 4 | 段长 0 行禁止位姿交棒 + 已过角点滞后上限（`src/route.c:798-820`，`ROUTE_WAYPOINT_MAX_PASSED_LAG_CM`） | `grep ROUTE_WAYPOINT_MAX_PASSED_LAG_CM test/` → **0 个文件**；`test_start_pose_realign.c` 只断言“段长 0 行 START 后不立刻 EXECUTING”，**没有覆盖“位姿滞后 >30 cm 时不交棒”那条新加的边界** | 高。“在线上启动就左转”的第二个触发条件 |
| 5 | 相邻路口间距 < `JUNCTION_COUNT_CLEAR_CM`(2 cm)（`src/route.c:783,1189`；`motion_config.h:406` 注释自己写着“路口间距须大于此值”） | `grep JUNCTION_COUNT_CLEAR_CM test/` → **0 个文件** | 中高。短段/元件密集处会漏计，属“测不出来的问题” |
| 6 | 方案 5/6/7 高速路径（cruise 220/260） | `test_route_schemes.c` 只校验表形状，且**从未执行**（聚合套件在它之前 abort）；没有任何主机用例以 >80 cm/s 跑控制律 | 高。而 `AGENTS.md` 已记录 5/6 在仿真里 `ROUTE_FAILED/11` 与 `LINE_STOP_LOST` |
| 7 | STOP 循环 / `ROUTE_REPEAT_COUNT`（`motion_config.h:97` 当前 0=无限） | 唯一覆盖在 `test_navigation.c`，被 `ROUTE_NEW_ALGO_TESTS` 默认 SKIP（`run_host_tests.sh:296`） | 中。无限循环下“末项 STOP 直行通过再回首段”没有任何默认门禁 |
| 8 | IMU 运行中降级 + 俯仰锁存交互（`heading_fallback_reason`，`line_follow_acknowledge_tilt`） | `test_imu_heading.c`、`test_tilt_guard.c` 均 PASS，**但两者都用 `-DODOMETRY_HEADING_SCALE=1.0f`**（`run_host_tests.sh:167,188`），生产是 0.641；降级后精度从未按生产比例验证 | 中。降级航向误差在长直线上会累积成横偏 |
| 9 | 按键去抖 / 初始化失败后按键重试 | `grep -rln "button_press\|start_request" test/*.c` → **0 个文件** | 中。`AGENTS.md` 记录的“初始化失败后需松开再按”流程纯手工验证 |
| 10 | 计数 0 / 距离 0 行的授权语义（`src/route.c:144`、`:603`） | `test_total_distance.c` 覆盖距离 0 的一部分（PASS），计数 0 + 距离 0 双零“判无效”分支无专门用例 | 低中 |
| 11 | 反向制动 armed 路径（`MOTOR_REVERSE_BRAKE_ENABLED=0`、`BRAKING_REVERSE_HARDWARE_CONFIRMED=0`，`motion_config.h:233-245`） | 6 个测试文件引用宏，但生产默认全 0 → 真正会施加负 PWM 的分支在默认套件里**永不执行**；`REVERSE_BRAKE_MIN_CRUISE_CM_S=200` 门控也无人验证 | 中（当前关闭，属“打开即无门禁”的定时炸弹） |
| 12 | 诊断字段自身（`start_observation`、`task_duration_us`、`navigation_trace` 内容） | `grep start_observation test/` → 0；`grep task_duration_us test/` → 0；`navigation_trace` 仅 `test_junction_evidence.c` 引用，而该文件不在聚合套件里 | 中。诊断是排障的唯一手段，它本身没有回归 |

---

## 可观测性缺口（按“排障价值”排序）

### 现状盘点

**已覆盖的决策证据**

- `include/main.h:7-74` `ControlDiagnostics`：约 70 个字段，覆盖状态/停车原因/启动结果/灰度/编码器/IMU 来源/俯仰/路径阶段/候选证据/计时。
- `include/line_follow.h:34-72` `LineStopSnapshot`：**停车瞬间**的阶段、原因、灰度、计数、目标/实测轮速、出口候选年龄与进度、制动力估计、航向来源。这是本项目最有价值的一份诊断（`src/line_follow.c:105-172` 一次性填 ~45 个字段）。
- `include/line_follow.h:84-96` `TurnTrace`：48 条、**20 ms 间隔**，只在 `ROUTE_EXECUTING`/`ROUTE_CLEARING` 采样（`src/line_follow.c:1099`）→ 覆盖约 960 ms 的转弯过程。
- `include/line_follow.h:99-113` `NavigationTrace`：128 条、**每控制周期**，在 TRACKING/GAP_HOLD/JUNCTION 时采样（`src/line_follow.c:1161-1177`）→ 128 × 5 ms = **640 ms**。
- `include/main.h:72-73` `start_observation` + `start_valid_count`：被拒 START 的请求帧快照。

### 缺口（按排障价值排序）

| # | 缺什么 | 为什么关键 | 证据 |
|---|---|---|---|
| 1 | **`navigation_trace` 里没有任何位姿字段**（无 `pose_x_cm/pose_y_cm/pose_cross_cm/pose_gap_bar_cm/imu_heading_offset_rad`） | 2026-11-08 现场故障的根因就是“位姿横偏 -16.52 cm 还在否决灰度”，而这个量**只能在停车后从 `g_diagnostics` 读当前值**，看不到它 640 ms 内的演化；trace 里连“当时位姿横偏是多少”都无从回溯 | `include/line_follow.h:100-109` 字段清单；`src/line_follow.c:1163-1175` 填充清单 |
| 2 | **640 ms 环形窗口太短** | 现场链条是“位姿缓慢漂移 → 灰度被否决 → 盲行 → 400 ms 丢线计时 → 停车”，跨度数秒。640 ms 只够看到最后一小段，漂移起点必然被覆盖掉 | `NAVIGATION_TRACE_CAPACITY 128U`（`line_follow.h:99`）× 5 ms |
| 3 | **`start_observation` 没有“为什么拒绝”的结构化原因**，也没有门禁输入 | 只有灰度观测 + `valid_count`，缺 `single_line_count`、`start_allowed` 的各个输入（尺寸标定、路径合法、IMU 锁存、计时故障）——而 2026-11-08 那次拒绝的真实原因是 `REJECTED_FAULT`（计时保护锁存），从这份快照里看不出来 | `include/main.h:70-73`；`src/line_follow.c:52-68 start_allowed()` |
| 4 | **没有“为什么计数/为什么没计数”的独立记录** | `navigation_trace` 有 `evidence/sides/rejection/candidate_samples`，但没有 `junction_shape()` 判出的区域数/宽度，也没有“这次被 `JUNCTION_COUNT_CLEAR_CM` 去重挡掉”的标记。误计/漏计是当前最频发的实车问题（R3 笔画被当节点、Q4/R2 去重） | `src/route.c:74-100 junction_shape()`；`route.c:783,1189` 去重分支无诊断输出 |
| 5 | **没有丢线原因分类** | `stop_snapshot` 有 `reliable_age_ms`，但“为什么丢线”只区分 `LINE_STOP_LOST` vs 路径接管；无法区分“全白 / 宽线 / 多区域 / 元件图形 / 灰度被 `gray_plausible` 否决”。四种情况的修法完全不同 | `LineStopReason` 枚举（`line_follow.h:12-16`）没有细分；`GrayKind` 只有一维 |
| 6 | **`TurnTrace` 20 ms 间隔对 5 ms 控制律太粗**，且只在转弯阶段采样 | 直行段的车道保持摆振（`STRAIGHT_YAW_DAMPING` 调参）完全没有 trace 覆盖 | `src/line_follow.c:1099` |
| 7 | **诊断没有版本/布局校验字段** | 现场用本地 ELF 解释 RAM 依赖“板上固件 == 本地 ELF”。`docs/evidence/2026-10-30-start-reverse-retest/` 已经踩过“字段改变 RAM 布局，旧布局解码失效”的坑。缺一个 `diag_layout_crc` / `build_id` 字段 | `ControlDiagnostics`（`main.h:7-74`）无任何 version/crc 字段 |
| 8 | **没有“拒绝 START 计数器按原因分类”** | 只有总 `start_request_count` 和最后一次 `start_result`。连续 6 次 `REJECTED_FAULT` 与 6 次 `REJECTED_LINE` 无法区分 | `main.h:14-15` |

### 诊断对 5 ms 周期的影响

- `stop_snapshot` 只在停车时填一次（`src/line_follow.c:107` `if (!f->stop_snapshot.valid)`），**不影响周期**。
- `navigation_trace` 每周期写 1 条约 60 B 结构体（`line_follow.h:100-109`），即 **~60 B/5 ms ≈ 12 kB/s 的 RAM 写入**，外加取模运算；在 64 MHz 的 F103 上是几百个周期量级，可接受但**不是零成本**。
- `TurnTrace` 每 20 ms 一条，可忽略。
- **浮点 printf：全项目没有任何 `printf`**（`grep -rn "HAL_UART\|printf\|ITM_SendChar\|SWO" src/*.c include/*.h` → 无输出）。既没有阻塞风险，也意味着**没有任何串口遥测**。
- 真正的周期风险不在诊断，而在 `mpu6050` 运行期两次 I²C 事务（`AGENTS.md` 已记录最坏 4 ms 阻塞 vs 5 ms 预算），以及 `line_follow_stop` 里一次性 ~45 字段的结构体赋值（只在停车帧，可接受）。

### 上下板调试通道

- **只有 SWD 只读 dump**：`platformio.ini:20-21` `upload_protocol = cmsis-dap` / `debug_tool = cmsis-dap`。项目里没有 UART 初始化的任何代码，`include/board_config.h` 也没有分配 UART 引脚。
- 现有流程是 **halt → 读 RAM → resume**（`AGENTS.md` 多轮记录），并且**要求“板上 flash 与本地 firmware.bin 逐字节相同”才敢用本地 ELF 解释 RAM**。
- **实车跑圈时拿不到实时数据**：只能在停车/暂停后读一次快照。`navigation_trace` 的 640 ms 窗口 + 环形覆盖意味着**跑动中不停车就无法取到任何历史**。
- 这解释了为什么每次现场排障都要靠“停车后反推”——也正是 `AGENTS.md` 里反复出现“没有本次快照，根因未确证”的原因。

---

## 标定流程与未标定参数表

### 标定流程现状

| 项目 | 是否有可复现步骤 | 证据 |
|---|---|---|
| 每输出轮计数 `COUNTS_PER_WHEEL_REV` | **有**（唯一一项）：架空手转整 10 圈读计数 | `motion_config.h:148-151` “ST-Link 实测（架空手转左轮整 10 圈，里程增量 308.585 cm / 0.029 cm 每计数）：10641 计数 → 1064 计数/圈”。**但只测了左轮，右轮直接抄 1064**（`:153`） |
| 轮径 | **无**。只有一句“2026-11-08 用户更新为 48mm” | `motion_config.h:144-145`；没有“滚动周长实测”步骤，也没说怎么量 |
| 轮距 | **无**。只有“2026-11-02 用户更新两轮中心间距” | `motion_config.h:154` |
| `ODOMETRY_DISTANCE_SCALE` | **半有**：历史上有“独立 1 m 直线测试”的记录，但当前值 1.0 是**换算出来的**，没有用新轮径重新跑 1 m | `motion_config.h:128-136`。注意 1.0 与 `π×4.8/1064 = 0.01417 cm/计数` 自洽，但与“贴地滚动周长”是否一致**未测** |
| IMU 零偏 | **有**（自动）：上电 5 窗 × 32 样本，中位数 + 跨度门限 | `motion_config.h:59-62`，门限 `:396-397` |
| IMU 比例（gyro sensitivity） | **无**。直接信任量程配置，没有任何“转 90° 看积分值”的标定步骤 | `MPU6050_YAW_SIGN=1`（`:58`）只是符号 |
| 编码器估角比例 `ODOMETRY_HEADING_SCALE` | **无（只有目测修正）** | `motion_config.h:137-143`：“当前 0.77 系数下退出测得 90.0528°，用户确认实际约 75°… 此为目测修正，非精密标定”。**这个值直接决定纯编码器降级时的航向精度** |
| 灰度阈值 | **无（且是数字 GPIO，没有阈值可调）** | `AGENTS.md` 明确 8 路数字输出；但宽度/连续性门限是初值（`README.md:234`“这些阈值属于未标定初值”） |
| 电机死区 | **无，且当前为 0** | `include/control_config.h:67-68` `MOTOR_LEFT_DEADZONE 0.0f` / `MOTOR_RIGHT_DEADZONE 0.0f` |
| 电机极性 | **有**（架空确认），但 2026-11-09 刚反转且**未重跑任何测试** | `include/board_config.h:19-20`；`README.md:164` 自述“按用户指示本轮未运行主机测试或仿真回放” |
| 安全减速度 `a_safe` | **无** | `motion_config.h:387-392`：250 是“保守估值”，而现场实测约 -95.8 cm/s²（`:327-331` 注释） |
| 灰度前伸 / 轴距 | 只有单点声明，无步骤 | `GRAY_FORWARD_OFFSET_CM 24.0`（`:159`）、`CORNER_RADIUS_CM 24.0`（`:160`） |

**总体判断**：除“每圈计数”外，**没有一份可复现的标定清单**。`README.md:602` 有一段“实车顺序：架空确认轮向与待机→低速验证十字/T/L/短连续弯计数→…→整圈压力测试”，但那是**验证顺序**，不是**标定步骤**（没有说每步测什么量、记到哪里、达标判据是什么）。

### 未标定参数表（`include/motion_config.h`，按对完赛影响排序）

| 排名 | 参数 | 当前值 | 行号 | 状态 | 对完赛的影响 |
|---|---|---|---|---|---|
| 1 | `ODOMETRY_DISTANCE_SCALE` | `1.0f` | :136 | 由 1064 计数换算，**新轮未跑 1 m 复核** | 所有段长、路口距离、制动窗口、最终 STOP 距离全部按比例缩放。偏 5% 就足以在 27 个动作后累积成整段错过 |
| 2 | `LEFT/RIGHT_COUNTS_PER_WHEEL_REV` | `1064.0f` | :152-153 | 左轮实测 10 圈，**右轮未测** | 左右不等 → 直线持续偏航；编码器估角直接错 |
| 3 | `WHEEL_TRACK_CM` | `14.0f` | :154 | 用户声明，无实测步骤 | 差速转弯的圆弧半径、编码器估角都按它算 |
| 4 | `ODOMETRY_HEADING_SCALE` | `0.641f` | :142 | **目测修正**（90.05°→75°） | IMU 一旦降级，航向全靠它；误差直接变成转弯过/欠转 |
| 5 | `BRAKING_SAFE_DECEL_CM_S2` | `250.0f` | :392 | 保守估值，**现场实测约 95.8** | 高估 2.6 倍 → 入弯制动距离严重不足 → 高速组冲过角点（`AGENTS.md` 已记录“二弯以 122 cm/s 冲到触发点、过角点 10.5 cm”） |
| 6 | `SPEED_FEEDFORWARD`（`255/500`） | `0.51` | :187 | 按 5 m/s 假设反推，**5 m/s 本身未实测** | 前馈错 → 速度环长期靠积分拉，起步/切段响应慢，差速权限被吃掉 |
| 7 | `POSITION_KP_CM_S` | `1.8f` | :207 | 初值 | 2026-11-08 现场根因之一：`position=3` 只产生 ±0.16 cm/s 半差（按旧 `POSE_GRAY_TRIM`）。恢复灰度控向后这个增益**没有按新控制律重标** |
| 8 | `STRAIGHT_YAW_DAMPING` | `1.2f` | :482 | 本轮新增，注释自己写“未标定初值，抖动未消可试 1.5–2.5，摆振则降到 0.8” | 直行摆振/抖动的唯一旋钮；未上板 |
| 9 | `CORNER_ARC_RADIUS_CM` / `CORNER_ARC_SPEED_CM_S` | `13.0f` / `70.0f` | :313 / :319 | 注释记“实车 106 cm/s 进弯咬不住弧线，先降到 60”，**当前却是 70** | 滚动转弯的核心；且与生成器的 15.0 双源（见 C2 附注） |
| 10 | `TURN_PIVOT_APPROACH_CM` | `10.0f` | :306 | 本轮从 17 改 10，**未上板** | 起转点整体前移 7 cm，出口线捕获窗口随之移动 |
| 11 | `MOTOR_LEFT/RIGHT_DEADZONE` | `0.0f` | `control_config.h:67-68` | **完全未标定** | 低速（转弯内轮、离口 16 cm/s）时开环误差最大，正是最需要精度的区间 |
| 12 | `MPU6050_CALIBRATION_MAX_BIAS_LSB` / `..._CENTRAL_SPAN_LSB` | `328` / `64` | :396-397 | 初值 | 门限过严 → 现场反复“IMU 校准失败→降级编码器”（`AGENTS.md` 记录阶段 7 失败、中位数 -2006、跨度 2305） |
| 13 | `JUNCTION_COUNT_CLEAR_CM` | `2.0f` | :406 | 初值，注释自认“路口间距须大于此值” | 相邻路口 <2 cm 会漏计；且无人测过赛道最小间距 |
| 14 | `JUNCTION_SETTLE_SPEED_CM_S` | `28.0f` | :374 | 注释“待实车标定” | 转弯外轮上限，直接决定转弯耗时与出口稳定性 |

---

## 建议（按性价比排序，注明验证方式）

### P0 — 不改控制律，只让“测得出问题”

| # | 动作 | 为什么性价比最高 | 验证方式 |
|---|---|---|---|
| 1 | 修 `run_host_tests.sh:141`：把 `"$test_binary"` 移进 `if` 分支的末尾，或改成 `if ...; then ...; "$test_binary"; fi` | 一处 3 行改动，去掉 6 行重复 PASS，并让 `test_reverse_feedback` 真正被门禁（或显式记为“必须补的缺口”而不是“跑过了”） | 重跑 `sh test/run_host_tests.sh`，确认 `test_start_pose_realign` 的 PASS 只出现 1 次；`grep -c "^PASS"` 应减少 6 |
| 2 | 把 `test_motor_hal.c:85,87` 的 IN1/IN2 期望按 `board_config.h:19-20` 更新（左 IN1 高、右 IN1 低） | 这是当前**唯一**挡住聚合套件继续的红测；修掉它，后面 ~60 条断言（含 `test_route_schemes`）才会真正执行，红测清单才能收敛 | `sh test/run_host_tests.sh`；期望继续跑到下一个失败点，把红测清单从 1 个变成“真正的 N 个” |
| 3 | 在 `platformio.ini` 显式加 `-DROUTE_SCHEME_SELECT=1`（或把 `src/route_table.c:15` 的默认值改成 1），并在 README 写明“改方案 = 改这一处” | 直接决定实车跑的是 4 行调试表还是 30 步正式赛道。这是“完赛成功率”最大的单点，改动 1 行 | `pio run` 后用 `arm-none-eabi-objdump -s -j .rodata .pio/build/genericSTM32F103C8/firmware.elf` 或读 `route_count` 符号，确认 = 30；再对 `docs/evidence/` 里已有的 `route=` dump 复核 |
| 4 | 让 `src/route_table.c` 回到生成器产物：`python3 test/sync_new_track_routes.py` 后重跑 `--check` | 一次操作同时消掉 `run_distance_node_contract_tests.sh`(rc=1) 与 `test_route_schemes`(rc=134) 两个红测，并让表与 manifest 单一真源 | `python3 test/sync_new_track_routes.py --check` 退出 0；`sh test/run_distance_node_contract_tests.sh` 退出 0；`test_route_schemes` 退出 0 |
| 5 | 给 `test_short_link.c` / `test_turn_angle_exit.c` / `test_pose_node_authorization.c` / `test_pass_heading.c` 各自写一行注释，标明“夹具过期（引用已删除的 `turn_exit_search`）”或“真回归”，并把确认结论写进 `test/run_pending_rewrite_tests.sh` 的清单 | 现在 4 个 rc=134 无法分类，等于 4 个黑盒。分类成本远低于修，但收益是“知道还剩几个真 bug” | 逐个 `git log -S turn_exit_search -- src/route.c` 找到删除提交，对照夹具断言；结论写进该脚本头部注释 |

### P1 — 补“排障价值最高”的可观测性

| # | 动作 | 验证方式 |
|---|---|---|
| 6 | 给 `NavigationTraceSample` 加 4 个字段：`pose_x_cm, pose_y_cm, pose_cross_cm, imu_heading_offset_rad` | 在 `test_start_pose_realign.c` 里加断言：段长 0 行时 `navigation_trace` 最新样本的 `pose_cross_cm` 非零且 `pose_gap_bar_cm` 递增。RAM 成本：4 × 4 B × 128 = 2 KB（当前 RAM 10888 B，F103C8 有 20 KB，**可行但需要确认余量**） |
| 7 | 把 `NAVIGATION_TRACE_CAPACITY` 从 128 提到 512（512 × 5 ms = 2.56 s），或改成“双窗口：最近 128 帧 + 每 50 ms 一条的长历史 256 帧” | 后者更省 RAM。验证：现场 dump 能覆盖“位姿开始漂移 → 停车”的完整链条 |
| 8 | `start_observation` 增加结构化拒绝原因：`start_gate_ok`（位姿/标定/路径/IMU/计时各一位）+ `start_single_line_count` | `test_configured_start.c` 里已有 4 类拒绝场景，加断言即可 |
| 9 | 新增 `LineStopReason` 细分或 `GrayLossKind` 子码：全白 / 宽线 / 多区域 / 元件图形 / `gray_plausible` 否决 | 用 `test_straight_gray_steer.c` 已有的“位姿横偏 >12 cm 时窄线仍可信”场景做正例；构造 mask=0 场景做反例 |
| 10 | 加一个 `g_diagnostics.diag_layout_crc`（编译期 `sizeof(ControlDiagnostics)` + 关键字段 offset 的常量） | `test_configured_start.c` 加一行 `assert(diag_layout_crc != 0)`；现场 dump 时先读它再解释 RAM，避免 2026-10-30 那种“旧布局解码”事故 |
| 11 | 接一条 UART 遥测（哪怕只在 STOP 后一次性 dump `stop_snapshot` + 最后 128 帧 trace 的 CSV） | 这是把“跑圈时拿不到数据”变成“跑完能取”的最低成本方案。验证：跑完一圈后串口能吐出可解析的 CSV，且主循环 `task_duration_us` 峰值不因 UART 阻塞上升（看 `task_overrun_peak_us`） |

### P2 — 标定与参数

| # | 动作 | 验证方式 |
|---|---|---|
| 12 | 写 `docs/calibration/README.md`：把“每圈计数”已有的 10 圈法作为模板，为**轮径（滚动周长）、轮距、1 m 直线距离、IMU 90° 积分、电机死区、a_safe** 各写一段“怎么做 / 记什么 / 达标判据 / 写回哪个宏” | 判据：一个没参与过本项目的人照文档能独立完成 6 项标定并写回，且 `pio run` 通过 |
| 13 | 补测右轮每圈计数（左 1064 是实测，右是抄的） | 架空手转右轮 10 圈，读 `g_diagnostics.right_encoder`；与 `LEFT_COUNTS_PER_WHEEL_REV` 比对，差 >2% 就分开设 |
| 14 | 用新轮重跑 1 m 直线距离复核 `ODOMETRY_DISTANCE_SCALE` | 地面标 100 cm，低速直行，读 `g_diagnostics.distance_cm`；偏差 >2% 就调 scale（这是 P0 之外对完赛影响最大的单项） |
| 15 | 实测 `a_safe`（现场已有 -95.8 cm/s² 的单点数据，`BRAKING_SAFE_DECEL_CM_S2` 仍是 250） | 从 100 cm/s 全力停车，量滑行距离 d，`a = v²/(2d)`；建议取 3 次最小值再打 0.8 折写回 |
| 16 | 把 `CORNER_ARC_RADIUS_CM` 在生成器与 `motion_config.h` 之间改成单源（生成器从 `motion_config.h` 解析，或加一个 `--check` 断言两边相等） | `python3 test/sync_new_track_routes.py --check` 增加这条断言；故意改错一侧应失败 |
| 17 | 低速（≤40 cm/s）标 `MOTOR_LEFT/RIGHT_DEADZONE`：给固定 PWM 找“轮子刚开始转”的临界值 | 架空逐档加 PWM（0,5,10,…），记录起动阈值，取两侧各 0.8 倍写入 |

### P3 — 用现有测试资产换覆盖

| # | 动作 | 验证方式 |
|---|---|---|
| 18 | 把 `test_reverse_feedback.c` 的极性夹具按 `ENCODER_LEFT_SIGN=-1 / RIGHT=+1` 更新，去掉 `ROUTE_OLD_ENCODER_TESTS` 门禁 | 反向确认（`SPEED_REVERSE_CONFIRM_S/CM`）进入默认门禁；这是两次现场“启动即停”的路径 |
| 19 | 为 `src/main.c` 抽出一个 `main_step()`（把“读灰度→算→发电机→更新诊断”那段从 HAL 里剥出来），用 fake GPIO/定时器跑主机测试 | 覆盖按键去抖、START 门禁、STOP 循环、计时保护接线——目前**完全无覆盖**的最高风险文件 |
| 20 | 给方案 5/6 的高速段加一条主机回归（固定 cruise=220，跑 30 步，断言不 `ROUTE_FAILED`） | 直接暴露 `AGENTS.md` 记录的 Q13 出弯 `ROUTE_FAILED/11` 与 idx 21 `LINE_STOP_LOST`；即使暂时不修，也能防止“以为它是好的” |
| 21 | 补 `JUNCTION_COUNT_CLEAR_CM` 边界用例：相邻路口 1.5 cm / 2.5 cm 各一例 | 直接对应 `motion_config.h:406` 自认的风险；用 `test_short_link.c` 的短段场景改造最快 |

---

## 一页结论

1. **“97 PASS”不成立**：当前 `sh test/run_host_tests.sh` 退出 134，只有 37 行 PASS（其中 6 行是重复执行产生的），并在 `test_motor_hal.c:85` 的过期极性夹具处 abort；另有 7 个套件默认被 SKIP、1 个孤儿套件（`run_pass_heading`）。
2. **红测分三类**：真 bug 1 个（`run_host_tests.sh:141` 陈旧二进制）；夹具过期 4 个（`test_motor_hal`、`test_short_link`、`test_turn_angle_exit`、`test_pose_node_authorization`/`test_pass_heading`）；期望值来自 WIP 表 2 个（`test_route_schemes`、`sync_new_track_routes.py --check`）。
3. **最危险的“测不出来”**：`pio run` 默认编译的是 4 行调试表（`src/route_table.c:15` + `platformio.ini` 无 `-D`），正式 30 步赛道表不在产物里；`src/main.c` 零主机覆盖；反向反馈确认默认不跑；`gray_plausible` 位姿否决只有 1 个未提交的新测试。
4. **可观测性最大缺口**：`navigation_trace` 没有位姿字段、窗口只有 640 ms，恰好装不下 2026-11-08 那次“位姿漂移→否决灰度→盲行→停车”的完整链条；且**没有任何串口遥测**，只能靠 SWD halt-dump。
5. **标定**：只有“每圈计数”一项有可复现步骤（且只测了左轮）；轮径/轮距/距离 scale/IMU 比例/死区/a_safe 全部没有步骤。对完赛影响最大的是 `ODOMETRY_DISTANCE_SCALE`(:136)、`COUNTS_PER_WHEEL_REV`(:152-153)、`BRAKING_SAFE_DECEL_CM_S2`(:392，现场实测只有标称的 38%)。
