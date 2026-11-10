# 2026-11-10 三极管正面横线：锁航向直走，暂停灰度PID

## 用户需求与上一轮无效的原因

用户反馈：三极管从正面进入后是两个斜向分支，车有较大概率继续沿斜线巡线（即使选到同侧分支，角度也会偏）。要求**一检测到正面横线就保持位姿、按表内距离直走、暂停灰度PID**。上一轮（仅 `turn_approaching` 内冻结 PID）实测无效。

只读审查确认缺口：上一轮只覆盖“节点已授权进入 EXECUTING 接近段”。真实多发路径是

`横线被确认但正段距未达标 → passing_junction → CLEARING（位姿 2 cm）→ FOLLOW → 单区域斜笔画 → 位置PID`

另有两条同源路径：候选被取消/侧别改变后直接回 FOLLOW；以及 `gray_is_component_pattern()` 不含全排 `0xFF`（单区域宽线仅 5～7 路），无法充当“首帧横线”锁存。

## 实现

- `RoutePlanner` 新增 `bar_hold_state`（NONE/PENDING/PASS/TARGET）、`bar_hold_index/origin_cm/heading_rad/ms/clear_count`、`bar_hold_complete`；对外只增加 `route_bar_hold_active()` 查询，未新增控制模式开关。
- 适用行：`turn_approach_cm>0`、非圆弧、非显式短连接、LEFT/RIGHT/CUSTOM_TURN。**新建**锁存仅允许 FOLLOW、CANDIDATE、passing CLEARING；脊线判据是**滤波后的 `line_mask==0xFF`**，不等三帧节点确认。EXECUTING 只允许**维持**已有保持，不允许新建，因此已授权动作不会因后来又见横线而重算距离或航向。
- 候选取消、侧别重建、确认为非目标过口：`PENDING → PASS`/`NONE`，**只解绑不撤销直走**；非目标过口仍正常计一次数、仍走原 2 cm 去重，保持独立于这些流程。
- 只有“原横线候选连续确认 **且** `route_target_ready()` 为真”才 `PENDING → TARGET`，并把首帧 `d/h` 传给 `begin_action()` 的 `turn_approach_origin_cm`、`entry_heading`、`action_start_heading`；确认前行程与 BRAKING 行程都计入表内距离。已被判非目标的旧横线永久失去绑定，新节点不得借用它的基准。
- `line_follow.c` 在姿态 FOLLOW 分支**之前**新增统一保持分支：复位位置PID、以锁存航向+`JUNCTION_YAW_DAMPING` 走 `straight_targets()`，最终双轮不超 `min(base_speed, turn_speed, JUNCTION_SETTLE_SPEED_CM_S)`；灰度 `position`、笔画方向、短暂居中、多区域、无线都不参与转向。BRAKING 仍零输出优先。
- 保持期间置 `abnormal`（不更新可靠线时间、不扩大 `route_owns_gray_loss` 豁免），原 2000 ms/30 cm 丢线保护与入口时限照旧。
- `bar_hold_complete` 一次锁存：**未完成时先查首帧总时限，再接受当帧到距**（同帧到限必须先停车）；已完成等待重新武装时不再被迟到超时误停。连续横线不刷新窗口；走满后需连续 3 帧居中窄线（≤3 路）才重新武装。START、进入 RECOVERING、真正开始枢轴、换表项均清除。

## 验证

- 新增 `test/test_transverse_bar_hold.c` + `test/run_transverse_bar_hold_tests.sh`（17 用例 × 2 灰度极性 = 34 组，ASan/UBSan，已接入 `run_host_tests.sh`）：**34 PASS**。覆盖首帧冻结、用户行 185/19 且计数3不提前授权、非目标过口返回 FOLLOW 后左右斜笔画/短暂居中/多区域/无线均不恢复PID、保持走满19 cm、门禁跨过后旧横线不补授权、首帧基准跨确认与 BRAKING 传递、后到横线不改基准、新目标不借旧基准、重复横线不刷新、候选取消/侧变、同帧到限先停车、完成后等待不误停、丢线保护、排除 STOP/STRAIGHT/HEXAGON/arc/shortlink、START/RECOVERING/换行清理。
- 归档旧源码对照（`--before`，`route-before.c`/`line-follow-before.c`，头文件与其余依赖为工作树）：**PASS=16 FAIL=18**（两种极性的 `first_sample`、`early_pass`、`heading`、`bound_target`、`repeated_bar`、`cancelled_candidate`、`side_change`、`deadline`、`deadline_completion`）。日志 `archived-before.log`；更早一次“工作树旧源码”基线在 `before.log`（注明未提供归档文件、按 SHA-256 核对）。
- `run_straight_gray_steer_tests.sh` 11486 项 PASS（±110°、横线全排后14 cm 保持、偏侧/多区域/无线不纠偏、航向偏离回正）。其中“航向输入回零瞬间”的旧断言已改为允许滤波角速度的阻尼衰减，并验证最终收敛——旧断言要求同一帧差速立即归零，与新增角速度阻尼冲突。
- `run_pose_exit_search_tests.sh` 16 组 PASS；`run_pose_turn_distance_tests.sh` 四配置各 3790 PASS；`run_pose_node_authorization_tests.sh` 四配置各 24302 PASS；`run_route_capacity_tests.sh`、`run_parallel_lines_tests.sh` PASS。
- 完整 `run_host_tests.sh` 仍退出 134，停在**既有** `test_hexagon.c:63` 的 `enter_ring` 旧夹具断言（与本轮无关），完整日志 `host-after.log`；**不能宣称完整主机套件全绿**。
- `pio run` SUCCESS：Flash 53552 B / RAM 11180 B（`build.log`）；`git diff --check` 通过；README 两幅 Mermaid 已同步，未运行渲染器。

## 边界

- 未烧录、未实车复测。本轮只证明源码可复现“横线后跟斜笔画”的缺口已被约束，不保证实物三极管窗口、19 cm 长度或 16 cm/s 上限在真车上合适。
- 判据是**滤波后全排 0xFF**；若实物横线在某个高度只覆盖 4～7 路，仍会按普通巡线处理。需要覆盖时应在实物量测后改判据，不要放宽成任意宽线。
- 保持期间的轮速上限沿用既有 `JUNCTION_SETTLE_SPEED_CM_S=28` 与表内 `turn_speed`；若实测发现在横线上仍被斜笔画推歪，先查 IMU 航向漂移和该上限，不要再恢复灰度PID纠偏。
- STOP/STRAIGHT/HEXAGON、圆弧行、显式短连接、非 90° 行（`turn_approach_cm>0` 时同样适用，但保持基准规则一致）之外的分支未改动；显式短连接仍用投影几何，其 `turn_approach_origin_cm` 不被横线里程覆盖。
