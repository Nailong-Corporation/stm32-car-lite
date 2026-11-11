# 2026-11-11 右上三极管后电阻紧接转角

用户先报 `{2,28,CUSTOM_TURN,80,-90,false,95,0,TURN_RIGHT_ANGLE_STRAIGHT_CM}` 的三极管通不过（已确认通过后），再报同一行“三极管左侧是电阻，紧随其后是要转弯的路口，但路口和电阻被判成同一个，导致在下一个路口转弯（过了）”，并明确授权“可以把这里当作特殊情况处理”。

## 只读现场

`read-state.sh` / `read-exact.sh` / `read-resistor-corner.sh` / `read-retest.sh`：受管 OpenOCD → GDB halt → 读 RAM 与诊断 → resume → detach → 关闭。未比较 Flash、未复位、未烧录、未写控制变量、未请求 START、未操作电机。1 MHz SWD 响应不匹配，500 kHz 成功。`read-time.elf` 为构建前归档，按读取时布局解释；不代表板上二进制一致。

- `state.txt` / `ram.bin`：索引 12（215 cm 行）在到角搜索中 `EXIT_RECAPTURE`；该行前一段普通出口只出现 `0x60/+4 → 0xE0/+5` 约 165 ms / 2.59 cm，被旧 250 ms/6 cm 门槛拒绝。搜索 12 cm 到限停车。
- `state-retest.txt` / `ram-retest.bin`：索引 14、`ROUTE_FAILED/EXIT_RECAPTURE`，`clear_progress≈82.8 cm`，搜索已走满 12 cm；索引 14 是紧接 95 cm 行的下一段（x275 南下至 Q18）。因此用户描述的“电阻和角点被当成同一个、在下一个路口才转”体现在 95 cm 行的枢轴上，而现场停在其后继行。
- `state-resistor-corner.txt` / `ram-resistor-corner.bin`：同一运行的后续状态，`turn_trace` 稀疏 20 ms 样本，不能当作完整原始回放。

## 根因

8 路杆在轮轴前 24 cm、半跨 3.85 cm。这条行里电阻 R17 与 (275,0) 角点相距不足 28 cm，`turn_approach_cm=9` 的直走距离让枢轴落在几何角点前 15~28 cm。枢轴绕轮轴旋转，出弯时车轴停在角点之前，出弯线与目标线平行错开同样距离，24 cm 前伸杆看不到 x=275 的线：只会在下一个路口才转，或等 12 cm 搜索耗尽后停车。

## 修复（用户授权特例，仅该行）

- `route_scenario_close_corner()`：`include/route.h` 声明、`src/route.c` 弱默认 `false`、`src/route_table.c` 强定义。按**表内容**识别，不绑定行号：段长 95、−90°、`turn_approach_cm` 等于普通直角直走距离、且前一行是 215/220 cm 北上长段。方案 2/6 里 95 cm 的左转行前面是 185 cm 横向段，不会被误判；用户增删行或改索引也不失效。
- `begin_action()` 对该行把 `turn_approach_origin_cm` 设为授权时的里程，`turn_approach_cm` 改为「几何角点里程 − 授权里程」。段距门禁、计数、转角、速度、`segment_length_cm`、第 9 列数值全部不变；用负值/非有限值仍按原表校验。
- 结果：枢轴落在几何角点上，出弯后 24 cm 前伸杆正好压住新线段；不再把电阻与角点合并成一个路口。
- `test/sync_new_track_routes.py` 同步同一强定义，`--check` 通过。

## 同轮：普通出口搜索的同侧偏边

索引 12 的真实窗口只有 165 ms / 2.59 cm，旧 `250 ms/6 cm` 必然超限。仅普通（非短连接）搜索改为：

- 单区域、至多 3 路、位置有限；同侧连续 ≥3 帧；
- 每帧与出口轴航向差 ≤`JUNCTION_EXIT_SEARCH_EDGE_HEADING_RAD=0.30 rad`；
- 持续 `JUNCTION_EXIT_SEARCH_EDGE_STABLE_MS=100 ms` 且前进 `0.5 cm`；
- 1200 ms/12 cm 与短连接空间检查仍先执行，不能迟到成功。

短连接原 ±3 三帧 + 50 ms/0.5 cm 规则不动；普通居中 ±2 三帧快确认也不动。真实 128 帧回放（44658–45293 ms）逐帧一致，45228 ms 确认 `0x60/+4`，剩余预算 495 ms / 0.996 cm。

## 验证

| 检查 | 结果 |
|---|---|
| `run_close_resistor_corner_tests.sh`（真实表 + GraySensor + 控制器，方案 1/4 × 两极性，ASan/UBSan） | **64/64 PASS** |
| 同上 `--before`（仅替换本轮归档 `route.c`） | **36 PASS / 28 FAIL**（角点未授权、仍 9 cm 起转） |
| `run_ordinary_exit_edge_tests.sh` | **46/46 PASS**（真实回放 + 合成续行） |
| `transverse_bar_hold` 44 / `passing_corner_handoff` 40 / `two_turn_short_link` 10 / `short_link_edge` 14 | PASS |
| `pose_turn_distance` / `pose_node_authorization` / `bottom_right_turn` / `straight_gray_steer` / `pose_exit_search` / `short_link_exit_capture` / `route_capacity` | PASS |
| `pio run` | SUCCESS，Flash 55588 B / RAM 11180 B |
| `git diff --check` / `sync_new_track_routes.py --check` | 通过 |

完整 `run_host_tests.sh` 已纳入新脚本并运行，仍停在既有 `run_pose_clear_anchor_tests.sh` 的 `controller_row6` 两极性断言（改前源码同样失败），不能宣称全绿；更后面的 HEXAGON 夹具本轮未跑到。

**未烧录、未实车复测。** 95 cm 行的完整轨迹无法从本次 DAP 重放（它已跑到索引 14），上述 95 cm 用例是合成输入 + 真实表/滤波/控制器；不能据实车现场判定该行已修好。若以后手工改该行段长/角度/第 9 列，特例会静默失效（回到普通 9 cm 逻辑），需重新核对。外部仿真器未同步。
