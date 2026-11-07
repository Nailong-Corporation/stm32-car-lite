# 右上角未右转：计数 9/11 与距离授权

只读现场：ST-Link 2000 kHz，GPIOB ODR=0（STBY 低，电机待机）后短暂停核保存 20 KiB SRAM 与 64 KiB Flash，立即 resume/shutdown。未复位、未写入、未发送 START、未烧录、未操作电机。板上 Flash 前 51540 B 与读取前本地 bin 逐字节一致。

## 现场数据

- 停车：`LINE_STOPPED / LINE_STOP_ROUTE`，`route_failure=EXIT_LOST`，更新前状态 `ROUTE_RECOVERING`。
- `route_index=1`、`junctions_seen=9`、`passing_junction=true`；段长 370 cm，`final_segment_progress_cm=633.0`，即距离早已耗尽。
- 状态机层面：本次右上角节点被当作**非目标节点直行通过**（`last_confirmed_kind=CENTER_BRANCH`），从未进入 EXECUTING；随后离口找线超距 -> 恢复 -> 二次丢线停车。
- 航向源 `HEADING_IMU`，IMU 初始化本次成功（与上一轮编码器降级的现场不同）。
- `entry_heading=1.659 rad`、`pose_axle=(667.3,-43.0)`，与表中右上角 `(375,0)` 相差约 290 cm，说明累计里程/位姿已严重超前，但表内 370 cm 段已被判定耗尽。

## 为什么没转

当时实现已按上一轮“正计数必须数满”改成**计数唯一授权**：9 < 11 时该段永远是 passing（非目标），即使距离早已走满、即使真的到了右上角，也不会执行右转；然后靠离口窄线去“直行通过”，在角点无线可找时按丢线停车。

用户随后明确规则：**路口数未达标也行，只要距离达标，下一个路口就转弯**。实现已恢复为“最多计数 OR 总段距离任一达到 + 仍须确认真实灰度节点”：

- `route_target_ready()` 恢复 `count_ready || distance_ready`；
- `refresh_distance()` 不再在计数不足时压制 search_pending（距离可正常耗尽并进入低速搜口）；
- `line_follow` 的目标接近判定同时接受距离耗尽，距离达标后进入入口减速/搜口逻辑。

因此同一现场重跑时，段长 370 cm 走满后的下一个确认节点（右上角）会获得动作授权，而不再被当成中间路口直过。距离本身仍然不会盲转、不会合成节点。

## 验证与边界

- 定向回归：距离/计数契约（19 checks，两极性×两 IMU）、位姿授权（28 checks）、满角退出（204 checks）、双边电阻（4 组 1902 checks）均通过；`pio run` 成功（Flash 51180 B / RAM 10832 B）；`git diff --check` 通过。
- 聚合 `test/run_host_tests.sh` 仍未跑通：用户工作树 `src/route_table.c` 是本地手工调试值（scheme1/2 cruise 80、scheme3 turn 18 等），与 `test/new_track_routes.json` 生成源不一致，`sync_new_track_routes.py --check` 在第一步就失败。未用生成器覆盖用户调试表，因此不宣称全套通过。
- 计数 9/11 的成因（漏计两处还是原表把三极管重复计为多口）仍未确证；本次只保证距离达标后下一个确认节点会转弯。
