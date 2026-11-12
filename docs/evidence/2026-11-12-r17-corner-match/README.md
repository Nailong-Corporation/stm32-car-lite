# R17 后 95 cm 行漏首口：前一弯出口方向位移

用户确认本次是首次经过 R17 后的 **95 cm 行**，目标为 (275,0)，保留其后的四步绕行。不是绕行后去 Q22 的 245 cm 行。上一轮只取消特例必须为 9 cm 的匹配条件，用户实车反馈仍晚一口，不能据此前专项 PASS 判定实车已修好。

本轮没有读取硬件、烧录、复位或操作电机。证据为真实表链接的合成轨迹，不是本次现场历史重放。

## 可复现机制

95 cm 来自两个几何角点之间的 `100 - 5`，但旧代码在前一弯**确认出口**时以当前累计里程建立原点。前一弯枢轴已有出口方向位移，搜索也继续沿该轴前进；这些位移在原点重建时丢失。

新夹具从真实方案 1/4 中前一弯的已授权接近终点开始：实际走完 7 cm 半径的四分之一圆，再走 0/6/10 cm 搜索，使用真实灰度多数滤波确认出口，真实 CLEARING 后推进到 95 cm 行。R17 先确认通过，随后输入位于角点中心提前 24 cm 或杆最外侧提前窗口的部分/全排分支。无需修改运行中的表值或跳过四步绕行。

6 cm 搜索例的旧代码输出（`origin-before.log`）：

```text
completion=1017.3958 west_advance=13.4000 anchor=1017.3958
corner_west=72.899 gate_ready=0 state=3 passing=1 count=2
MISSED first corner; next-node west=106.499 state=2 approaching=1 count=3
```

新代码的同一输入（`origin-after.log`）：

```text
completion=1017.3958 west_advance=13.4000 anchor=1003.9962
corner_west=72.899 gate_ready=1 state=2 passing=0 count=2
pivot_west=100.0991
```

即旧代码把首个目标角点确认为通过节点，下一节点才授权；新代码在首角点授权，并在距前角点约 100.1 cm 处开始左枢轴。没有取得本次实车快照，不能认定这是现场唯一根因。

## 实现范围

仅在下一行满足 `route_scenario_close_corner()` 的前一普通直角弯启用 `close_corner_tracking`。从接近段结束、枢轴实际开始时复用既有 short-link 投影字段，积分出口轴位移；原 short-link 标记和空间保护保持独立。没有把接近段或整个弧长算作补偿。

出口确认时，`anchor_next_segment()` 使用 `d - forward`，95 cm 距离门禁和 `origin + 95 + 5` 几何枢轴使用同一原点。普通其它行仍按动作完成点起算。START、软恢复清除活动标记；位姿提前交棒路径同样锁存一次原点。

保留本轮前阶段的两项修复：特例不依赖第九列恰好 9 cm，改为正距离、非圆弧，保留 95/-90/前段 215 或 220 的识别条件；该特例不使用通用全排横线的提前授权捷径。真实方案 4 的 14/19 cm、四步绕行、所有其它手工表值、速度、全局前瞻及控制律保留。生成器只同步函数模板，未运行生成器，未改外部仿真器。

## 验证

- `sh test/run_r17_turn_origin_tests.sh`：方案 1/4 × 两极性，0/6/10 cm 搜索 × 部分/全排 × 边缘/中心，共 **48 条轨迹 PASS**（4 个构建）。另覆盖活动 tracking 时的 START、实际动作超时后的恢复、近 waypoint 提前位姿交棒。ASan/UBSan。
- `sh test/run_r17_turn_origin_tests.sh --before`：仅替换本次原点修正前的 `route-before-origin.c`，4 个构建均复现上述漏首口、下一口才授权。
- `sh test/run_close_resistor_corner_tests.sh`：当前真实表及第九列 9/14/19 cm 参数矩阵 **256/256 PASS**。`--before-match` 使用归档 `route-before.c` 与 `route-table-before.c`，**106 PASS / 150 FAIL**（`before.log`）。
- `passing_corner_handoff`、`transverse_bar_hold`、`pose_node_authorization`、`pose_turn_distance`、`straight_gray_steer`、`short_link_exit_capture`、`two_turn_short_link`、`pose_exit_search` 8 个最终关联脚本退出 0，日志为 `run_*.log`。
- `test_ordinary_exit_edge.c` 去掉旧 9 cm 硬编码；原始 128 帧现场数据未变，合成续行按当前配置检查保持距离。最终 host 中本套件 **46/46 PASS**。初次过期夹具失败单独保留在 `host-stale-approach-fixture.log`。
- `sh test/run_host_tests.sh`：本轮 535 行含 PASS 后停在既有 `pose_clear_anchor/controller_row6:403`，两极性共 **14 PASS / 2 FAIL**，见 `host.log`。不能宣称完整主机全绿。
- `pio run`：**SUCCESS，Flash 56100 B / RAM 11224 B**，见 `pio.log`。新增 bool 使用结构体 padding，RAM 未增加。历史现场仍必须使用读取时 ELF。
- `git diff --check` 通过。用 AST 单独读取生成器模板，验证 Python 语法及函数尾部与真实表一致；没有运行会覆盖手工表或外部仿真器的生成流程。README Mermaid 已同步文字，未运行渲染器。

## 实车边界

该修正假设前一枢轴开始时横向位置仍对应右边框，因此出口轴投影代表从该角点已走过的距离。它不能校正打滑、编码器尺度或上游真实横偏，也没有验证整圈。复测若仍晚一口，需保留本次现场以区分：目标角点被当 passing，还是本行已经 EXECUTING 并仍在接近阶段；不要继续仅凭现象放宽全局距离门禁或切为计数优先。
