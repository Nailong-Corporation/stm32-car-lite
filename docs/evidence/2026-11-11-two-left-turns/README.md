# 2026-11-11 元件保持、相邻节点与短连接左转

本轮用户首先要求读取 DAP（不检查固件完整性），修复 Q13 30 cm 短连接左转偶发失败与 215 cm 行电阻后角点晚转；随后补充索引 3 的侧面三极管偏航、目标三极管右转未执行，并再次指出短连接失败。全部任务合并处理。

## 只读现场及解释边界

使用自定义 `read-state.gdb` / `read-target.gdb` / `read-short.gdb` 和受管 shell：OpenOCD → GDB halt → 读 RAM/诊断/表行 → resume → detach → 关闭 OpenOCD。没有 Flash 镜像转储、校验和或二进制比较；表行只用于解释参数。未复位、未写控制变量、未发 START、未操作电机、未烧录。初始 1 MHz SWD 连接响应不匹配；500 kHz 成功。

`read-time.elf` 在构建前归档；三个 SRAM 文件与各自文字读取结果对应。按该 ELF 类型解释的路由和停车快照自洽，但这不证明板上固件与本地一致。不要用重新构建的 ELF 替换读取时 ELF。最终新增状态成员置于原 padding 中；RoutePlanner 总大小仍 992 B，LineFollow 仍 9816 B。最后编译尺寸以 build-final.log 为准。

- `state.txt` / `ram.bin`：索引 3、FOLLOW、count=1，LINE_STOP_LOST，IMU 正常、速度无故障。原点 314.439362，节点 321.908386（进度 7.469，0x1f），随后 322.928833 / 0x0f。停车 354.973480（进度 40.534）；短轨迹无法复原所有侧面图形输入。支持“中途图形后丢线”，不能据此证明每一个偏航控制周期。
- `state-target.txt` / `ram-target.bin`：索引 3、FOLLOW、count=4，LINE_STOP_LOST，动作未授权。原点 310.967285，全排首帧 463.053223（进度 152.085938），确认 463.414612（进度 152.447327）；普通门禁进度 185−27.85=157.15，节点被当成过口。停车 493.141785（进度 182.174500）。不能把这次称为“已经右转但出口失败”。
- `state-short.txt` / `ram-short.bin`：索引 8、EXECUTING → FAILED/EXIT_RECAPTURE，索引 9 尚未执行。停车 32948 ms，d=1097.76245，实际累计转角约 −89.27°。到角搜索开始 32173 ms / 1085.75916，775 ms / 12.00329 cm，距离截止先到。最后有效单区域三路 0xe0、position=+5，被原短连接 ±3 拒绝。forward=19.074419、lateral=8.643437，剩余空间 30−max(7,|lateral|)−forward=2.28214 cm，尚非空间不足。IMU 正常、无速度故障。

本轮没有 215 cm 行完整现场；其修复是源码缺陷及合成回归，不宣称已经由实车轨迹确证。

## 实现

### 短连接出口

`enter_clear()` 不再把仅由位姿近角点条件设置的 line_exit_confirmed 当作真实出口证明。显式短连接须有连续出口采样，否则先走既有有界出口搜索。保留投影、剩余空间和入口实速门禁，不重新走表内 14 cm。

短连接搜索保留 ±3 三帧快速确认；超出 ±3 的有效单区至多三路边线，逐帧要求与出口轴航向差 ≤0.30 rad、采样连续且同侧，至少三帧、50 ms、0.5 cm 全部满足后才能交接。跨侧重建窗口，丢线/宽线/多区域/航向不合格清除。1200 ms/12 cm 及空间不足仍优先，不能迟到成功。

新增 `JUNCTION_SHORT_LINK_EXIT_EDGE_STABLE_MS=50` / `_CM=0.5`，依据本次约 55 ms 的窄边可见窗口，通用性仍需实车复核。普通非短连接搜索沿用原规则。狭窄笔画也可能形成相同输入，不是语义识别；确认偏侧线不意味着真实横偏已经归零。

### 电阻后相邻角点

旧位姿 passing CLEARING 满 2 cm 直接 complete_clear()，清空中心历史并丢掉当前角点帧。新路径记录真实连续中心走廊（3 帧/20 ms/0.3 cm），满原去重距离后保留最后中心帧的真实时间与里程，并把当前帧交回正常候选。新节点仍走形状/侧别/位移/采样确认及距离门禁。无走廊的持续图形不能自建中心历史重复计数。新全排角点独立保存首帧基准，不借电阻旧 PASS 保持。

215 cm 正段距仍使用距离授权，count=5/6 不改变 187.15 cm 门禁；本轮没有改为计数优先。

### 侧面三极管与目标全排横线

旧保持仅由 0xff 建立，0x1f→0x0f 的侧面图形无法锁存，过口后的窄斜笔画可能重回灰度 PID。现在门禁前至少四路、符合节点分型的部分分支首帧建立 SIDE 保持，沿本行 turn_approach_cm 有界保持入口航向，跨候选/离口也冻结灰度 PID；该行仍为 19 cm，不改表。保持不更新可靠线时间，不豁免丢线或硬反馈保护。

SIDE 不可作为提前转角锚点；同一个连续候选随后出现全排横线时，另存全排首帧成为 PENDING。候选取消或节点已经确认通过则变为 PASS，旧图形不得重新绑定新目标。原全排重武装/时限和目标接近段行为保留。

`bar_marks_corner()` 是本轮开始前工作树已有修改，已经保留；它只在原全排候选连续确认、且首横线+配置接近+24 cm 探头到达几何段末时允许绑定目标。新测试使用本次精确原点与横线距离验证，另外验证部分前沿→全排不会被新 SIDE 保持挡住。该测试在本轮归档 before 上也通过，不能将既有修正写成本轮新增代码。未改 185 cm 距离、19 cm 接近或表内任何数值。

## 验证

所有主机测试使用实际 C 实现及 ASan/UBSan；控制器用例包含真实极性转换/多数滤波/编码器/IMU 输入，路由用例隔离状态交接证据。原始回放与合成输入区分如下：

| 检查 | 当前源码 | 本轮归档 before |
|---|---|---|
| transverse_bar_hold（新增侧面及目标现场数字） | 44/44 PASS | `--before-side` 2 PASS / 4 FAIL；目标现场数字用例已由既有 WIP 修复 |
| passing_corner_handoff（两极性×IMU） | 40/40 PASS | 16 PASS / 24 FAIL |
| two_turn_short_link（两极性） | 10/10 PASS | 4 PASS / 6 FAIL；复现无线位姿假交接 |
| short_link_edge（两极性） | 14/14 PASS | 4 PASS / 10 FAIL；真实回放原距离截止 |
| 历史 short_link_exit_capture | 12/12 PASS | 历史证据保持 |
| pose_exit_search | 16/16 PASS | 原 controller 边沿噪声片段已改为短于新稳定窗口；另验证稳定边沿可交接 |
| pose_turn_distance / pose_node_authorization / bottom_right_turn / straight_gray_steer | 均 PASS | 见独立日志 |
| pose_clear_anchor | 14 PASS / 2 FAIL | 同样 14 PASS / 2 FAIL，controller_row6:403 枢轴轮目标断言，发生在 CLEARING 前 |

真实短连接回放从 32313 ms 授权搜索检查点开始，使用 128 帧 GPIO/编码器/IMU，forward/lateral 从停车帧反积分恢复，灰度滤波暖机后核对每帧。修复后 32938 ms 确认 +5 边线、交接剩余 2.44730 cm（航向差 0.01294 rad）；随后明确使用合成输入，约 2.460 cm 后第二次左转并完成出口，进入下一行 TRACKING。短窗口不能证明此前所有动作正确，合成续行不能称为实车完成。详见 edge-stable-results.txt 及 edge-stable-after/before.log。

最终 `pio run` 成功：Flash 55132 B / RAM 11180 B；`git diff --check` 通过。完整 `run_host_tests.sh` 已纳入新测试并运行，仍在既有 pose_clear_anchor 的 controller_row6 两极性断言停止；归档源码基线复跑同样失败（clear-baseline.log）。不能宣称完整主机套件全绿。更后面的既有 HEXAGON 夹具本轮聚合未运行到。

README 两幅 Mermaid 同步为新保持/交接规则，未运行渲染器。外部仿真器未修改。助手没有执行烧录或实车复测；现场参数由用户手动跑出的输入取得，不能把主机通过当作实车成功率保证。
