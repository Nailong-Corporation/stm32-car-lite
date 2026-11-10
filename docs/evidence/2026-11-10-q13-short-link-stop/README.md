# 2026-11-10 Q13前停车：显式30 cm短连接的偏侧窄出口未被接受

## 只读现场

用户反馈右下角修复有效，但到 Q13 前，该执行 `{1,28,CUSTOM_TURN,80,-90,false,25,30,TURN_TRANSISTOR_STRAIGHT_CM}` 时停车。附件 `IMG_1111.HEIC` 已转换为 `IMG_1111.jpg` 并查看：车头已朝西，位于进入环岛前的横线/三极管区域。图片只能辅助定位，精确阶段和原因以停车快照为准。

沿用只读诊断授权：OpenOCD CMSIS-DAP 1 MHz → GDB halt → 读 → resume → detach → 终止受管OpenOCD。未复位、未烧录、未写内存、未请求START或操作电机；没有执行固件一致性检查、Flash镜像转储或比较。读了 `follow.route.steps[8]` 和 `[9]` 引用的常量表行以解释参数；本次指针 `0x0800ca18` 位于Flash，并非SRAM，不能将这两行读取称为“完全未读Flash”。

`read-time.elf` 在修改/构建前归档。`read-state.gdb`、`state.txt`、`openocd.log` 为本次读取证据；本地ELF用于解释布局，不构成板上二进制一致性证明。`route-before.c` 为修改前工作树源码。本轮未读取 `turn_exit[2]` 等越界元素。

## 停车原因

| 字段 | 现场值 |
| --- | --- |
| 软件停车 | LINE_STOP_ROUTE / ROUTE_FAILURE_EXIT_RECAPTURE |
| 前一帧阶段 | index8 / ROUTE_EXECUTING / turn_exit_search=true |
| 请求的下一行 | index9，short_link_cm=30，turn_approach_cm=14，-90° |
| 入口与停车航向差 | −1.560421 rad，约−89.4°，IMU有效 |
| 搜索起点 | 39755 ms，d=1094.81421 cm |
| 停车 | 40510 ms，d=1106.69019 cm |
| 搜索年龄 / 行程 | 755 ms / 11.87598 cm，未到1200 ms / 12 cm |
| 停车灰度 | GRAY_VALID / mask0x70 / 单区3路 / position+3 |
| 短连接投影 | forward19.738579 / lateral9.272799 cm |
| 剩余几何空间 | 30−max(7,9.272799)−19.738579=0.988622 cm |
| 停车前目标 / 实速 | 15.5823/16；16.1327/15.9368 cm/s |
| 其他 | navigation_recoveries=0，speed_fault=NONE，无任务计时故障 |

车实际停在前一弯的出口确认中，尚未交接到用户给的索引9。索引8已转到目标附近，正在保持出口航向直行找线。旧搜索门槛要求位置±2，现场40405 ms起持续看到的有效窄线位置为+3，故一直被拒绝，最终触发几何剩余空间小于1 cm停车。不是索引9转向符号错误，也不是其表内14 cm接近段到限。

导航环形缓冲128帧按时间排序为39875–40510 ms。索引8始终EXECUTING，先无线，再宽线/多区，最后连续0x70。40405、40410、40415为连续窄线的前三帧；40415时搜索660 ms / 10.35852 cm，出口航向差仅0.007449 rad（约0.43°），短连接尚余约2.519 cm。完整上游行程不在此窗口，未声称重建整圈。

## 局部修复

`src/route.c::update_turn_exit_search()` 仅对正在跟踪、且下一行明确 `short_link_cm>0` 的短连接，采用新增 `JUNCTION_SHORT_LINK_EXIT_POSITION_LIMIT=3.0f`；普通搜索仍为±2。位置权重±3对应探头观测中心约±1.65 cm，不是车轴真实横偏的独立测量。

每一帧仍须有效、单区、至多3路、采样连续；短连接每帧还须与出口轴航向差≤原0.30 rad。连续3帧才交原 `enter_clear()`；任一帧不合格清零，不借用之前无效航向帧。无线、宽线、多区、位置±5、无下一行、未启用跟踪仍不使用本例外。

1200 ms/12 cm、横向投影≤14 cm、剩余空间检查仍先于第三帧；原来 remaining<1拒绝、恰好1允许的边界不变。搜索行程完整计入30 cm几何，入口轮速门禁和其余保护保留。不修改路径表、全局居中门槛、灰度PID、速度、短连接30 cm或表内14 cm。

交接后仍保持航向，按已累计几何只走剩余约2.52 cm，随后左转；不会重新追加14 cm。这个策略没有主动消除偏侧观测，不是元件或真实线路的语义识别；物理起转位置、偏移和后续入环仍须实车验证。

## 验证及命令

`sh test/run_short_link_exit_capture_tests.sh`：两极性ASan/UBSan共12组PASS，含实际表索引8→9的完整控制器检查点重放、左右镜像、边界、反例和截止优先。现场原始输入先按实际有效线极性归一化，再按两种测试极性编码送入真实多数滤波；编码器计数和IMU来自归档128帧。窗口前的内部投影由停车终值逆积分得到，不声称重建缺失的滤波或整圈历史。检查点从已授权的索引8搜索开始，不代替上游节点授权测试。

真实重放结果：40415 ms第三帧从索引8交给9，remaining2.5190 cm；继续合成等轮程2.5525 cm后起左枢轴，目标0/19.46 cm/s。该接管之后使用合成行程，属于主机验证，不能当成实车已转成功。

`sh test/run_short_link_exit_capture_tests.sh --before`：只替换为归档旧route.c，其他依赖/头文件/表为工作树；6组反例PASS、6组新增正向用例按预期FAIL，返回1。旧实现40415 ms仍index8/search=true/exit_count0。

相邻回归：pose_exit_search16组、bottom_right两极性各2826、pose_node四配置各24302、bar_hold38组PASS。聚合入口已纳入新专项；本轮完整入口跑过新专项及pose_turn_distance/straight等，仍在既有test_hexagon.c:63退出134，不能宣称全套通过。

`pio run` SUCCESS：Flash53776 B / RAM11180 B，增加60 B Flash，没有结构体布局变化。README架构与状态Mermaid的搜索出口条件已同步，未运行渲染器。未烧录、未实车复测、未改外部仿真器。
