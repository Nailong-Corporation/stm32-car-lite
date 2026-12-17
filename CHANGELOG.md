# 变更记录（只写结论与证据）

本文件是 `AGENTS.md` 的历史流水归档：按日期**倒序**，每条只写“发生了什么、结论是什么、边界在哪、证据在哪”。
**当前生效规则只看 `AGENTS.md` 与源码**；本文件中的旧数值、旧状态机和已撤销实验一律不代表现在。
完整日志/原始 dump 在 git 历史里，已按 2026-11-13 的归档规则移出工作树（见文末“归档规则”）。

---

## 2026-12-16

- 八字冲出回程线。只读 DAP 后恢复并断开，读取时 ELF SHA-256 `c96093560e9449b85c1dee032ff16c7683a835ee6af32c988d208158473be789`，64 KiB Flash SHA-256 `66b0247eb25fad7d1af844c3122c82d0c55eceeaf8c6ea79220d44aa596cfd6e`，与读取时 BIN 补 FF 一致。末弧触发段距 10.85 cm，投影 145.46 cm，提前量 5.53 cm。第 31 步扫描掩码为零，最后估算横偏 −8.26 cm，现场反馈在外侧。第 32 步全丢线锁停，IMU 未降级，灰度总线故障计数零。
- A/B 共用持续空白后向内搜线，已扫回并有重叠证据时延长回正距离。保留盲行和冲刺停车边界。smoke、eight_exit 通过，常规八方案 1080/1080，屏蔽 S9 且两停车开关关闭的 A349、B349 各 216/216，含仿真假设外偏 12、15、18 cm。A349 构建 Flash 65040 B。未烧录、未实车复跑。

- A/B 八方案三角形同步调首弧切点、半径和差速斜坡，启扇另调航向增益与弧间距离，关扇增强跨 U 短计距补偿。目标轴速关扇 70→71、启扇 83→90 cm/s，负压设置不变。屏蔽 S9 时，入口仅 S8 亮需连续 3 帧以上且走满 1 cm。此前 A 四方案中线宽 2 cm、起偏 +1 cm、偏航 +0.03 rad 的四例均恢复通过。
- A138 两种滚动模型等 26 组，首弧至第 6 步最长耗时关扇 2236→2194 ms、启扇 1940→1742 ms。切线、斜线、出口峰值偏差（cm）关扇 2.60/3.98/1.85→2.52/3.60/1.88，启扇 3.68/3.88/2.31→2.86/2.95/2.20。A138/B138 开关扇摩擦联仿三角形各 132 组通过，更新关扇轨迹图。
- 主机聚合回归通过，新增 S8 用例另跑 smoke/eight_exit 通过。全圈 full 默认及屏蔽 S9、关闭两个停车开关各 2160/2160。A349、B349 交叉构建启扇 64936 B、关扇 63396 B。未烧录、未实车验证。

- 启扇八字第 29～31 步取消 B 专用分支。两侧共用陀螺阻尼、差速斜坡和回程捕线，按末弧转向镜像内侧搜线、探头投影与边缘选侧。屏蔽 S9 后 A349 的 18 个专项工况交接时实际航向超出仿真上限 0.14 rad，仅在屏蔽 S9 时将两侧交接门槛从 0.12 收紧到 0.10 rad，轴速仍为 150 cm/s。
- 屏蔽 S9 并关闭两个停车开关，主机保留诊断，八字专项 A/B 八方案 1080/1080。额外常规全圈 1076/1080，A 四方案各有一例在第 3 步失败，原版 A349 也复现（线宽 2 cm、起步偏移 +1 cm、偏航 +0.03 rad）。未改三角形。主机聚合回归通过，A349 交叉构建 Flash 64900 B，未烧录、未实车验证。

- B 赛道启扇八字出口保留起弯投影和 150 cm/s 轴速，回程捕线增益从 0.075 调至 0.085 rad/权重。B468 屏蔽 S9、两个停车开关均关闭的八字专项 135/135，最大交接横偏由 2.28 cm 降至 2.07 cm，常规全圈 135/135。
- 末圈第 32 步独立确认全丢线，至少 3 帧且行进 5 cm 后锁停。已捕线且丢线开始时已过门禁才报完赛，否则报失线。主机聚合回归、停车开关矩阵 12/12 和 PlatformIO 构建通过，Flash 64776 B。视频用于定位偏移，未烧录或复跑实车。

- B468 启扇前段停车。只读 DAP 后恢复运行并断开。读取时 ELF SHA-256 `4c8b6595c1fd2b6904d5205d3817cebc554add0d479941a4358f6a40992b00a2`，整片 Flash SHA-256 `41a5a8e2e3be7d541021cec9e706507b4a3245d95d4cef41d570915c0f271d17`，与读取时 BIN 补 FF 后一致。第 5 步三角形出口触发 `ROUTE_FAILURE_EXIT_LOST`。读取时俯仰已锁存，IMU 未降级，灰度总线故障计数零。第 5 步离弧后的 30 cm 与 2 s 捕线期限现统一受开关控制，关闭时等待白线后才重建第 6 步里程原点。
- 全面核对停车调用，PlatformIO 关闭 `AUTO_STOP_ENABLED`。丢线和捕线超限继续控制，路径失败、自动完赛和非法输入等由首个被跳过的停车原因触发低速接管，诊断见 `bypassed_stop_reason`。时序、俯仰和反向反馈不触发运行期非堵转自动停车。堵转、人工 STOP、不可运行的初始化错误和硬件故障停转保留。B468 启扇、S9 屏蔽且总开关关闭时成功通过八字专项 135/135 与常规全圈 135/135，仿真以完赛状态验收。PlatformIO BIN 65032 B。未烧录或实车复跑。

- B468 启扇再次以第 31 步 `ROUTE_FAILURE_EXIT_LOST` 停车。只读 DAP 后恢复运行并断开。读取时 ELF SHA-256 `f872f906d69373795df2deb017b3204015394e12db3a61a9993c55f933d6c870`，整片 Flash SHA-256 `02ca63f31dfbe4de05c0e6f05b32857dfd0ecf13fc0eec905c3321d4fd0af119`，与读取时 BIN 补 FF 后相同。回程捕线掩码合并为 `0x01FF`，末次连续窄线偏位 −3.733，与读到的停机时刻相差约 52 ms。该故障来自八字出口状态机，与普通 `LINE_STOP_LOST` 开关原先独立。
- `LOST_LINE_STOP_ENABLED=0` 时，B 启扇八字出口保持 150 cm/s 目标继续捕线，56 cm 或 1500 ms 超限后交棒第 32 步继续按出口航向捕线，保留原回程计距和提速前的对准要求。开启该开关时保留旧出口失线停车。B468 关丢线停车且屏蔽 S9 时，32 cm、56 cm 和 1500 ms 分支测试通过，八字专项及全圈各 135/135。开丢线停车时八字专项 540/540、常规全圈 2160/2160。PlatformIO BIN 65256 B。未烧录或实车复跑。

- PlatformIO 固件关闭 `LINE_STOP_LOST`，路径与纯巡线共用丢线停车开关。路径阶段故障、灰度总线故障及硬件保护独立生效。 主机聚合回归与丢线开关矩阵 6/6 通过。交叉构建通过，Flash 64984 B。未烧录或实测。

- B468 启扇扫到回程白线后停车。只读 DAP 后恢复运行并断开。读取时 ELF SHA-256 `480163fea9adaf3db433713d628da9d444dd870b8eb6ed5a5a601083e3bf70a7`，整片 Flash SHA-256 `c3032f055de3f77c5b1d9e6b6a53b44eae38c6a79b435da27c851e18f6b05efc`，与 65308 B BIN 补 FF 后相同。第 31 步离弧约 216 ms 时因 `ROUTE_FAILURE_EXIT_LOST` 停车，未进入第 32 步。回程捕线期间合并掩码为 `0x001F`（S0～S4），最后一次惯导横偏 −4.816 cm，读时已锁存俯仰保护。合并掩码无法还原逐帧灰度。
- 启扇 B 保持 150 cm/s。离弧 20 cm 后，在回程轴附近允许左侧边缘窄线的内侧投影放宽至 16 cm。连续两帧窄线重叠后短暂丢帧仍按最近偏位纠偏，续接最多 8 cm 或 80 ms。56 cm、1500 ms 总边界及连续 3 帧居中交棒保持。以现场掩码和估计横偏合成帧，覆盖单帧不续接、32 cm 后短丢帧再回中和超过续接限仍停车。八字专项 540/540 和常规全圈 2160/2160 通过，B468 屏蔽 S9 时各 135/135。B468 开关扇交叉构建通过，BIN 分别为 65476、64024 B。未烧录或实车复跑。

- B468 启扇再次只读 DAP，已恢复运行并断开。读取时 ELF SHA-256 `d7278b052028224e95a94d3d1e1264a91467cdfa20b4e176fcd93fc45b883802`，整片 Flash SHA-256 `88d3662a1b220c52a856f855cf8740195e059afb71d67eba601e04737d81b2ea`，与读取时 65200 B BIN 补 FF 后相同。视频 `VID_20261217_112633.mp4` 约 1.00 s 探头仍在长直线外侧，约 1.25 s 接近探头端部。末弧在 13.739 cm 触发，投影 144.444 cm。回正约 214 ms 后第 31 步以 `ROUTE_FAILURE_EXIT_LOST` 停车，未交给冲刺。最后估计轮轴在回程轴内侧 1.354 cm，与视频所见方向相反。IMU 未降级，灰度总线故障计数零。两种证据没有同步时钟。
- 启扇 B 保持 150 cm/s。末弧到角即向内侧偏置 6 cm 搜线，离弧 6 cm 后在入口法向上验证探头实际所见窄线位置，并保留 12 cm、3 帧居中与航向门禁才可冲刺。回程捕线掩码按位或保留至下次 START。合成 B468 屏蔽 S9 专项扩展到回程线偏移 −9 cm，旧版 108/135，新版 135/135，最大交接横偏 2.28 cm。四种 B 表专项 540/540、八方案常规全圈 2160/2160。B468 开关扇交叉构建通过，BIN 分别为 65308、64024 B。未烧录或实车复跑。

- B468 启扇复跑仍在八字出口失线。视频 `VID_20261217_111535.mp4` 约 1.75 s 扫过短接线，2.25 s 车身沿回程方向、探头全排位于长线外侧。只读 DAP 后恢复运行并断开。读取时 ELF SHA-256 `478eaae048f57dff46607727995b2c78524cd5b2ded9553d63a93fb3a2ef7bd9`，整片 Flash SHA-256 `2a8ce8d374057a0edfe0fed2e6db796efed956893bc10efa6956358d930b490e`，与读取时 BIN 补 FF 后相同。第 31 步在 14.233 cm 触发，投影 145.231 cm、提前量 5.558 cm。离弧 12.018 cm 即交棒，第 32 步段距 65.654 cm 时停机，未捕到可靠回程白线。IMU 未降级，灰度总线故障计数为零。视频与 DAP 无同步时钟。
- 启扇 B 八字仍以 150 cm/s 为轴速目标。末弧后用回程轴的横偏纠正平行偏走，探头进入回程窗口后用窄线纠偏，连续 3 帧居中且航向达标才交给冲刺。无线边界 32 cm，有线收敛边界 56 cm，总时限 1500 ms。保留末弧起转门槛与硬保护。八字专项 432/432、常规全圈 2160/2160 通过。B468 启扇屏蔽 S9 时专项 108/108、常规 135/135 通过，专项交接最大横偏 3.28 cm。B468 开关扇交叉构建通过，BIN 分别为 65200、64020 B。未烧录或实车复测。

- B468 启扇中途停车后只读 DAP，已恢复运行并断开。读取时 ELF SHA-256 `65b54872c156e7a8d88e0f4788513308ea407f5cd874611825ae0460e05245d7`。整片 Flash SHA-256 `3541b1308f034c980cdcf6004c4a4b5e932a5155287cde8a25141eaa9beeb4f3`，与读取时固件补 FF 后逐字节相同。路径在 13606 ms 停于第 5 步 `ROUTE_FAILURE_EXIT_LOST`；IMU 未降级，灰度总线故障计数 0。读取时还锁存了俯仰保护。该构建关闭黑匣子，停车触发帧掩码未保存。只读记录暂存于 `/tmp/car-stop.TTS709`。
- B468 启扇且屏蔽 S9 的仿真复现两次第 5 步超限。白线落在 S8/S9 时旧判据拒绝剩下的 S8。第 5 步现可连续确认 S8 或 S10 单路窄线，保留 18 cm、0.12 rad、3 帧门槛与 30 cm / 2 s 上限。两组恢复，全圈专项由 25/27 到 27/27，同配置常规全圈 135/135，标准八方案开关扇 2160/2160。主机聚合回归及 B468 启扇交叉构建通过，BIN 64772 B。未烧录或实车复测。

- B468 启扇八字出界后只读 DAP，已恢复运行并断开。读取时 ELF SHA-256 `67398908ea9171f91675e7759104d80851ecd9cc4893d6ecc881ef59fd4182dc`，整片 Flash SHA-256 `9eedf6a1c8ae587017e7af2aff09ef7fd5d21ba2001e681b80a5024caf5ce2f6`，与改前 BIN 补 FF 后逐字节一致。第 31 步 14.315 cm 触发末弧，入口法向投影 143.964 cm，上一弧外扩补偿达到 7 cm 上限。第 32 步段距 64.559 cm 时失线停车，IMU 未降级，无灰度总线故障。停车快照无法还原实际横向轨迹。
- B 启扇八字三弧维持 150 cm/s，增大陀螺角速度误差反馈与两轮半差变化率，延后弧尾收差速。保留投影、里程触发和回正交棒门槛。八字合成偏航滞后工况由 0/108 提至 108/108，交接最大横偏 1.62 cm。B468 启扇加 S9 屏蔽时，抵达八字的 25/25 全通过，另 2 组在改前和改后均停于第 5 步三角形捕线。常规开关扇全圈 2160/2160 通过。B468 开关扇交叉构建通过，BIN 分别为 64724、63956 B。未烧录或实车复测。

- 复现 B468 启扇固件超出 64 KiB Flash 124 B。当前 PlatformIO 构建关闭黑匣子记录，直道 1200 µs、转弯 1300 µs。`pio run` 通过，BIN 64668 B，剩余 868 B。主机聚合回归、关闭黑匣子的 B468 路径回归和 S9 屏蔽专项分别通过。B468 路径夹具依赖完整 16 路掩码，启用 S9 屏蔽时仍有旧掩码断言。未烧录或实车验证。

- 比赛路径启扇时，直道巡航油门调为 20%（1200 µs），转弯与临近角点调为 30%（1300 µs）。同步 ESC 脉宽断言与说明。主机聚合回归与默认关扇交叉构建通过，未烧录或实车验证。

- 检查低油门近满转现象。主机聚合回归通过，ESC HAL 回归核对单向 400/50 Hz 的低油门和比赛路径脉宽。README 补充电调输入端测量方法及纯巡线油门来源。默认关扇交叉构建通过，启扇且开黑匣子超出 Flash 128 B，启扇关闭黑匣子构建通过。未操作实车，电调端波形、设置和实际转速待测。

- 16 路逻辑 S9 硬件失效，当前 PlatformIO 构建启用 `GRAY_IGNORE_S9=1`。原始读数保留供诊断，S9 从有效掩码、亮路数和质心剔除。仅 S8、S10 同时亮时跨坏路判断连续，其余 15 路全亮仍按横线处理。默认关扇 A248 固件构建通过（BIN 64956 B），主机聚合回归与 S9 专项通过。启扇且开启黑匣子超出 64 KiB，启扇关闭黑匣子构建通过（BIN 64672 B）。未烧录或实车验证。

- 18:12 只读 DAP 后恢复运行并断开。读取时 ELF SHA256 `e2c237f908bb7a42599a4141ad3ec40f8d5df856b801eda5ce099018b38167a6`，整片 Flash SHA256 `2fb17c78e9dd61490e7e816b8ceadab3fd2dc19b2b3bffa2e11efdd839887adf`，与改前 A349 关扇 BIN 补 FF 后一致。三弯确认段距 31.245、65.819、117.280 cm。末弯 109～111 cm 合并掩码 0xFDC0，112 cm 起无线，交棒 90.59° 时仍无线。[28] 段距 40.909 cm 时 LINE_STOP_LOST，未到 U0 窗口。
- 仅在末弯 [110,113) cm 增加中心两路和同侧外六路强横臂确认，亮线至多 10 路，要求 4 帧及 0.15 cm，保留原 117 cm 无线与 126 cm 最终兜底。按每帧 0.15 cm 合成回放，确认由 117.15 提前至 110.55 cm。复用圆弧半角正切和入弧提前量计算，公式不变。
- last_arm 假设段距 104 cm 时距角点 23 cm。旧版去掉提前确认时限后全圈验收 1456/2160，新版含时限 2160/2160，九组共 25056 圈通过。A 四方案关扇及 A349 启扇交叉构建通过。A349 关扇 64552 字节，启扇 65260 字节。临时记录在 `/tmp/u0latest`，未烧录或实车复验。

- A349 关扇首个虚线弯。DAP 只读后恢复运行，读取时 ELF SHA256 `44d75e54a5d52f7bd0608d4e5124c2b82bf3e880b6d2ebbf0e8bb1c478a11c05`。原本地 A138 BIN 与板上路径表差 12 字节，修改前重建 A349 后补 FF 与整片 64 KiB Flash 一致（SHA256 `d0264b5b77696c333752bb9dac2265d0671281567148235385c6af52352ff571`）。[25] 31～33 cm 分厘米合并掩码 0x01FF，旧门禁 40 cm，实际 61.79 cm 无线兜底，交棒转角 1.571 rad。记录不能还原逐帧状态或绝对位置。
- 合并 [24..32] 共用路径，保留 A/B 镜像。首弯提前减速，已建立原点时 30～40 cm 要求近期单区中心来线及连续横臂 4 帧、0.15 cm，40 cm 后沿用原确认与里程兜底。合成回放 A349 确认 61.76 → 31.52 cm，三份 A138 保持 40.16、40.16、41.28 cm。
- 主机聚合回归通过，七组仿真 22896 圈通过，提前到口组由 0/2160 到 2160/2160，full 最大出口偏差 1.93 → 1.99 cm。A 四方案关扇及 A349 启扇交叉构建通过，启扇仅余 36 B。临时记录在 `/tmp/grid349fix`，未烧录，未实车复验。

- 17:48 只读 DAP，已恢复运行并断开。读取时 ELF SHA256 `59822fbe1ea641a046d02dc8a0c9b412f4f22bae6742522a010ffef94dae52a3`，整片 Flash SHA256 `dcecc87f37ccf6f2340691e602133501b8f1cbdfec787d6b37810dc94ce6e8bf`，与当时关扇 BIN 补 FF 后逐字节一致。第 26 步 FOLLOW 段距 41.887 cm 时 LINE_STOP_LOST，灰度有效 0x0CF8、选区 0x00F8，宽 5 路。距上次可靠观测 350 ms、离口 30.041 cm，IMU 未降级，无总线、速度或控制超时故障。
- 第 25～27 步已建立惯导原点且位姿有效时，取消普通灰度失线时距停车。仍检查路径窗口、硬件故障及实测速度。第 26 步守线控制增加有效的 5～6 路连续带，要求触及中心且质心在守线侧。节点证据不变。按分厘米 OR 掩码合成采样并延续末帧，旧版 42.09 cm 误停，新版 A/B 开关扇四组至 59.96 cm 仍可跟线。超过 30 cm、2 s 的空白不再触发普通失线停车，注入总线故障仍能故障停机。
- 复用启动斜坡计算，ARM GCC 仅对 line_follow.c 调整体积优化。开关扇构建、异常向量检查和 20736 圈闭环通过。常规最大出口横偏 1.93 cm，drift 由 2.88 增至 2.99 cm。关扇 BIN 64796 字节，启扇 65500 字节。尚未烧录，实车效果和新编译选项下的周期耗时待测。

- 17:42 虚线第三弯冲过。只读 DAP 后已恢复运行并断开。读取时 ELF SHA256 `5af44f48d0ace2c7f81ef2af6f895b5b67a6381f6a4ff0666f2a318b9718e35d`，整片 Flash SHA256 `fc1dd9df5474a155d992a525dce24f41dd979b0adc5a0ca66b76b199de815745`，与当时 64824 字节关扇 BIN 补 FF 后逐字节相同。A138 第 25～27 步分别在 40.45、66.29、126.24 cm 确认。第 27 步 110～113 cm 掩码依次为 6D80/FD80/FDC0/FD80，114 cm 起至确认全空，交接转角 90.89°，第 28 步未确认前失线停车。IMU 未降级，灰度总线故障计数 0。
- 第 27 步持续无线时，在原 117 cm 门槛后使用已建立的离口里程和航向确认。保留有线情况下的 126 cm 最终兜底，前两弯和八字参数不变。按每帧 0.16 cm 合成回放，A/B 开关扇从 126.16 提前至 117.20 cm。last_gap 按时确认及全圈验收由 2142/2160 提至 2160/2160，含其余六组共 20736 圈通过。路径表速度和转角由有限区间比较拒绝非法值，新增 NaN 和正负无穷测试。关扇 BIN 64824 字节，启扇 65524 字节，中断入口独立。未烧录或实车复测。

- 17:31 只读 DAP，已恢复运行并断开。读取时 ELF SHA256 `d18d60e51e00e0ffe0d8baeee954db467c94d5db5503f4afac8dfa3963513326`，整片 Flash SHA256 `944dccee3b75284a7b3bd05e7eca098a118fc28739fd20038ba06ee391252501`，与当时关扇 BIN 补 FF 后逐字节相同。视频 `VID_20261217_092842.mp4` 约 3.05 s 探头接近斜亮带，4.42 s 车仍在 X 左侧，6.15 s 已越过长直线。A138 第 28 步在 47.352 cm 确认，执行入口记录 0xFD07，原始航向与锁定轴相差 15.8°。第 31 步在 22.920 cm 由投影 147.805 cm 触发，提前量 4.818 cm，第 32 步失线停车。IMU 未降级。视频与 DAP 无同步时钟，亮带成因、绝对横偏均未标定。
- 保留三弯和入口减速包络。16 路 U0 在 57 cm 前不累积候选。关扇末弧投影达到 140 cm 后，上限改用 4.5 倍提前量修正，最低上限 14.3 cm。按两次记录沿理想切向回推，本次 22.92 → 14.32 cm，上次 32.60 → 23.84 cm。两次都只回放末段，入口修正后的真实轨迹待实车验证。未烧录。
- 以 2～3 cm 假设宽度注入入口干扰，旧版 0/2160 通过，修复后 2160/2160 通过。glare/full/field/drift/early/blind 合计 18576 圈通过，常规和历史现场模型最大出口横偏分别为 1.93 和 1.88 cm，drift 由 1.99 增至 2.88 cm。启动校验和路径初始化单独使用 ARM GCC 的 Os，控制周期编译选项不变。关扇 BIN 64824 字节，启扇 65524 字节，均构建通过，中断入口独立。

- 17:12 九宫格后左偏，只读 DAP 后已恢复运行。读取时 ELF SHA256 `08a6b84ec3ea3a3f6979ab3fc491a2cca01604c851c53a5a81b6c503b9b41332`，板上整片 Flash SHA256 `436ca0eb34d45bb51bc803488460e3edf44ba82766db38e02289fbdf9385b82e`，与读取时 64720 字节 BIN 补 FF 至 64 KiB 逐字节一致。A138 关扇，IMU 未降级，灰度总线无报错。[28] 入口确认掩码 0x0580，采用航向与当帧相差 3.08°，[31] 直行 32.60 cm 后起弯，[32] 失线停车。记录缺少外部位置真值，无法单独确定绝对左偏量或 S9 硬件故障。
- [25..27] 用间距至少 30 cm 的可靠线点校正航向，[28] 按实测线点定位并区分单路缺口与斜分叉。中心单路修正不延长失线预算。八字授权后至回正仍全程惯导。关扇末弧直行上限按前弧外扩量缩短，按本次 5.083 cm 回放约为 24.56 cm，启扇不加该补偿。系数依据单次现场记录，尚未烧录或实车复测。
- 主机聚合、A/B 镜像回放、开关扇交叉构建通过。关扇 BIN 64764 字节，启扇 65528 字节，仅余 8 字节。闭环 drift/full/field/early/blind 共 16416 圈通过，左偏叠加缺路从 1910/2808 提至 2808/2808。常规最大出口横偏 3.06 → 1.93 cm，交叉点最大偏差 8.76 → 9.08 cm，旧 DAP 拟合模型最大出口横偏 1.39 → 1.88 cm。闭环均由投影起弯，直行上限另由 DAP 数据回放覆盖。

- **八字全段惯导**。16 路位姿模式从 [28] 入口授权持续接管至 [31] 回正后 12 cm 且航向达标。重算入环枢轴、两环半径、跨 X 距离和 R30 末弧，末弧用入口法向投影与上一弧外扩补偿。全段对照车逐帧替换灰度，验证状态、轮速目标和 PWM。见[轨迹与复现](README.md#八字入口至回程直线)。
- [现场模型](test/calibrate_finals_field.py)核对下条 DAP 同次 RAM 共 32 帧。旧版关扇实测轮速驱动的弧尾、枢轴留出段转角 RMSE 分别从 0.08737、0.21353 降到 0.00704、0.01737 rad。读取时 ELF 与板载二进制不一致。没有独立圈、侧滑位置和启扇标定。外部网页未改。
- `sh test/run_host_tests.sh` 通过。`sh test/run_finals_lap_tests.sh full early blind field` 通过 13,608 圈，交接横偏最大 3.40 cm，关扇现场模型 648 圈最大 1.39 cm。示例 A138 历史模型输入下距 X 最近 4.81 cm，交接偏差 0.38 cm、0.81°。[轨迹图](docs/eight-ins.svg)由复跑输出重建并逐字节核对。默认与启扇构建通过，BIN 64,720 / 65,488 字节，SysTick、HardFault 均独立于 Default_Handler。未烧录或实车验证本版。

- 虚线首弯借道与八字出口失线。DAP 只读，暂停后读出并恢复运行、断开。读取时 ELF SHA-256 `e3577f9a3dbcf2e8141e9d59388b767b98c0fe60d295776f0003f4ac59165336`。板上 64 KiB Flash `2155bad617036b360ca0dbef5e164b5a46a5244869dbcb53e4eba1af3cb21bd4`，20 KiB RAM `c44188f25d6321a447c1a1f0f7107e41155af3a4d459d86b877b157d0216a318`。镜像不匹配。RAM 路径表指针指向 Flash 0x0800F9D4，33 行与读取时 A·138 关扇表仅第 25 步弯速不同。按该布局交叉核对，推定第 25 步 40～42 cm 的分厘米掩码为 `01FF/01FF/00FF`，59.30 cm 才确认。第 26、27 步确认于 66.15、126.25 cm。第 31 步段距 42.02 cm、投影 161.92 cm、掩码为零，回正离口无线，第 32 步失线停车。按厘米取或的掩码不能还原逐帧轨迹。
- [路径与控制](src/route.c)将第 25 步强横臂窗口起点改为 40 cm，关扇弯速降至 73 cm/s。第 26 步对正后失线仍按守线侧可靠偏差回线。第 27 步灰度起点 117 cm、惯导兜底 126 cm。[八字出口](src/line_follow.c)第 31 步只用入口轴投影或段距，根据仍有前冲的反馈，两项距离再缩短 1 cm，关扇投影 157、启扇 160 cm，最迟段距 41 cm。短横线不能触发、接管离口或恢复行驶。第 32 步重新确认灰度。共用限幅、启动斜坡和轮速函数，并调整 GCC 优化标志以适配 64 KiB。
- [镜像回放](test/test_finals_routes.c)用分厘米观测合成首弯横臂，40.2 cm 确认并等待轮速达标。按第 31 步末端投影和 60° 斜边合成关扇回程，36.48 cm 触发，五种灰度输入结果一致。实车未烧录、复位或发车，是否避免借道、回正横偏和控制耗时待实测。Mermaid 未渲染。
- 缩距前默认主机回归通过。缩距后[决赛八方案](test/test_finals_routes.c)及[全圈对照仿真](test/test_finals_lap.c) 12,960 圈通过，第 32 步交接最大模拟横偏从 4.33 增至 5.46 cm。默认及启扇构建 Flash 64272 / 65040 B，RAM 10256 B，SysTick 和 HardFault 均独立于 Default。默认 BIN SHA-256 `9c547fbd68490667a8f0f9fbe524d8de68116bd70d3b5cba2eaf382b142ddf72`。

- 跨 U 后偏离。DAP 只读，读取时 ELF SHA-256 `1700aa4ecdbc6ef299a7749676fc88f97bd35aa40e0b68c5b06467b8b66bf24f` 与板上镜像不匹配。64 KiB Flash SHA-256 `dfe4acab548b02648e7ba9627eedf82f2c224159b403c0eae5a8998cc3ecc0c0`，20 KiB RAM SHA-256 `30f5d1937d8a968949d544450001e41adbdd1fea0e7ce6100c8ff3849de2720a`。按 Flash 地址引用、路径表和 RAM 连续帧交叉核对，推定首停为第 5 步 `ROUTE_FAILURE_EXIT_LOST`（9583 ms、435.17 cm、出口 30.06 cm），末 64 帧无线，后读到俯仰锁存。无法据此确定首次偏离点。
- [首弧前直线](src/route.c)在 X ±10 cm 外按单区窄线修正当帧航向，[转向控制](src/line_follow.c)提高该段航向增益，保持弧向、速度门禁与出口保护。关扇仿真遮线时发现制动里程短计，加入最多 3 cm 的 X 预计点补偿。修订启扇弧间距离文档为源码的 21.5 cm。
- [回放](test/test_finals_routes.c)和[闭环仿真](test/test_triangle_sim.c)覆盖两侧窄线、X 屏蔽、异常帧和横移。关扇 A·138 接管后右移 4.5 cm，出口偏差 4.61 → 0.91 cm，左移后 0.46 cm。默认主机回归通过，补偿后重跑八方案决赛套件通过。[摩擦联仿](test/run_triangle_friction.mjs)关扇方案 5 在工作区头文件变动期间一次超限，固定副本复测通过，八方案关扇及启扇三角形各 1056 组通过。默认和启扇构建 BIN 分别 64516、65292 B，RAM 9500 B，两个中断地址独立。Mermaid 未渲染。未烧录、复位、写目标内存或发车，纠偏和控制耗时待实测。

- 九宫格首格转弯后漏第二格。DAP 枚举后返回 `0xEE`，用户确认已断电或复位，本次无停车记录。尝试读取时 ELF SHA-256 `87f83689ddd7b30332fa48b449e39df346b5c0d052e21a1515da49ae2b6ae6e1`。未烧录、复位、写目标内存或发车。
- [路径状态机](src/route.c)统一从入口到格内各弯的到角与离口交接，按下一行段距和目标侧接收单侧强分支或双侧横线。第 7～23 步确认航向与前一目标出口轴相差不超过 0.25 rad 时，沿用该轴防止连续叠加航偏。保留实测到角、后续帧、位移、轮速与双格直穿门禁，未改速度。[黑匣子](include/line_follow.h)保留至第 23 步，[读取脚本](tools/read-turn-state.gdb)移除已失效字段，离线核对 18 条格内记录的读取表达式。
- [交棒回放](test/test_finals_routes.c)覆盖相邻各弯、反侧、断帧、裂口、越限和双格直穿。[闭环仿真](test/test_triangle_sim.c)八方案按格点位置、起转时机、交棒记录与出格朝向检查，关扇和启扇各 290 组通过。A·138 只对第 7 步施加 0.40 偏航增益和入弧位移 ×1.30 时，[第 8 步起转](docs/grid-second-cross.svg)从越过目标 23.0 cm 变为距目标 16.6 cm，新版到达第 24 步。
- 另在 A 侧四套走法各跑 675 组关扇合成压力仿真。从第 7 步起偏航增益 0.40/0.50/0.60/0.748/1.00、滞后 0～40 ms、弧内轴位移为编码器积分的 1/1.15/1.30 倍，三种线宽和横偏。整格通过数 1578 → 1952，第 8 步失败数 66 → 23。仍有 748 组未通过，含 468 的双格直穿，模型未实车拟合。
- 合并工作区已有的跨 U 捕线改动后，复用灰度分型、来线记忆等判断控制 Flash。主机聚合回归及默认、纯巡线、启扇 A/B·138 和 A/B·468 六种构建通过，中断地址独立。默认镜像 64628 B，RAM 9028 B，SHA-256 `3cc5db85fd046b7d9f5e0adf92df232f689331f51073891ed1fba42f69972160`。启扇版 65508 B，余量 28 B。README Mermaid 已同步未渲染，实车效果与控制耗时待测。

- 只读 DAP 首停快照在 20291 ms 记录第 3 步 `LINE_STOP_ROUTE / ROUTE_FAILURE_WINDOW`。入口 91.35 cm，19641～19741 ms 的 6 个采样点均为 `0x0D00`，旧逻辑直到 196.75 cm 才捕线。第 3 步确认时已到 247.34 cm，超过预计 X 235.75 cm。读取时实时状态为 `LINE_STOP_TILT`。读时 ELF SHA-256 `62bcf8ccdca2e4154f5dcf2bedffac9cc343e073a7de6401169de9864d1f2afa`，已恢复运行并断开，未比对整片 Flash。
- [跨 U 离口](src/route.c)在满足空白帧与距离条件后接受连续 3 帧相同的中心 3/4 窄带，保留三角形独立授权、轮速和越界检查。[回放](test/test_finals_routes.c)使用现场掩码和合成帧，旧版未按时交棒，新版 8 方案通过。未烧录或实车复跑。

- 九宫格入口后绕过首格。只读 DAP 在 A·138 关扇版读到第 6 步段距 85.28 cm 确认，9806 ms 到角 45.04° 时掩码 `0xFDFF`，9838 ms 交棒时掩码 `0x0000`。第 7 步段距 39.06 cm 才以 `0xFC00` 确认，最终 15186 ms 在第 14 步失线。读时 ELF SHA-256 `c409ab2031fa123844b1d15192cd8cf82662904ac0b2342f3cdc6c2840e4cf49`，读回前 64480 B 与该 ELF 对应镜像一致，短暂挂起复读 140 B 停车快照一致，已恢复运行并断开。未取得两帧间的全部观测。
- [路径规划](src/route.c)允许在 45° 到角帧及离口期将符合首格门禁的双侧强横线立即交给下一行作候选。保留后续多帧、位移和轮速门禁。[巡线控制](src/line_follow.c)限制入口预测最多抵扣 85% 余角，保留直接交棒的到角和离口记录。合并出弯对准检查以控制 Flash。巡航及弯速未改。
- [现场掩码与合成位姿回放](test/test_finals_routes.c)旧版漏掉首帧，新版通过。[闭环测试](test/test_triangle_sim.c)覆盖 8 方案，每套 37 组入口仿真，关扇和启扇各 296 组通过。额外常规网格仿真 432/432 到第 24 步。[前冲示例](docs/grid-first-cross.svg)展示单组结果。关扇 A·138 压力测试将入弧轴位移设为轮速积分的 1.1～1.4 倍，偏航增益 0.3～1.1、滞后 0～40 ms、尖端遮挡 0/3.1 cm。首格前起转并经过格点 15 cm 内到第 8 步由 200/360 提高到 293/360。旧版到角时至少 10 路亮的 71 组由 0 提高到 68，另 3 组为 1.4 倍位移下识别后未完成转弯。模型未经实车标定。
- 主机聚合回归、默认和纯巡线、启扇 A/B·138 与 A/B·468 交叉构建通过，六种构建的 SysTick 和 HardFault 均独立于 Default_Handler。默认镜像 64616 B，RAM 8196 B，SHA-256 `b547b09b54cafdcfecbb6966da4c0ad85e6f2853c1e1fa03312fa8024140ba0e`。启扇版 65496 B，仅余 40 B。README Mermaid 已同步未渲染。未烧录、复位、写目标内存或发车，实际效果和控制周期耗时待实车验证。

- 九宫格入口两次只读 DAP，均已恢复运行、断开。第一次读取时 ELF SHA-256 `45faf387d900833f0d0e3f8f2615c98cb5ba73185afdd653680e7e9c9909f930`，镜像前 64592 B 一致，A·138 在第 18 步失线。第二次读取时本地 ELF `5ae2d216f089bdc48f6ad93d39b4f7fea959d6efb15d9b27581b2c3030c42f06` 与板上不同。按 35 ms 中间版重建 ELF `b730f2b2df8b3bba6e9c0f59429a3a902e47fdcc8182447d13ab1d979a32bcb4`，导出镜像与读回前 64528 B 逐字节一致，复核停止快照。17608 ms 第 17 步离口转角 −91.8°，掩码 `0x0007`，轮速目标 0/55、实测 −5.34/29.54 cm/s，左轮 `SPEED_FAULT_REVERSE`。两次都未保留第 6 步现场帧，不能倒推出入口是否漏检。
- [路口识别](src/route.c)增加第 6 步 Y 形尖端漏采后双臂确认，探头到位、近期来线、连续帧、位移及实测轮速仍必需。分离双臂确认时角点前距补偿 2.5 cm，入口圆弧实测转足 45°。相对板上中间版，[差速控制](src/line_follow.c)将角速度前瞻从 35 ms 调至 50 ms，并在九宫格圆弧离口窄线纠偏时给内轮保留至少 30% 外轮目标。路径速度和反向保护不变。合并轮速混合、对准及来线判断以控制 Flash。[DAP 脚本](tools/read-turn-state.gdb)打印独立保存的第 6、7 步确认掩码、段距、离口和交棒转角。
- [门禁与离口回放](test/test_finals_routes.c)覆盖双臂误报、超速等待、左右边线及反向故障。[闭环仿真](test/test_triangle_sim.c)八方案关扇与启扇各 288 组入口通过。额外 A·138 关扇测试用 0～30 ms 一阶滞后、尖端遮挡 0/3.1 cm、初始航偏 0/±0.035 rad、三种线宽和横偏及两种偏航增益，按正确首格进入第 8 步由中间版 429/432 提高到 432/432。首格起转平均绝对航向误差 6.40° → 3.28°，30 ms 组仍有 54/108 超过 0.16 rad。合成模型未拟合实车。
- 默认主机回归、默认与纯巡线构建、启扇 A/B·138 和 A/B·468 构建通过，六种中断地址均独立。默认镜像 64480 B（SHA-256 `f155c6ad3e503338048aa336c3eb11bafb128226f8edbd53f7b40593a94c81be`），RAM 8196 B，启扇最大镜像 65360 B。README Mermaid 已同步，未渲染。未烧录、复位、写目标内存或发车，未验证实车效果和新版本控制耗时。

- 第二段直线持续偏向虚线侧。DAP 在 36686 ms 记录第 26 步段距 75.25 cm、`LINE_STOP_LOST`，未确认第二弯，最后可靠位置 −6.53，末 64 帧在 12.81 cm 内从 `0xC000` 变到 `0x7800`。停车时航向来自 IMU，没有降级。约 59 s 后读取时 IMU 数据异常计数为 389，无法据此判定行车时异常。读取时 ELF SHA-256 `b487a640572618f33832e1aa0e2abc4c9759fe2d86f1431a9847adf91669620f`。读回 Flash 前 64596 B 与 ELF 导出镜像一致，短暂挂起复读 140 B 快照一致，恢复运行并断开。
- [巡线控制](src/line_follow.c)在 KEEP 出弯未居中时相对当前航向持续纠偏，出口轴限制在 ±0.42 rad。实线侧有可靠偏移后失线，沿该方向有界保持，保留原速度、路口确认和失线保护。环岛和圆弧共用相同的轮速混合计算。[镜像掩码回放](test/test_finals_routes.c)合成前序实线，使用末 64 帧现场掩码。[八方案仿真](test/test_triangle_sim.c)共 504 组旁虚线通过。
- 额外关扇 A·138 仿真在第 25 步结束时注入向虚线侧 4～6 cm 横偏，扫三种线宽与六种虚线相位。0～0.15 rad 航向偏差下完成四弯由 295/360 变为 360/360，0.15 rad 组在 x 约 56 cm 的平均绝对横偏由 3.77 降到 1.94 cm，零航偏组由 0.25 增至 0.48 cm。0.20 rad 下仅 35/90 完成。合成扰动未经实车拟合。主机回归及默认、纯巡线、启扇 A/B·138 和 A/B·468 构建通过，默认镜像 64592 B，启扇最大 65472 B。Mermaid 更新未渲染。未烧录、复位或发车。

- [九宫格 468](src/route_table.c)按图新增 A 左线（方案 7）、B 右线（方案 8）。[编译选择](include/motion_config.h)保留原编号及默认 A·138。第 8 步合并箭头 2、3 直穿首个交点。关扇 A 侧以 100 cm/s 入格时，18 组仿真有 3 组漏掉首弯，故仅将 468 入格目标设为 95 cm/s。
- 默认主机回归通过，含[八方案镜像](test/run_finals_routes_tests.sh)与[468 全部 18 个箭头](test/test_finals_routes.c)。[九宫格闭环仿真](test/test_triangle_sim.c)在 A/B、风扇开关各 18 组，合计 72/72 通过。另用临时夹具联跑第 2～24 步，96/96 通过。默认及 468 四种配置交叉构建通过，468 关扇 A/B 镜像 64596/64592 B，启扇 65476/65472 B，余 60/64 B。SysTick、HardFault 与 Default 地址独立。未烧录、未实车验证。

- 关扇 A·138 第二段旁虚线提前转弯。DAP 记录在第 25 步首个离口样本（28720 ms）后又走 44.83 cm，第 26 步于 29138 ms 以 `0x00FF` 左转，20 ms 后缩为 `0x0007`。第 27 步无线 30.15 cm 后触发 `LINE_STOP_LOST`，末 64 帧掩码均为零。第 26 步原点已被覆盖，44.83 cm 是两次采样间的里程差，无法从快照确定当时精确段距或宽带实物。
- [路口识别](src/route.c)对连续同向且守线侧相同的 16 路 KEEP 弯，在第二弯要求探头中心到位后才接收新候选。第 26 步最早候选段距从 53 cm 后移至 59 cm。第 25、27 步窗口、入口轮速门禁、转向差速及速度表保持不变。[镜像测试](test/test_finals_routes.c)检查跨门限宽带重新计帧。[闭环仿真](test/test_triangle_sim.c)中，A·138 居中、2.5 cm 线宽、段距 53 cm 起注入 2 cm 半排干扰，旧版在 53.94 cm 误转，新版在 63.37 cm 扫到真实弯口后起转，两者轴速目标均为 120 cm/s。此为合成干扰对照，实车待复测。
- 默认主机回归通过，含六方案旁虚线仿真 324 组。单独验证启扇 A/B·138 通过。另在 A/B·138 叠加第一弯 60 ms 偏航滞后和第二段不同位置、长度的半排干扰，216 组均通过。默认、启扇 A/B·138、纯巡线交叉构建通过，镜像分别为 64596、65476、65472、35256 B，启扇 A·138 余 60 B。SysTick、HardFault 与 Default 地址独立。Mermaid 已同步，未渲染。
- 读取时 ELF SHA-256 `9b70ad20b5659ec5dd013688ed18cdda64dfab0d28a7c4051c51e1af5740fbe4`。读回 64 KiB Flash 前 64592 B 与该 ELF 导出镜像逐字节相同。20 KiB RAM SHA-256 `e760c149512a9a3e12592e4948d7575b6080e981833a165d607d48ec99f7c7d8`。短暂停核复读 140 B 停车快照一致，已恢复运行并断开。未烧录、复位或发车。

- 关扇 A·138 第一段旁虚线末端。只读 DAP 记录显示第 25 步于 35516 ms 以 `0x007F` 确认左转，首帧左右目标 120.32 / 119.68 cm/s。40 ms 内里程增加 4.95 cm，陀螺只左转 1.82°。60 ms 时已无线，320 ms 时左转 90.06°，第 26 步离口后失线 30.13 cm 触发 `LINE_STOP_LOST`。末 64 帧掩码全零。记录支持起转滞后和出弯未捕线，无法确定车体在赛道上的绝对位置或侧滑量。
- [巡线控制](src/line_follow.c)和[路口识别](src/route.c)按实线侧与位置连续性筛选 16 路 KEEP 观测，短时并线锁航向，刚出弯未捕到中心时沿出口方向纠偏。第 25～27 步经灰度节点与实测轮速授权后，若偏航跟不上，立即加大正向轮差。巡航与转弯目标仍为 120 / 120 / 105 cm/s，半径仍为 14 cm，保留失线保护。加倍出口横偏增益的试验在 3 cm 线宽下失线，已撤销。
- [现场掩码近似回放](test/test_finals_routes.c)按 2 ms 合成缺失帧，A 侧第 25 步首次执行帧左右目标由 120 / 120 变为 16.8 / 223.2 cm/s。默认主机回归通过，包含[第 24～28 步闭环仿真](test/test_triangle_sim.c)六方案合计 270 组，另测启扇 A/B·138。默认、启扇 A/B·138、纯巡线交叉构建通过，镜像分别为 64592、65472、65468、35256 B，启扇 A·138 余 64 B。SysTick、HardFault 与 Default 地址独立。Mermaid 已同步，未渲染。未烧录、复位或发车，修复效果待实车复测。
- 读取时 ELF SHA-256 `2720eb148e741413e644330d86c911f640b4b9188bafdc6d7a2ab7884943f64f`。64 KiB Flash 前 64440 B 与该 ELF 导出镜像逐字节相同，尾部 1096 B 不在镜像内。20 KiB RAM SHA-256 `ba6bc1d49a928d0a3f40ef5dbae5cccaa53ff21be29be0f26b9a507e23a5ee8d`。短暂停核复读 140 B 停车快照一致，已恢复运行并断开。

- 关扇 A·138 第 6 步九宫格入口前，DAP 快照为 9874 ms、段距 70.8219 cm、`LINE_STOP_LOST`。距可靠线 300 ms，异常行程 30.0025 cm。末 64 帧为 55 帧 `0x0580` 和 9 帧 `0x0500`，S9 未见白，无法从掩码确定物理原因。[巡线控制](src/line_follow.c)增加连续 3 帧同位置单路缺口纠偏，保留路口原始证据与 30 cm / 2 s 保护。
- 以现场计数、航向和灰度回放，前两帧用记录的滤波值，初始异常里程取现场值。旧代码同帧停车，新代码 9754 ms 恢复巡线，窗口内无路口计数。[六方案回归](test/test_finals_routes.c)覆盖重复窗口、镜像、总线中断及误认反例。额外在第 6 步屏蔽 S9 或镜像 S6，A/B·138 滚动仿真 48 组均到第 7 步。默认主机回归及 A·138 关扇/启扇交叉构建通过，RAM 7868 B，PlatformIO 报告 Flash 63476 / 64352 B。Mermaid 已同步，未渲染。未烧录、复位或发车，实车待复测。
- 读取时 ELF SHA-256 `45cf0b7c630d1ef7b219a83eac23f4457b3463cf08c83439a5dd64569b70fe8b`。读回 64 KiB Flash 的前 63436 B 与该 ELF 导出镜像逐字节一致。20 KiB RAM SHA-256 `bba92528a49351d345c2176db89fd801e24aa5f940397c669c1125a53df64bb6`。短暂停核复读 140 B 停车快照一致，恢复后控制计数递增。

- 关扇 A·138 起点倒角。DAP 冻结记录显示首弯确认时双轮 96.68 / 96.91 cm/s，80 ms 后前进 5.64 cm、仅转 5.80°，掩码从 `0x1C00` 滑到 `0xC000`，100 ms 时已为零。首弯交接转角 47.40°、掩码为零，第 1 步未确认节点，离口交接后再走 30.14 cm 触发 `LINE_STOP_LOST`。车身前冲与偏航响应滞后能在仿真中重现该现象，实车横滑量未知。
- [六套路径](src/route_table.c)仅调整[首弯入口及外轮速度](include/motion_config.h)，从 100 改为关扇 65、启扇 75 cm/s。第二弯仍为 100，保留灰度授权、实测轮速和失线保护。[首弯回归](test/test_finals_routes.c)加入实测入口速度，[闭环仿真](test/test_triangle_sim.c)从方框起步至跨 U 捕线。关扇 A·138 正向发车摩擦对照中，原速度 66 组有 37 组卡在第 1 步。启扇有初始航偏时，65 cm/s 的对照出现过 U 后捕线失败，故单独选择 75 cm/s。
- 默认主机回归、启扇决赛回归及 12 个交叉构建通过。六方案 × 启扇/关扇的起点闭环测试 216 组、[起点摩擦联仿](test/run_triangle_friction.mjs) 2376 组通过，后者含 ±0.05 rad 发车偏角。RAM 7864 B，Flash 关扇 A/B 63160/63156 B、启扇 64036/64032 B。默认程序镜像与读取时镜像只差首弯速度字段。
- 读取时 ELF SHA-256 `b211e69179dabb2d5ffafa09090fe5a173883105213e05288c4ebfb8d47c9363`，读回 64 KiB Flash 的前 63436 B 与 ELF 导出镜像相同。20 KiB RAM SHA-256 `401a0ca8ab656b647a5773b50e23f072ae5c03e806e293fcdb0c4d347b42d9c4`。暂停读 RAM 后 OpenOCD 报 `external reset detected`，恢复时已非暂停状态，可能触发看门狗。复查为 running 且控制计数递增。未发送复位、烧录或 START，修复待实车复测。

- `INSangle` 的两次只读 DAP 停车快照均为 A·138 第 3 步 `LINE_STOP_ROUTE / ROUTE_FAILURE_WINDOW`，进度 106.09 / 106.17 cm，确认数均为零，尚未起弧。第二次 `esc_enabled=false`、油门 0，停车前仍处于巡线，末段掩码为 `0x0078 / 0x00F8 / 0x00F0`。两次末 64 帧都不含 X，尚无法确定实车漏检原因。读取时 ELF 的 SHA-256 依次为 `9e681927eb7d43c330c4e8dc5f0077b6e2a2c42f09d0505fcff0b682dc9e505a`、`8b751ecb142eb008d6c0cf4df8fbd27df38b643d6c0c1a9892c5d2665304afc7`。仅比对各自镜像覆盖的 63448 / 62580 字节，第二次停车快照和导航记录复读一致。未烧录、复位或发车。
- [负压参数](include/motion_config.h)保留关扇默认值。启扇后约 2 s 升至 20%，比赛直道和入口制动 30%，临近角点及转弯 40%。[三角形入口](src/route.c)改为 U 后捕线 50 cm 起确认直线，提前接管，X 可校正一次里程。关扇跨 U / 过弧改为 200 / 70 cm/s，启扇为 240 / 83 cm/s。首弧 15.4 cm、末弧 14.43 cm，[差速渐变](src/line_follow.c)减少入弧横滑。仍需实车核对接管、弧线、抓地和噪音。
- 两种配置下[滚动仿真](test/test_triangle_sim.c)共 288 组、[摩擦联仿](test/run_triangle_friction.mjs)共 1584 组通过，各一半从直线接管起遮掉 X 和两弧。关扇/启扇摩擦联仿的首弧切线偏差峰值为 3.89/2.36 cm，弧间直线为 3.62/2.67 cm，出口交接为 0.94/2.23 cm。[关扇 A·138 无扰动轨迹](docs/triangle-ins.svg)从接管到恢复巡线 3.07 s，弧间直线最大横偏从调整前 14.01 cm 降至 0.50 cm。默认主机回归及关扇六方案构建通过，RAM 7864 B，Flash A/B 63160/63156 B。另测启扇 A·138 构建 64036 B。README 的 Mermaid 已更新，未渲染。

- `INSangle` [六套路径](src/route_table.c)的第 3～5 步改为 X 确认后 44.5 cm 接近、240° 圆弧、21 cm 直穿、120° 圆弧和至少 18 cm 直线捕线。半径 14.43 cm，目标轴速 100 cm/s。移除 B 赛道偏线顶点特例与对应掩码。第 6 步从捕线点计 100 cm 门禁。保留实测轮速与总线保护，增加[惯导窗口和出口超限停车](src/route.c)。
- [滚动仿真](test/test_triangle_sim.c) 144/144 通过，交接最大横偏 1.79 cm。[外部底盘摩擦联仿](test/run_triangle_friction.mjs) 396/396 通过，最大横偏 2.24 cm。当时 A·138 无扰动仿真从入口确认到第 6 步用时 1.85 s，交接横偏 0.19 cm。范围为 U 型缺口前至进入九宫格第 7 步。默认主机回归及六方案交叉构建通过，RAM 7760 B，Flash A 63172 B、B 63168 B。未烧录，入口识别与切点距离待实车验证。

- B·138 三角形第二个锐角漏转。只读 DAP 的冻结快照为第 4 步 `LINE_STOP_LOST`，段距 91.68 cm，失线 398 ms / 30.09 cm，未确认路口。首弯到角 +119.61° 时掩码 `0x1C00`，白线约偏右 2.8 cm，第 4 步无连续居中记录。末 64 帧不含顶点，无法确定当时的分叉形状。按提前 3 cm 起转在 120° 出口可横移约 2.6 cm 的几何估算，将 [B 三方案首弯接近距](src/route_table.c) 从 5.5 改为 2.5 cm。[第二弯](src/route.c)增加右偏窄线后的分叉与宽带确认、逐厘米掩码，保留轮速和失线保护。
- [六方案回归](test/test_finals_routes.c)新增用例修改前在 B·138 失败，修改后通过，默认主机回归 `sh test/run_host_tests.sh` 通过。另用 60° 顶点、2.0/2.5 cm 线宽、65/80/95 cm/s 合成灰度验证，偏右 2.8 cm 的 6 组由全部漏检变为全部触发，偏右 0.2 cm 的 6 组触发位置不变。A·138、B·138 交叉构建通过。未烧录，接近距和实车捕线待复测。
- 读取时 ELF SHA-256 `aaefbae2afba5fcef1d3737c23c3804164ed98924636f44814732eafc74ec25b`，导出 62788 字节与读回程序区逐字节一致。64 KiB Flash SHA-256 `d7573f7b502008717caf7a56c4bb9756b529114e4127e81ff7c1973657d33b26`，运行态读取 20 KiB RAM SHA-256 `c07aade9f61343ef0cd7fa635d34662d422222a2848c7a45fb5339259897f2fb`。

## 2026-12-14

- A·138 三角形首个锐角。DAP 停车快照为第 4 步失线 470 ms / 32.19 cm，IMU 相对第 3 步入弯转过 −120.34°。以确认点前方 17 cm 为角点，对转弯采样按里程和航向积分，估算出弯横偏约 9.2 cm。仅将 [A 三方案第 3 步](src/route_table.c)接近距离从 5.5 缩至 0.5 cm，B 保留 5.5 cm。[六方案测试](test/test_finals_routes.c)检查轮速门禁、接近距离和到角交接。未烧录，捕线效果待实车复测。
  读取时 ELF SHA-256 `dcc99195c11c0320f81171b4a2889669b7338e2a81acdf70862bd6976fb71830`，导出 62788 字节与读回程序区逐字节一致。64 KiB Flash SHA-256 `660fd68556d8d885a43bbd38ffc584b461c887974a960ff553f59501033859e3`，停止后运行态读取 RAM 前 8 KiB SHA-256 `0da8b044aac16e0e4fe1b570dac0a98685c69a0e5dafdd5c47420160f44e4f54`。

- B·138 起点连续倒角。DAP 首弯参考航向 +0.089 rad，交接时转过 44.81°，到角与交接掩码均为零。第二弯未启动，第 1 步失线 32.17 cm 停车。[修正首弯反向航偏及同侧窄线交接](src/route.c)，两步均保持 100 cm/s，保留第二弯多帧证据和轮速门禁。[六路线回归](test/test_finals_routes.c)及默认构建通过，未烧录，待实车复测。
  读取时 ELF SHA-256 `615422ef5a3f9b3d1d157f02e49ea2879dcb9baeaa3c3df2dece1c0fc5c96ccb`，导出 62352 字节与读回程序区一致。64 KiB Flash SHA-256 `f5864538f845c31bfbaab2f2bddaf48e1ebea483b56b630fbca9bcd5c3cb86d6`，RAM 前 8 KiB SHA-256 `f8d7de204ed1719039266dd7989e636004301d1f8f7cd78450697f786f28626c`。

- 八字出口二次 DAP。B·138 第 31 步 `ins_trigger_by_distance=true`，触发段距 42.144 cm，掩码 0，空隙计数 3，实际起转约 42.79 cm。第 32 步失线 32.20 cm 停车。六方案[兜底段距](src/route_table.c)改为 34 cm，独立保留 19 cm 灰度门禁、0.5 cm 兜底接近距和 7 cm 正常接近距，增加逐厘米掩码。[漏检回归](test/test_finals_routes.c)修改前失败、修改后通过。未烧录，实车效果待验证。
  读取时 ELF SHA-256 `df9807007a4e1876136f3aa72721c639a73d69f6fa57f4d8c5013ac65d0fef2a`，导出 62272 字节与板上对应区间一致。64 KiB Flash SHA-256 `d0d139e41940c98d1f062ebf943e0edde35911fe8154da3b502d4c49b1aa78e5`，RAM 前 8 KiB SHA-256 `e5cbb5c7a3cccb031c0b09feb85af77e109b79e2018228fb51f6606434438380`。

- B·138 八字回线。第 31 步走满 42 cm 触发 0.5 cm 兜底，停车时相对入弯 −59.72°，第 32 步失线 32.20 cm。末 64 帧无线，未覆盖出环触发点，漏检原因待复测。六方案恢复 `38b4e05` 的第 28～31 步速度 95/150/150/80 cm/s。修复 [制动跨过段末时丢失已确认接近距](src/route.c)，保留授权诊断。[回归](test/test_finals_routes.c) 使用实际路线表覆盖双环、回正、长直道交接与制动跨界。未烧录。
  读取时 ELF SHA-256 `61411d0fefddecff2d87a887c468761652fff068f22b3c027cc7ee1331f2e709`，导出 62216 字节与板上对应区间一致。64 KiB Flash SHA-256 `0e6e8a2c9e69273eb5811bc47c7199d6fc8f811e874f7d4d1b60900436eb1451`，RAM 前 8 KiB SHA-256 `2c713a70afc2d3581314500f21e842c3d2f41548c511f3b520287eddfe9ce869`。

- B·138 旁虚线末段第 27 步出弯后，第 28 步失线 302 ms / 30.19 cm 停车。IMU 相对入弯 −89.40°，估算出口横偏 +3.91 cm，末 64 帧无线。修复 [离口交接](src/route.c) 提前清空角点导致 FOLLOW 横偏修正失效，六方案第 27 步巡航与弯速调至 105 cm/s。保留失线停车保护。[镜像与出弯失线回归](test/test_finals_routes.c) 和默认构建通过，未烧录，待实车复测。
  读取时 ELF SHA-256 `4d51c040111cf0b050a97f3d2748caafedcc04aa0e6808c971a1ba6ae0f95664`，导出的 62168 字节与读回程序区相符。64 KiB Flash SHA-256 `8e93675e5c0fb5d6a9e6e9dec0bbf5fff2568e1a18feb324fb952e75b6064579`，RAM 前 8 KiB SHA-256 `aae4852ebbaefdf79e097df4cfeaea99ba4fcf02bf21845d389cf16056b78783`。

- DAP 只读，B·138 第 5 步目标 +120°，第 6 步停车时相对入弯航向 +120.41°，IMU 未降级，失线 400 ms / 32.08 cm，末 64 帧均无线。按确认点前方 17 cm 为角点估算出口横偏约 5.6 cm。六方案仅末处三角形枢轴确认后直行 5.5 → 0.5 cm，保留 ±120°、95 cm/s 与入口门禁。[路径表](src/route_table.c)与[回归](test/test_finals_routes.c)。未烧录，须实车验证捕线。
  读取时 ELF SHA-256 `27593c94479ced71a64d8e85616d9a1e4f751da097542a6213a6e5aaa96e304a`，从 ELF 导出的 62168 字节与板上对应区间一致，旧独立 BIN 不匹配。64 KiB Flash SHA-256 `0c3843ffdd2a1b61da0f484653c427106468f835b5aff07411b20d15a26eaa73`，RAM 前 8 KiB SHA-256 `737015ae17a0867b063128ad6ab3931225291d0ee7b4d246d43ceae2f305777d`。

- 六套决赛路线含九宫格统一使用转弯负压目标 1650 µs，转弯目标提高 5 cm/s，原等速入弯行同步提高巡航目标。入口制动与停车保护不变。[路径表测试](test/test_finals_routes.c)及[负压测试](test/test_lite_refactor.c)随 `sh test/run_host_tests.sh` 通过，默认 `pio run` 成功。未烧录、未实车验证。

## 2026-12-12

### 提升非九宫格转弯速率并将转弯负压设为 `1650 µs`（`0.65f`）
- **改动**（保持九宫格 `[7..22]` `50 cm/s` 与 `1600 µs` 冻结零改动，A/B 6 套方案严格镜像）：
  - [`include/motion_config.h`](include/motion_config.h)、[`src/line_follow.c`](src/line_follow.c)：将 `ESC_CORNER_THROTTLE` 由 `0.60f`（`1600 µs`）调整为 **`0.65f`（`1650 µs`）**（非九宫格过弯及临近角点 `near_node` 提前预增压至 `1650 µs`，直道 `ESC_CRUISE_THROTTLE` 与九宫格保持 `0.60f` / `1600 µs`）；将非圆弧出弯离口上限 `JUNCTION_EXIT_SPEED_CM_S` 由 `60.0f` 提至 **`70.0f`**。
  - [`src/route_table.c`](src/route_table.c)：全 6 套决赛方案同步提升非九宫格转弯速度：起点倒角 `[0..1]` `85 -> 95 cm/s`、三角形 120° 枢轴 `[3..5]` `70 -> 90 cm/s`、入九宫格 `[6]` `85 -> 95 cm/s`、出九宫格 `[23]` `75 -> 85 cm/s`（`cruise 90 -> 95`）、`[24]` `R=11.5` 直角弯 `75 -> 85 cm/s`、`[25..27]` `R=14.0` 直角弯 `95 -> 115 cm/s`、`[28]` `U0 ±150°` 枢轴 `95 -> 105 cm/s`、`[29..30]` 8 字双 `HEXAGON_R` `150 -> 160 cm/s`、`[31]` `±60°` 回正枢轴 `80 -> 85 cm/s`。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_speed_profiles.c`](test/test_speed_profiles.c)、[`AGENTS.md`](AGENTS.md)、[`README.md`](README.md)：同步 `1650 µs` 转弯负压断言与文档。
- **验证**：主机全量回归 `sh test/run_host_tests.sh` 与 ARM 交叉构建 `pio run` 全通过；按约定未擅自烧录，待实车复测。

### DAP 实车诊断修复八字六边形 `U3` 漏判，改为双 `ROUTE_HEXAGON_R` 纯惯导高速通过
- **实车只读 DAP 诊断证据**（未烧录/未复位/未驱动电机；探针 CMSIS-DAP SWD；读取时 ELF `.pio/build/genericSTM32F103C8/firmware.elf` 与片上 62,196 B Flash SHA-256 `3cc2b00340cfe1468c503387ad5b3109518e67d1f23be933ebfa339c95cb61da` `IDENTICAL`，赛道 B · 九宫格 138）：
  - 全程 2 ms 周期无超时（`task_overrun_peak_us = 1699 µs < 2000 µs`、`imu_ok_count = 70217 / fault = 0`、`gray_bus_healthy = true`），Step 0~29（含 Step 28 `U0` `-150°` 枢轴与 Step 29 `HEXAGON_R` `R=28.5 cm / +120°` 绕下环）均顺利通过，Step 29 于 `d = 1655.27 cm`、`t = 36986 ms` 正常退出（`entry_heading = -8.3206 rad`）。
  - `g_diagnostics.stop_snapshot` 显示首次停车为 `LINE_STOP_LOST`（`t = 37878 ms`、`route_index = 30`、`route_state = ROUTE_FOLLOW`、`route_progress_cm = 92.61 cm`、`junctions_seen = 0`、`reliable_age_ms = 378 ms`，`navigation_trace` 末 64 帧全程 `line_mask = 0`；后续 `stop_reason = LINE_STOP_TILT` 系停稳后人工拿起车身触发）。
  - **根因**：Step 30（`U2->U3` 八字中心 `ROUTE_CUSTOM_TURN(24, 130, 115, -6°, false, 5)`）依赖灰度路口确认 `U3` 斜交叉，但实车高速过 `U3` 时候选因 `JUNCTION_REJECT_HISTORY` 失败并将 `bar_hold_state` 降级为 `ROUTE_BAR_HOLD_PASS (2)`（`bar_hold_origin_cm = 1696.64`、`bar_hold_heading_rad = -7.9901`），锁直航向直接穿过 `U4` 与 `L5` 之间空白区冲出赛道右侧丢线停机。
- **改动**（严格保持九宫格 `[7..22]` 及其他路段不变，A/B 6 套方案严格镜像）：
  - [`src/route_table.c`](src/route_table.c)：将右侧 8 字 `[29..32]` 改为全程纯惯导高速通过（每方案由 34 行精简为 33 行）：保留 `[29]` `ROUTE_HEXAGON_R(1.0, 150, 150, ∓120°, 0, 28.5)`；合并原 `[30]`（`U3` 灰度过口）与 `[31]`（`L5` 灰度 78° 尖角）为 `[30]` `ROUTE_HEXAGON_R(30.0, 150, 150, ±90°, 0, 28.5)`（`30 cm` 纯惯导直穿 `U3` 斜交叉 + `R=28.5 cm / 150 cm/s / ±90°` 绕下环 `L5`，彻底免疫 `U3` 误判与 `L5` 脱线）；`[31]` `ROUTE_CUSTOM_TURN(42.0, 160, 80, ±60°, false, 24.0)`（经两轮 DAP 实测标定：48 cm/门禁 25 cm 晚于 `ret_R->ret_L` 触发兜底，32 cm/门禁 9 cm 早于 `L3->L4` [实测 `~10 cm`] 误吸八字底边短线；居中定稿 `42 cm / 门禁 19 cm`，恰好落在 `L3->L4` [`~10 cm`] 与 `ret_R->ret_L` [`~27.3 cm`] 空白隙正中，两侧各留 `~8~9 cm` 余量）；`[32]` `ROUTE_STOP_SPRINT(680.0, 240)`。
  - [`src/route.c`](src/route.c)：`entry_speed_ready()` 为 `route_is_ins_hexagon_arc(p)` 且 `turn_speed == cruise_speed` 的连续 INS 圆弧增加 `+max(6.0, 0.05*limit)` 微超调容差，防止 `150 cm/s` 连续 `HEXAGON_R -> HEXAGON_R` 衔接因速度 PID 微波动误触发 `ROUTE_BRAKING`。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c)、[`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)、[`AGENTS.md`](AGENTS.md)、[`README.md`](README.md)：同步 33 行镜像校验并新增 `test_fig8_dual_ins_hexagon_fast_passthrough()` 闭环回归测试。
- **验证**：主机全量回归、ARM 交叉构建与空白检查见本轮报告；按约定未擅自烧录，待用户烧录后实车复测。

## 2026-12-11

### 紧凑切点枢轴改用 500 Hz 角度 PID 并修复起点 45° 倒角过转与前冲丢线
- **实车三轮只读 DAP 诊断证据**（均未擅自烧录/复位/驱动电机；探针 `CH570RF0002` SWD）：
  1. **Run 1**（`01:27` `firmware.bin` 60,632 B，片上 Flash SHA-256 `f5bcd214...` `IDENTICAL`）：原平方根收尾在 Turn 0（`-45°`）交棒过转至 `50.37°`（`turn_exit[0].handoff_turn_rad = 0.87918 rad`），并在 Turn 1 前累计至 `-55.19°`，与 Turn 1 叠加至 `-102.42°` 进入 Step 2 `ROUTE_STRAIGHT_GAP`，最终 `index = 3` 丢线停机。
  2. **Run 2**（用户烧录 `02:04` `firmware.elf` 60,916 B，片上 Flash SHA-256 `115afc49...` `IDENTICAL`）：初版枢轴角度 PID（`KD=11.0`、`ap0=4.0 cm`）将 Turn 0 角度精准控至 **`44.998°`**（`0.785359 rad`），但过阻尼爬行 + `ap0=4.0 cm` + `ROUTE_CLEARING` 禁用窄线跟线导致 17 cm 前置探头在 `CLEARING` 滑离 `x=25 cm` 边线（`mask: 7->3->1->0`），`index=1` 全程无线停机。
  3. **Run 3**（用户烧录 `02:25` `firmware.elf` 62,076 B，片上 Flash SHA-256 `5316f771...` `IDENTICAL`，Track A `+45°`）：`task_overrun_peak_us = 1410 µs`、`imu_ok_count = 32597 / fault = 0`、`gray_bus_healthy = true`，Turn 0 交棒角 **`45.15°`**（`0.788056 rad`）；但 2D 轨迹重建证实 `ap0 = 3.0 cm` + 85 cm/s 入弯无反刹内轮滑行（`Rspd ≈ 12 cm/s`、`R_eff ≈ 17.0 cm`）+ `KD = 9.5` 末段 66 ms 爬行（`38.4°->43.6°` 多走 `2.63 cm`）叠加 `approach_center_heading = -4.63°`，使轴心在 Turn 0 内前冲 `16.2 cm`，17 cm 探头于 `deg = 43.59°`（尚未进入 `CLEARING`）即越过 `y = 10.6 cm` 水平线外沿（`mask: 32768 -> 0`）飞出赛道。
- **改动**：
  - [`include/motion_config.h`](include/motion_config.h)、[`include/steer_control.h`](include/steer_control.h)、[`src/steer_control.c`](src/steer_control.c)：新增 500 Hz 枢轴角度 PID 控制器（`steer_pivot_pid_init()` / `steer_pivot_pid_update()`），终调参数 `PIVOT_ANGLE_PID_KP = 380.0f`、`KI = 50.0f`、`KD = 7.5f`、`INTEGRAL_BAND_RAD = 0.25f`、`INTEGRAL_LIMIT = 12.0f`，并定义 `PIVOT_CLEAR_MAX_YAW_RATE_RAD_S = 1.6f`、`PIVOT_CLEAR_MAX_OVERSHOOT_RAD = 0.025f`。
  - [`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c)：在 `LineFollow` 中接入 `pivot_pid`；以常值轴速对称差速 `pivot_targets()`（`base = 0.5*outer`）替换旧平方根收尾，进入线性制动带立即开启 `decel_engaged` 撤除减速轮正积分与前馈；`ROUTE_CLEARING` 在角速度收敛且未超调 `1.4°` 时允许窄线即时衔接短倒角，否则切回角度 PID 硬锁目标航向；`ROUTE_STRAIGHT_GAP` 在 `post_turn_slow || post_turn_aligning` 期间锚定 `line_exit_heading_rad`。
  - [`include/route.h`](include/route.h)、[`src/route.c`](src/route.c)：为 `15°~90°` 非圆弧 `CUSTOM_TURN` 新增入弯前直道居中航向锚定（`approach_center_heading_rad`）防预转叠加；豁免 `straight_gap_entry` / `keep_line_end` 免受 `JUNCTION_REJECT_SMOOTH_EDGE` 误拒。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（Track A/B 严格镜像，九宫格冻结零改动）将起点倒角 `steps[0]` `turn_approach_cm` 收紧至 **`0.5f`**（消除 `2.5 cm` 轴心前冲）、`steps[1]` 调至 **`3.5f`**（匹配 `45°->90°` 较小横向位移 `0.293·R_eff`，精准落于 `x=25 cm` 水平段）。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`AGENTS.md`](AGENTS.md)、[`README.md`](README.md)：补充含实车 `12 cm/s` 内轮滑行底限与 `0.748` 滑移系数的 2D 倒角+缺口闭环回归测试 `test_pivot_angle_pid_no_overshoot_and_chamfer_pair()` 并同步文档。
- **验证**：
  - 主机全量回归 `sh test/run_host_tests.sh` 与 ARM 交叉构建（`pio run` 默认环境 + `-DPRESET_ROUTE_ENABLED=0` + `arm-none-eabi-nm` 向量表核验 + `git diff --check`）结果见本轮验证报告；
  - 实车验证状态：已完成三轮只读 DAP 诊断，最新修复代码仅在本地编译就绪，按约定未擅自烧录，待用户烧录后实车复测。

### 修复实车转弯负压过大（0.80→0.60 与直道一致）与 45° 紧凑枢轴转不过冲出倒角
- **实车只读 DAP 诊断证据**（未烧录/未复位/未驱动电机；探针 `CH570RF0002` SWD；读取时 ELF `.pio/build/genericSTM32F103C8/firmware.elf` 与片上 60,708 B Flash SHA-256 `0cb7e92d...` 完全一致 `IDENTICAL`）：
  - 全程 2 ms 周期无超时（`task_overrun_peak_us = 1403 µs < 2000 µs`、`imu_ok_count = 89388 / fault = 0`、`gray_bus_healthy = true`）。
  - `g_diagnostics.stop_snapshot` 显示首次停车为 `LINE_STOP_LOST`（`ms = 44844`、`route_index = 1`、`route_state = ROUTE_FOLLOW`、`distance_cm = 100.41 cm`、`reliable_age_ms = 396 ms`，`navigation_trace` 全程 `line_mask = 0`；后续 `g_diagnostics.stop_reason = LINE_STOP_TILT` 系停稳后人工拿起车身触发）。
  - `follow.turn_trace` 逐帧回放定位三重根因：
    1. **弯前与转弯负压过高（`0.80f / 1800 µs`）**：Step 0 段长 `45 cm <= ESC_NEAR_NODE_LOOKAHEAD_CM (48 cm)`，全段与转弯期间风扇均拉至 `0.80f`（高于直道 `0.60f`），增大底盘前滑块/裙边偏航阻力并引起电池压降；枢轴期 `L_tgt = 85 / R_tgt = 0` 时 `L_spd` 跌至 `74.8 cm/s`、`R_spd` 耗时 100 ms 仅降至 `15~20 cm/s`，实测/运动学角速度比低至 `0.58~0.73`。
    2. **中/小角度枢轴收敛带过宽**：[`src/line_follow.c`](src/line_follow.c) 仅对 `>90°` 枢轴收紧收敛带上限至 `0.30 rad`，而对 `<=90°`（如 Step 0 `45°`）仍沿用 `JUNCTION_SETTLE_BAND_RAD = 0.60`、`0.75 * target = 0.589 rad (33.75°)` 与旧重车 `10 rad/s²` 包络；导致 `45°` 枢轴刚转过 `11.25°`（`t = 44274 ms`，内轮尚未停稳）即提前抬起内轮（`R_tgt` 从 `0 -> 2.1 -> 70.5 cm/s`），整段 `45°` 转弯前冲 **`13.0 cm`**（等效半径 `R ≈ 16.9 cm`），直接冲过 `chamf_bot -> chamf_top` 短倒角，在 `ROUTE_CLEARING`（`mask: 0xC000 -> 0x8000 -> 0x0000`）丢线并最终在 Step 1 盲走停机。
    3. **制动减速度与按 `0.80` 负压激进提速失配**：实测 `braking_accel_min_cm_s2 = -325.8 cm/s²`（低于原设 `BRAKING_SAFE_DECEL_CM_S2 = 450` 并已置位 `navigation_warning = ROUTE_FAILURE_BRAKE_DISTANCE`），且 `route_table.c` 非九宫格转弯速度（如倒角 `85`、120° 枢轴 `105`、90° `R=14` `130 [1.23g]`）超出 `0.60` 负压下的实际抓地与枢轴制动边界。
- **改动**（保持 [`src/route_table.c`](src/route_table.c) 全部速度与 `BRAKING_SAFE_DECEL_CM_S2 = 450.0f` 不变）：
  - [`include/motion_config.h`](include/motion_config.h)、[`src/line_follow.c`](src/line_follow.c)：将 `ESC_BRAKE_THROTTLE` 与 `ESC_CORNER_THROTTLE` 下调至 **`0.60f`（`1600 µs`）** 与直道 `ESC_CRUISE_THROTTLE` 一致（纯巡线模式过弯保持 `PROFILE_ESC_CRUISE_THROTTLE`）；紧凑切点枢轴收敛带统一改用轻量化角减速度 `CORNER_ARC_SETTLE_ACCEL_RAD_S2 (32.0f)` 与 `min(0.30 rad, 0.45 * |target|)`，消除 `45°/60°/78°` 过早抬内轮冲深问题（不降低任何行进/过弯速度）。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_speed_profiles.c`](test/test_speed_profiles.c)、[`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：同步 `1600 µs` 弯道/制动负压断言、纯巡线高角速度等负压断言，并保留 `test_45deg_pivot_tight_settle_band()` 回归用例。
- **验证**：
  - 按用户要求跳过主机回归测试（准备直接实车测试）；仅执行默认 `pio run` 编译固件；
  - 实车验证状态：尚未烧录到开发板实车试跑。

## 2026-12-10

### 启用负压协同、直道转向优先修复、非九宫格直角弯前不降速与末段冲刺关负压（分支 `opt/faster`）
- **改动**（严格保持九宫格 `[6..23]` 及 `CORNER_ARC_GRID_RADIUS_CM = 9.5f` / `CORNER_ARC_RADIUS_CM = 11.5f` 零改动）：
  - [`src/speed_control.c`](src/speed_control.c)：修复 `SPEED_STEER_PRIORITY_ENABLED=1` 直道满速双轮同饱和时将纵向加速超调错扣至另一轮导致 50 Hz 震荡、直道极速被压在 `~209 cm/s` 的缺陷；改为仅保留真实差模 `max(0, raw_outer - raw_inner)`，释放完整 `240 cm/s` 直道极速。
  - [`include/motion_config.h`](include/motion_config.h)、[`include/esc.h`](include/esc.h)、[`src/esc.c`](src/esc.c)、[`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c)：保持 `ESC_ENABLED=1`、`PRECHARGE=CRUISE=0.60f (1600 µs)`，新增全局负压硬上限 `ESC_MAX_THROTTLE=0.80f (1800 µs)` 并在推荐油门、斜坡状态机与 `esc_set_throttle()` 三层强制钳位；将非九宫格 `ESC_BRAKE_THROTTLE` / `ESC_CORNER_THROTTLE` 设为 `0.80f (1800 µs)`，并将 `ESC_NEAR_NODE_LOOKAHEAD_CM` 设为 `ROUTE_GATE_LOOKAHEAD_CM + 25.0f (48 cm)` 使不降速 90° 圆弧在入弯前建满负压；九宫格内直角弯（`LEFT/RIGHT` 且 `arc_radius_cm == CORNER_ARC_GRID_RADIUS_CM`）全程保持恒定 `0.60f` 不临时升压；新增 `stop_sprint_esc_off` 锁存（`ROUTE_STOP_SPRINT` 确认出弯回正且 `d - origin >= 10 cm`、`|yaw_rate| <= 1.5 rad/s` 后优先于 `near_node` 返回 `0.0f` 直至冲线停机），急停/故障与 3.0 s 发车预增压不变。
  - [`include/route.h`](include/route.h)、[`src/route.c`](src/route.c)：新增 `ROUTE_ARC_{LEFT,RIGHT}_KEEP_R` 宏；`entry_speed_ready()` 仅对非九宫格（`R != CORNER_ARC_GRID_RADIUS_CM`）且 `turn_speed == cruise_speed` 的滚动圆弧增加 `+max(6.0, 0.05*limit)` 微超调容差，防直道 PID 波动误刹；修复 45° 滚动圆弧出口未见居中线提前误触发与 `ins_straight_push` 门禁前误累加空白帧两处边缘缺陷。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（A/B × 138/349/248 严格镜像，九宫格 `[6..23]` 零改动）提速非九宫格段：起点倒角 `85`、三角形 120° 负压快枢轴 `105`（经 CIL 仿真验证比外绕 `+240°` 优弧画圆快 `1.3~1.7 s` 且 0 打滑）、非九宫格直角弯 `[24]` `75/75 (R=11.5)` 与 `[25..27]` `130/130 (R=14.0)` 实现弯前不降速、8 字上环 `ROUTE_HEXAGON_R` 优弧提速至 `150 cm/s (R=28.5)`、`[28/30/31/32]` 调优至 `95/115/90/80`（`[32]` 角度 `±60°`）、末段 `[33] ROUTE_STOP_SPRINT(680, 240)` 关负压全速冲线。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_finals_routes.c`](test/test_finals_routes.c)、[`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)、[`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：补充直道转向优先双饱和、末段冲刺关负压、`near_node` 提前增压、不降速圆弧容差、45° 圆弧出口与 `ins_straight_push` 门禁单测并同步断言与文档。
- **验证**：待全量主机回归、多配置 ARM 交叉编译与 54/54 CIL 闭环验收完成后由验证报告确认；尚未烧录实车。

### 修复实车 140 cm 同侧虚线直道（Step 27 `v140_bot -> v140_top`）提前转弯冲出赛道
- **实车只读 DAP 诊断证据**（未烧录/未复位/未驱动电机；探针 `CH570RF0002` SWD；读取时 ELF `.pio/build/genericSTM32F103C8/firmware.elf` 与片上 60,120 B Flash SHA-256 `78f93117...` 完全一致 `IDENTICAL`）：
  - 全程 2 ms 周期无超时（`task_overrun_peak_us = 1649 µs < 2000 µs`、`imu_ok_count = 62287 / fault = 0`、`gray_bus_healthy = true`），Step 0~26 均顺利通过（Step 26 左转 90° 于 `ms = 27464`、`d = 1281.74 cm` 正常出弯进入 `v140` 竖直段）。
  - `g_diagnostics.stop_snapshot` 显示首次停车为 `LINE_STOP_LOST`（`ms = 28936`、`route_index = 28`、`route_state = ROUTE_FOLLOW`、`route_progress_cm = 37.54 cm`，`navigation_trace` 全程 `line_mask = 0`；后续 `g_diagnostics.stop_reason = LINE_STOP_TILT` 系停车约 96 s 后人工拿起车身触发）。
  - `follow.turn_trace` 逐帧回放定位根因：Step 27（`ROUTE_ARC_RIGHT_KEEP(130.00f, 240, 65.0f, -1)`，物理长 140 cm、右侧平行虚线与目标右转同侧）在 `ms = 28226`、`entry_cm = 1380.60 cm`（距本段起点仅约 `106.3 cm`，刚跨过 `130 - 23 = 107 cm` 门禁、距真实 140 cm 顶角 `v140_top` 仍差 **~12 cm**）即观测到 `line_mask = 65472 (0xFFC0)`（bits 6..15 连续 10 路）并立即确认圆弧转向；转弯后半程 `[21..24]` 掩码依次退化为 `0x7FE0 -> 0x3FF0 -> 0x0F7C (..#####.####....)`（5 路实线 + 1 路蓝缝 + 4 路虚线方块）-> `0x000F -> 0`，并于 `ms = 28406..28446`（左端 `L_edge_y ≈ 28.0~28.3 cm`）仅以最左 1 路 `bit 0` 擦过前方 ~12 cm 处的真实顶边白线，完成 90° 圆弧后落于顶边下方空蓝区直行 37.5 cm 丢线停机。
  - **根因**：实车 16 路灰度在 `keep_bias = -1`（跟踪实线最左 2 路）与白线光学展宽下，会把旁侧“实线(5 路) + 极窄蓝缝(1 路) + 虚线方块(4 路)”桥接成单区 10 路且覆盖最外 2 路的 `0xFFC0`，绕过 [`src/route.c`](src/route.c) 原先针对 `same_side_dash` 仅过滤 `6~8 路` 的宽度判据，在门禁区内提前 ~12 cm 误转（B 赛道镜像 Step 27 `ROUTE_ARC_LEFT_KEEP(..., +1)` 存在完全对称隐患）。
- **改动**：
  - [`src/route.c`](src/route.c)：对 `same_side_dash` 行（A 赛道右侧虚线+右转 / B 赛道左侧虚线+左转）屏蔽非全白（`o.line_mask != GRAY_MASK_ALL`）分支触发，统一由越过真实 90° L 折角尽头后的 `keep_line_end`（`GRAY_NONE` 且 `d - origin >= segment_length - GRAY_FORWARD_OFFSET_CM`）授权转向；此时 `begin_action()` 按 `corner_lead_cm = 16.0 cm` 锚定角点，误差 `< 1 cm` 且彻底免疫门禁区内任意宽度桥接虚线方块提前误转。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c)：更新同侧虚线回归测试，覆盖 A 赛道 `0x3F80 / 0xFF00 / 0xF780 / 0xFFC0 / 0xFFE0` 与 B 赛道镜像 `0x01FC / 0x00FF / 0x03FF / 0x07FF` 全屏蔽、门禁前 `GRAY_NONE` 不误触发、过探头偏移后 `GRAY_NONE` 准确触发。
- **验证**：
  - 主机全量回归 `sh test/run_host_tests.sh` 退出码 `0`，端到端全绿通过；
  - ARM 交叉构建：默认 Track A 138 洁净 `pio run` 与 Track B 138（`-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=138`）均 `[SUCCESS]`（RAM `7,628 / 20,480 B (37.2%)`，Flash `59,844 / 65,536 B (91.3%)`，默认 `firmware.bin` SHA-256 `37d56425...`），`arm-none-eabi-nm` 确认 `SysTick_Handler (0x0800e018)` / `HardFault_Handler (0x0800e02a)` 独立于 `Default_Handler (0x0800e5a8)`；`git diff --check` 通过；
  - 实车验证状态：尚未烧录更新后固件到开发板实车复测（确认烧录后再按 `v140` 现场复验）。

### 修复实车负压预增压 3 s 起步入线后立即因 2 ms 周期超时（`timing_guard`）停机
- **实车只读 DAP 诊断证据**（未烧录/未复位/未驱动电机；探针 `CH570RF0002` SWD；读取时 ELF `.pio/build/genericSTM32F103C8/firmware.elf` 与片上 62,724 B Flash SHA-256 `5d0c1284...` 完全一致 `IDENTICAL`）：
  - `g_diagnostics.state = LINE_STOPPED`、`stop_reason = LINE_STOP_FAULT`，`speed_fault = SPEED_FAULT_NONE`、`route_failure = ROUTE_FAILURE_NONE`、`imu_ok_count = 52619 / fault = 0`、`gray_bus_healthy = true`。
  - `timing_guard = {budget_us = 2000, hard_limit_us = 4000, peak_us = 2197, fault_us = 2083, overrun_streak = 2}`；分段耗时峰值 `phase_gray_peak_us = 237 µs`、`phase_imu_peak_us = 481 µs`、`phase_follow_peak_us = 1497 µs`、`phase_tail_peak_us = 142 µs`（即便在 `LINE_STOPPED` 空转下也达 `1000~1041 µs`）。
  - `navigation_trace` 显示：负压预增压 3 s 结束后小车按预期进入 `start_line_seeking` 直行出框（`ms = 9706..9816`，`dt = 2.00 ms` 稳定无超限）；在 `ms = 9818` 连续 3 帧捕获白线切入 `LINE_TRACKING` 后，单周期耗时飙至 `2197 µs`（下一帧滑移至 `ms = 9821` / `dt = 3.00 ms`），次帧稳态 `LINE_TRACKING` 仍达 `2083 µs`，连续 2 周期超出 `2000 µs` 预算触发 `timing_guard` 锁存 `LINE_STOP_FAULT` 并同步停止电机与电调负压。
  - **硬件寄存器根因定位**：读取片上 `FLASH->ACR (0x40022000) = 0x00000034`（`LATENCY = 4`），溯源 [`src/main.c`](src/main.c) `clock_init()` 误用 CMSIS 位掩码宏 `FLASH_ACR_LATENCY_2`（`0x04`，bit 2 = 4 等待周期）而非 HAL 常量 `FLASH_LATENCY_2`（`0x02` = 2 等待周期），导致 64 MHz 下所有 Flash 跳转与文字池读取遭受双倍等待周期惩罚；叠加软浮点路径中 128 处 `isfinite()`（每处展开为 `__aeabi_fcmpun` + `__aeabi_fcmpgt` 双调用）、157 处 `fminf`/`fmaxf`（每处 4 层嵌套 libm `__fpclassifyf` 调用）以及 `tilt_guard_update()` 每 2 ms 冗余的 `fast_inv_sqrtf`。
- **改动**（未放宽 `timing_guard` 2000 µs 预算）：
  - [`src/main.c`](src/main.c)：`clock_init()` 将 `FLASH_ACR_LATENCY_2`（`0x04`）修正为 `FLASH_LATENCY_2`（`0x02`，2 等待周期，反汇编核对写入 `0x12 = FLASH_ACR_PRFTBE | FLASH_LATENCY_2`）。
  - [`include/fast_math.h`](include/fast_math.h)、[`src/fast_math.c`](src/fast_math.c)：新增 IEEE-754 位精确整数实现 `fast_isfinitef()`（内联 2 条整数指令）与 `fast_fminf()`/`fast_fmaxf()`（无软浮点/libm 嵌套调用，兼容 NaN/±0/±Inf/次正规数），在 `STM32F1` 下覆盖 `isfinite`/`fminf`/`fmaxf`；将 `fast_inv_sqrtf()` 调整为 2 轮牛顿迭代（相对误差 `< 5e-6`）；在 [`src/pid.c`](src/pid.c)、[`src/speed_control.c`](src/speed_control.c)、[`src/esc.c`](src/esc.c)、[`src/gray_sensor.c`](src/gray_sensor.c)、[`src/motor.c`](src/motor.c)、[`src/motor_command.c`](src/motor_command.c) 引入 `fast_math.h`。
  - [`src/tilt_guard.c`](src/tilt_guard.c)：`baseline_valid` 路径改用 `raw_dot >= 0 && raw_dot^2 >= cos^2(40°) * mag_sq` 判定瞬时俯仰合格，省去每 2 ms 一次冗余 `fast_inv_sqrtf`，并在 `dot >= 1` / `<= -1` 时直接短路返回 `0°` / `180°`。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)：新增 `test_fast_math_primitives()` 验证 `fast_isfinitef`/`fast_fminf`/`fast_fmaxf` 全边界用例（NaN、±0、±Inf、次正规数）。
- **验证**：
  - 主机全量回归 `sh test/run_host_tests.sh` 退出码 `0`，全绿通过（含新增 `fast_math IEEE-754 isfinite/fminf/fmaxf edge cases` 与全部核心/决赛/16 路矩阵用例）；
  - ARM 交叉构建：默认 `pio run` `[SUCCESS]`（RAM `7,628 / 20,480 B (37.2%)`，Flash 降至 **`59,844 / 65,536 B (91.3%)`**，较修复前节省 **2,880 B**）；`-DPRESET_ROUTE_ENABLED=0` `[SUCCESS]`（RAM `7,560 B (36.9%)`，Flash `35,276 B (53.8%)`）；`arm-none-eabi-objdump` / `nm` 确认 `FLASH->ACR` 写入 `0x12`，ELF 中 `__aeabi_fcmpun` / newlib `fminf` / `fmaxf` / `__fpclassifyf` 均已归零，`SysTick_Handler (0x0800e018)` / `HardFault_Handler (0x0800e02a)` 独立于 `Default_Handler (0x0800e5a8)`。
  - 实车验证状态：尚未烧录更新后固件到开发板实车复测（待用户确认烧录后读 DAP 核对 `FLASH->ACR = 0x32` 与运行期 `task_overrun_peak_us`）。

### 比赛运行负压油门定稿回调至 `0.60`（`60%` / `1600 µs`）
- **实车测试依据**：继 `1800 µs` 实测负压过大后，经 `1500 µs` 与 `70%` 迭代调整，最终定稿至 **`60%`（`0.60f`，对应默认 `1000..2000 µs` 映射 `1600 µs`）**。
- **改动**：
  - [`include/motion_config.h`](include/motion_config.h)：将比赛路径模式下的 `ESC_PRECHARGE_THROTTLE`、`ESC_CRUISE_THROTTLE`、`ESC_BRAKE_THROTTLE`、`ESC_CORNER_THROTTLE` 统一设为 **`0.60f`**（`1600 µs`）；将纯巡线三档配置（`SPEED_PROFILE=1/2/3`）的 `PROFILE_ESC_CRUISE_THROTTLE` 调整为 **`0.60f / 0.70f / 0.80f`**（对应 `1600 / 1700 / 1800 µs`）。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_speed_profiles.c`](test/test_speed_profiles.c)：同步 `ESC_*_THROTTLE -> 1600U` 与 `PROFILE_ESC_CRUISE_THROTTLE`（`0.60f / 0.70f / 0.80f`）断言。
  - [`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：同步三档速度表与默认 `0.60`（`1600 µs`）负压参数说明。
- **验证**：
  - 主机全量回归 `sh test/run_host_tests.sh` 退出码 `0`（含 `test_lite_refactor` `esc=0.60`、`test_speed_profiles` 三档等全部主机用例）。
  - 默认交叉编译 `pio run` 通过（RAM `37.2%` `7628 B` / Flash `95.3%` `62448 B`），ELF 已核对 `line_follow_recommended_esc_throttle` / `main` 内 `0x3f19999a`（`0.60f`）及中断向量符号；隔离 `-DPRESET_ROUTE_ENABLED=0` 纯巡线构建通过（RAM `36.9%` `7560 B` / Flash `57.0%` `37336 B`）。
  - 实车状态：仅完成本地源码与固件编译，尚未烧录到开发板实车试跑。

### 比赛运行负压油门提高至 `0.80`（`1800 µs`）
- **实车测试依据**：用户实测 `1400 µs` 时电调一转一停，高于 `1400 µs` 后运转稳定。
- **改动**：
  - [`include/motion_config.h`](include/motion_config.h)：将比赛路径模式下的 `ESC_PRECHARGE_THROTTLE`、`ESC_CRUISE_THROTTLE`、`ESC_BRAKE_THROTTLE`、`ESC_CORNER_THROTTLE` 统一设为 **`0.80f`**（按默认 `1000..2000 µs` 映射即 **`1800 µs`**，确保 `3.0 s` 预增压及直道/刹车/弯道全程稳态运行于 `1800 µs`）；同时将纯巡线三档配置（`SPEED_PROFILE=1/2/3`）的 `PROFILE_ESC_CRUISE_THROTTLE` 从 `0.35 / 0.50 / 0.70` 提高至 **`0.80 / 0.85 / 0.90`**（对应 `1800 / 1850 / 1900 µs`），避免纯巡线直道回落至 `<= 1400 µs` 断续区间。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_speed_profiles.c`](test/test_speed_profiles.c)：补充 `ESC_*_THROTTLE -> 1800U` 脉宽映射断言并同步 `PROFILE_ESC_CRUISE_THROTTLE` 期望值。
  - [`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：同步三档速度表与默认 `1800 µs` 负压参数说明。
- **验证与边界**：
  - 主机全量回归：`sh test/run_host_tests.sh` 端到端全绿 PASS（退出码 `0`）；
  - ARM 交叉构建：默认 `pio run`（`PRESET_ROUTE_ENABLED=1, ESC_ENABLED=1`）`[SUCCESS]`（RAM `7,628 / 20,480 B (37.2%)`，Flash `62,448 / 65,536 B (95.3%)`）；`-DPRESET_ROUTE_ENABLED=0` `[SUCCESS]`（RAM `7,560 B (36.9%)`，Flash `37,336 B (57.0%)`）；`arm-none-eabi-nm` 确认 `SysTick_Handler (0x0800e8c4)`、`HardFault_Handler (0x0800e8d6)` 独立于 `Default_Handler (0x0800efd4)`；
  - 实车验证状态：尚未将更新后固件烧录至主板实车运行。

### 电调信号线由 `PB11` 切换为未使用引脚 `PA15 / TIM2_CH1`（A15 载板 `J18`）
- **改动**：
  - [`include/board_config.h`](include/board_config.h)、[`include/esc.h`](include/esc.h)、[`include/motion_config.h`](include/motion_config.h)：将无刷负压风扇电调 PWM 引脚由 `PB11 / TIM2_CH4` 改回未使用引脚 **`PA15 / TIM2_CH1`**（`ESC_PWM_PORT = GPIOA`、`ESC_PWM_PIN = GPIO_PIN_15`、`ESC_PWM_CHANNEL = TIM_CHANNEL_1`），释放 `PB11` 不再占用；对应 A15 载板（[`PCB design/stm32PCB.epro2`](PCB%20design/stm32PCB.epro2)）专设电调接口 `J18`（`PWM G` / `PA15` + `GND`）及板载 `10 kΩ` 下拉电阻 `R5`（亦引出至 `J11.9`）。
  - [`src/esc.c`](src/esc.c)：`esc_safe_gpio_init()` 上电先使能 `AFIO`/`GPIOA` 并调用 `__HAL_AFIO_REMAP_SWJ_NOJTAG()` 释放 `PA15 (JTDI)`（保留 SWD `PA13/PA14`）、预装低电平再切推挽输出；`esc_init()` 先配置 `__HAL_AFIO_REMAP_TIM2_PARTIAL_1()`（`TIM2_CH1 -> PA15`，不触碰 `PB10` 按键与 `PB11`）再执行 `__HAL_AFIO_REMAP_SWJ_NOJTAG()`，并在 `TIM2_CH1` 启动输出 `ESC_IDLE_US` 后再将 `PA15` 切为复用推挽输出，消除切换瞬间毛刺。
  - [`tools/esc_test.sh`](tools/esc_test.sh)：将寄存器校验与脉宽注入同步至 `TIM2_CH1 (PA15)`（`CCMR1` `0x40000018`、`CCER` `0x40000020`、`CCR1` `0x40000034` 及 `AFIO_MAPR & 0x300 == 0x100`）。
  - [`test/fakes/stm32f1xx_hal.h`](test/fakes/stm32f1xx_hal.h)、[`test/test_esc_hal.c`](test/test_esc_hal.c)、[`test/run_lite_tests.sh`](test/run_lite_tests.sh)：新增 `test_esc_hal.c` 主机 HAL 假件回归，验证 `PA15/TIM2_CH1` 引脚定义、AFIO 重映射顺序、上电低电平预装、定时器失败保护与 `400 Hz / 50 Hz × ESC_BIDIRECTIONAL=0/1 × ESC_ENABLED=0/1` 脉宽输出。
  - [`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：同步更新接线说明、结构图与规则。
- **验证与边界**：
  - 主机全量回归：`sh test/run_host_tests.sh`（含新增 `test_esc_hal.c` 3 组配置及全部核心套件）端到端全绿 PASS（退出码 `0`）；
  - 在线测试脚本验证：`sh -n tools/esc_test.sh` 与 OpenOCD 0.12.0 `adapter driver dummy` 假件测试（覆盖 `400 Hz + 08% + SIGINT`、`MAPR=0x202` 旧引脚拦截、`MOTOR_STBY` 高电平拦截、`CCR1=1500` 双向拦截与 `50 Hz ARR=19999 + SIGTERM`）全部 PASS；
  - ARM 交叉构建：默认 `pio run`（`PRESET_ROUTE_ENABLED=1, ESC_ENABLED=1, GRAY_BUS_MODE=3`）`[SUCCESS]`（RAM `7,628 / 20,480 B (37.2%)`，Flash `62,628 / 65,536 B (95.6%)`）；`-DPRESET_ROUTE_ENABLED=0`（Flash `37,396 B / 57.1%`、RAM `7,560 B / 36.9%`）、`-DESC_ENABLED=0`（Flash `61,836 B / 94.4%`、RAM `7,628 B / 37.2%`）及 `-DGRAY_BUS_MODE=0`（Flash `62,200 B / 94.9%`、RAM `7,588 B / 37.1%`）均 `[SUCCESS]`；`arm-none-eabi-nm` 与 `arm-none-eabi-objdump` 核对 `SysTick_Handler (0x0800e978)`、`HardFault_Handler (0x0800e98a)` 独立于 `Default_Handler (0x0800f088)`，且 `esc_safe_gpio_init` / `esc_init` 汇编指令顺序与寄存器掩码符合预期；
  - 实车验证状态：尚未烧录、复位或上电实车/电调验证（若电调线未接在内置 `R5` 的 A15 `J18` 接口而使用排针，须外接 `10 kΩ` 下拉电阻到 `GND`）。

### 修复电调在线测试脚本 `tools/esc_test.sh` 无法启动与 `Ctrl+C` 停止阻塞
- **实车只读 DAP 证据**（未烧录/未复位/未驱动电机）：
  - 读取连接在 `CH570RF0002` 上 STM32 的外设寄存器：`TIM2 CR1=0x00000001`、`PSC=63`、`ARR=2499`（400 Hz）、`CCR4=1000`、`CCER=0x00001000`、`CCMR2=0x00006800`、`AFIO_MAPR=0x00000202`（`TIM2_PARTIAL_2`）、`GPIOB_CRH=0x2222b8ff`、`RCC_APB1ENR=0x00200007`；硬件已按 `400 Hz / 1000 µs` 输出使 BLHeli_S 电调正常唱歌解锁。
- **根因**：
  1. `tools/esc_test.sh` 仍沿用旧 50 Hz 周期硬编码校验 `$arr != 19999`，导致在当前 `ESC_PWM_HZ = 400U`（`ARR = 2499`）固件下必报 `ABORT: TIM2 未就绪` 而无法启动；
  2. OpenOCD 0.12.0 在 `-c` Tcl `while {1}` 循环内会忽略 `SIGTERM`，原 `cleanup()` 调用 `kill "$PID"` 后 `wait "$PID"` 会永久阻塞；且早退 `ABORT` 时 OpenOCD 先 `shutdown` 再 `exit 1` 会返回 `0` 并误触发 `cleanup()` 假提示 `已停止`。
- **改动**：
  - [`tools/esc_test.sh`](tools/esc_test.sh)：
    - 放宽并补全 `TIM2_CH4(PB11)` 就绪校验：`CR1 & 1 == 1`、`PSC == 63`（1 µs/tick）、`CCER & 0x3000 == 0x1000`、`CCMR2 & 0x7300 == 0x6000`、`AFIO_MAPR & 0x300 == 0x200`（`PB11` 复用）、`ARR ∈ [2100, 20000]` 且 `ARR > target`（同时兼容 400 Hz `ARR=2499` 与 50 Hz `ARR=19999`）；新增 `MOTOR_STBY (PB5)` 低电平停机校验与 `CCR4 == 1500` 双向固件防误触保护；
    - 使用退出标志文件 `STOP_FLAG` 让单次 OpenOCD 会话在 `Ctrl+C`（`INT`/`TERM`）时于 100 ms 内跳出循环并写入 `CCR4=1000`、喂 IWDG、`resume` 与 `shutdown`（超 2 s 才强杀兜底），并用 `RUN_FLAG` + `shutdown error` 区分早退与运行期停止，同时禁用默认 3333/4444/6666 端口避免冲突；修复 `${OPENOCD_RC}` 与前导 `0` 百分比（如 `08%`）在 POSIX `sh` 中的解析问题。
  - [`README.md`](README.md)：在 D 节补充 `sh tools/esc_test.sh` 自查说明。
- **验证**：
  - 语法与 OpenOCD 假件回归：`sh -n tools/esc_test.sh`、非法参数校验、`adapter driver dummy` 假件测试（覆盖 400 Hz `ARR=2499` + `08%` + `SIGINT`、50 Hz `ARR=19999` + `SIGTERM`、非法 `ARR` / 双向 `1500` / `MOTOR_STBY` 高电平 / 探针失败早退）全部 PASS；
  - 主机全量回归：`sh test/run_host_tests.sh`（含 `BLACKBOX_LOG_ENABLED=0`）全绿 PASS（退出码 `0`）；
  - ARM 交叉构建：`pio run` `[SUCCESS]`（RAM `7,628 / 20,480 B (37.2%)`，Flash `62,576 / 65,536 B (95.5%)`，`SysTick_Handler (0x0800e944)` 与 `HardFault_Handler (0x0800e956)` 独立于 `Default_Handler (0x0800f054)`）；
  - 实车验证状态：仅做只读 DAP 寄存器核对，尚未运行实车风扇驱动。

### 新增黑匣子运行日志开关（`BLACKBOX_LOG_ENABLED`，默认 `1`）
- **改动**：
  - [`include/control_config.h`](include/control_config.h)：新增编译期开关 `BLACKBOX_LOG_ENABLED`（默认 `1`，可置 `0` 或 `-DBLACKBOX_LOG_ENABLED=0` 覆盖）。
  - [`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c)、[`include/main.h`](include/main.h)、[`src/main.c`](src/main.c)：当 `BLACKBOX_LOG_ENABLED == 0` 时，停用并裁除黑匣子记录结构与运行时写入/拷贝（`navigation_trace` 64 帧控制环缓冲、`turn_trace` 32 帧转弯环缓冲、`turn_exit[2]`、`stop_snapshot` 及 `auto_resume_snapshot`），并新增 `g_diagnostics.blackbox_log_enabled` 诊断开关标识；实时控制与基础遥测不受影响。
  - [`test/run_lite_tests.sh`](test/run_lite_tests.sh)：新增 `-DBLACKBOX_LOG_ENABLED=0` 回归用例。
  - [`README.md`](README.md)：补充 `BLACKBOX_LOG_ENABLED` 配置与诊断说明。
- **验证与实测对比**：
  - 主机回归：`sh test/run_lite_tests.sh`（覆盖 `BLACKBOX_LOG_ENABLED=1` 与 `0`）及 `sh test/run_host_tests.sh` 全绿通过（exit code 0）。
  - 默认构建 `pio run`（`BLACKBOX_LOG_ENABLED=1, ESC_ENABLED=0`）：RAM `7,628 / 20,480 B (37.2%)`，Flash `61,784 / 65,536 B (94.3%)`；`arm-none-eabi-nm` 确认 `SysTick_Handler (0x0800e62c)`、`HardFault_Handler (0x0800e63e)` 独立于 `Default_Handler (0x0800ed3c)`。
  - 关闭黑匣子 `PLATFORMIO_BUILD_FLAGS="-DBLACKBOX_LOG_ENABLED=0" pio run`：`[SUCCESS]`，RAM 降至 **`2,392 / 20,480 B (11.7%)`**（节省 **`5,236 B`**），Flash 降至 **`60,384 / 65,536 B (92.1%)`**（节省 **`1,400 B`**）。
  - 关闭黑匣子 + 开负压 `PLATFORMIO_BUILD_FLAGS="-DBLACKBOX_LOG_ENABLED=0 -DESC_ENABLED=1" pio run`：`[SUCCESS]`，RAM `2,392 / 20,480 B (11.7%)`，Flash `61,208 / 65,536 B (93.4%)`。
  - `git diff --check` 退出码 `0`。
  - 实车验证状态：尚未烧录、复位或上电实车验证。

### 按决赛赛道特征简化路径模式巡线（裁剪大圆弧前瞻与急弯盲搜/偏置线索）
- **改动**：
  - [`src/line_follow.c`](src/line_follow.c)：在 `PRESET_ROUTE_ENABLED=1` 路径模式下，将直道大圆弧前瞻曲率前馈（`steer_line_preview_curvature`）与已停用但仍驻留的急弯盲搜/单侧偏置线索（`steer_corner_cue_direction`、`pure_corner_dir`、`opposite_search_edge`、`passing_corner_escape`、`pure_corner_overturned`）整体移入 `#if !PRESET_ROUTE_ENABLED` 仅服务纯巡线模式。
  - 保留项：保留 `gray_classify()` 2 区域连续性与 `gray_select_fork_position()`、`route_side_dash_keep_dir()` 与 Row 27 同侧虚线 L 角过滤（服务 U 型槽三边平行虚线与 U 型阶梯 60 cm 虚线缺口直冲），保留 `FLOOR_SEAM_FILTER_ENABLED` 编译开关（默认已为 `0`，不占默认固件 Flash）以及 `PRESET_ROUTE_ENABLED=0` 纯巡线全部逻辑。
- **验证与实测对比**：
  - 默认构建 `pio run`（`PRESET_ROUTE_ENABLED=1, ESC_ENABLED=0`）：Flash 从 `62,588 B (95.5%)` 进一步降至 **`61,776 / 65,536 B (94.3%)`**（再减 **`812 B`**，剩余 `3,760 B`），RAM `7,628 / 20,480 B (37.2%)`；`arm-none-eabi-nm` 确认 `steer_line_preview_curvature` 与 `steer_corner_cue_direction` 已从 `firmware.elf` 裁剪，且 `SysTick_Handler (0x0800e624)`、`HardFault_Handler (0x0800e636)` 独立于 `Default_Handler (0x0800ed34)`。
  - 决赛路径 + 开负压 `PLATFORMIO_BUILD_FLAGS="-DESC_ENABLED=1" pio run`：`[SUCCESS]`，Flash **`62,576 / 65,536 B (95.5%)`**（剩余 `2,960 B`），RAM `7,628 B (37.2%)`。
  - 纯巡线模式 `PLATFORMIO_BUILD_FLAGS="-DPRESET_ROUTE_ENABLED=0" pio run`：`[SUCCESS]`，Flash `36,660 / 65,536 B (55.9%)`，RAM `7,560 B (36.9%)`。
  - 主机回归：`sh test/run_host_tests.sh` 端到端全绿通过（exit code 0）；`git diff --check` 退出码 `0`。
  - 实车验证状态：尚未烧录、复位或上电实车验证。

### 优化降低 Flash 占用（回收 `2,672 B`，支持决赛路径同时开启 `ESC_ENABLED=1`）
- **改动**：
  - [`src/main.c`](src/main.c)：`clock_init()` 改为 CMSIS 寄存器直写（HSI/2 × PLL16 = 64 MHz、AHB=1、APB1=2、APB2=1、`FLASH_ACR_PRFTBE | LATENCY_2`，全等待带 `50000U` 超时保护 + `HAL_InitTick`），移除 `HAL_RCC_OscConfig` / `HAL_RCC_ClockConfig` 体积开销。
  - [`src/gray_driver.c`](src/gray_driver.c)：`GRAY_BUS_ADC` 模式在 `STM32F1` 下将 `gray_driver_init()` 的 ADC1 时钟分频、单通道规则序列、`13.5` 周期采样与上电校准改为 CMSIS 直写（带 `50000U` 超时保护），移除 `HAL_ADC_Init` / `HAL_ADCEx_Calibration_Start` / `HAL_ADC_ConfigChannel` / `HAL_RCCEx_PeriphCLKConfig` 开销并节省 `s_gray_adc` RAM；主机测试（`#else`）保留 HAL 接口假件兼容。
  - [`include/fast_math.h`](include/fast_math.h)、[`src/fast_math.c`](src/fast_math.c)：`STM32F1` 下将 `fast_wrap_rad()` 改为非内联函数减少多处内联膨胀，主机分支保留 `static inline`。
- **验证与实测对比**：
  - 默认构建 `pio run`（`PRESET_ROUTE_ENABLED=1, ESC_ENABLED=0`）：Flash 由 **`65,260 B (99.6%)`** 降至 **`62,588 B (95.5%)`**（节省 **`2,672 B`**，剩余 `2,948 B`），RAM 由 `7,680 B (37.5%)` 降至 `7,628 B (37.2%)`；`arm-none-eabi-nm` 确认 `SysTick_Handler (0x0800e950)`、`HardFault_Handler (0x0800e962)` 独立于 `Default_Handler (0x0800f060)`。
  - 决赛路径 + 开负压 `PLATFORMIO_BUILD_FLAGS="-DESC_ENABLED=1" pio run`：由原先溢出 `800 B` 变为 **`[SUCCESS]`**，Flash **`63,384 / 65,536 B (96.7%)`**（剩余 `2,152 B`）、RAM `7,628 B (37.2%)`。
  - 主机回归：`sh test/run_host_tests.sh` 全绿通过（exit code 0，含 `test_gray_16ch` ADC 假件测试）；`git diff --check` 退出码 `0`。
  - 实车验证状态：尚未烧录、复位或上电实车验证（建议首次烧录后确认 64 MHz 时钟、ADC 采样及 500 Hz 周期正常）。

### 发车负压预启动时间调整为 `3.0 s`（`ESC_PRECHARGE_TIME_S = 3.0f`）
- **改动**：
  - [`include/motion_config.h`](include/motion_config.h)：将 `ESC_PRECHARGE_TIME_S` 由 `0.25f` 改为 `3.0f` 并同步注释；开启 `ESC_ENABLED=1` 后，收到发车信号（无线 `g_control_request` 立即进入；物理按键 `PB10` 先经 `START_DELAY_MS = 5000U` 倒计时）先按 `ESC_PRECHARGE_THROTTLE` 预启动负压 `3.0 s`，待 `precharge_done` 置位后再放行车轮出发。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)：更新 `test_esc_ramp_and_interlock()` 以验证 `ESC_PRECHARGE_TIME_S == 3.0f` 及 2998 ms 未就绪 / 3002 ms 就绪切换。
  - [`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：同步更新预启动时长说明。
- **验证与边界**：
  - 主机回归：`sh test/run_lite_tests.sh` 与 `sh test/run_host_tests.sh` 均全绿通过（exit code 0）。
  - ARM 交叉构建：默认 `pio run`（`ESC_ENABLED=0`）`[SUCCESS]`（RAM `7,680 / 20,480 B (37.5%)`，Flash `65,260 / 65,536 B (99.6%)`）；纯巡线开负压 `PLATFORMIO_BUILD_FLAGS="-DPRESET_ROUTE_ENABLED=0 -DESC_ENABLED=1" pio run` `[SUCCESS]`（RAM `7,608 / 20,480 B (37.1%)`，Flash `39,832 / 65,536 B (60.8%)`）。注：直接对默认决赛路径（`PRESET_ROUTE_ENABLED=1`）叠加 `-DESC_ENABLED=1` 会因既有 Flash 余量仅 276 B 而溢出 `800 bytes`。
  - 实车验证状态：尚未烧录、复位或接电调/电机验证。

### 电调切换为 8 位 BLHeli_S 架构（固定单向，`ESC_BIDIRECTIONAL=0`）
- **改动**：
  - [`include/board_config.h`](include/board_config.h)：将默认 `ESC_BIDIRECTIONAL` 由 `1` 改为 `0`（使 `ESC_IDLE_US` 默认等于 `ESC_MIN_US = 1000U`，`ESC_MAX_US = 2000U`，保留 `-DESC_BIDIRECTIONAL=1` 兼容覆盖），并将硬件型号与接线注释更新为 8 位 BLHeli_S 架构固定单向电调（`PB11` 信号、`GND` 共地、若带 BEC +5 V 红线不接；反风向对调任意两相线或 BLHeliSuite 改向）。
  - [`include/esc.h`](include/esc.h)、[`src/esc.c`](src/esc.c)、[`include/motion_config.h`](include/motion_config.h)：同步更新解锁/停转零油门脉宽注释为 BLHeli_S 单向默认 `1000 us`（可选双向 `1500 us`）。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_motor_hal.c`](test/test_motor_hal.c)：补充单向 `1000~2000 us` 越界/NaN 映射用例并增加默认编译期宏断言（`ESC_BIDIRECTIONAL == 0 && ESC_IDLE_US == 1000U && ESC_MAX_US == 2000U`）。
  - [`README.md`](README.md)、[`AGENTS.md`](AGENTS.md)：同步更新硬件选型、接线、解锁验证与配置说明。
- **验证**：
  - 源码/文档检索：`rg -n -i "am32" include src test README.md AGENTS.md` 无残留命中。
  - 主机回归：`sh test/run_host_tests.sh` 端到端全绿通过（exit code 0）。
  - ARM 交叉构建：`pio run`（`genericSTM32F103C8`）`[SUCCESS]`，RAM `7,680 / 20,480 B (37.5%)`、Flash `65,260 / 65,536 B (99.6%)`。
  - 实车验证状态：尚未烧录、复位或上电驱动电机/风扇验证。

## 2026-12-09

### DAP 实车诊断修复第 27 行同侧虚线提前误转（收紧为单区连续 `>=9` 路覆盖最外 2 路实线 L 角）
- **实车只读 DAP 证据**（片上 Flash 与本地 `firmware.bin` 65,516 B SHA256 `225de9d8...c135` `IDENTICAL`，Track A 34 步固件）：
  - 第 27 行门禁提前至 `107 cm`（`segment_length_cm = 130.00f`）后，在 `v140_top` 前门禁区内提前触发了 `+89.95°` 右转，出弯平行偏离进入第 28 行并满 `30.03 cm` 触发 `LINE_STOP_LOST`。
- **根因**：原 `same_side_dash` 过滤条件仅要求 `white_count >= 7` 且 `(line_mask & 0xC000) != 0`（未要求单区无缝且同时覆盖最外 2 路），当右侧虚线落入最外通道（bits `13..15`）且与实线间仅 0~1 路裂口时总白路达 `7~8` 路，在门禁区内提前误触发第 27 行右转。
- **改动**：
  - [`src/route.c`](src/route.c) 与外部仿真器 [`route.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/route.ts) 1:1 同步：对同侧虚线行（Row 27：`RIGHT` 且 `keep_dir < 0` 或 `LEFT` 且 `keep_dir > 0`），真实 90° 实线 L 折角须满足**单区无断缝（`region_count == 1`）+ 宽 `>= 9` 路（`7.2 cm`）+ 覆盖目标侧最外 2 路（`(line_mask & far_target_mask) == far_target_mask`）**，彻底过滤 7~8 路并线或单路裂口虚线，同时保留 `keep_line_end`（`113 cm` 后纯 L 折角脱线兜底）。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c)：扩展 Row 27 同侧虚线负例（`0x3F80` 7 路并线、`0xFF00` 8 路达最外路、`0xF780` 1 路裂口 8 路均拒绝），验证 `0xFFC0` 10 路实线 L 角与 `keep_line_end` 均稳定触发。
- **验证**：
  - 主机测试：`sh test/run_finals_routes_tests.sh` 全绿 PASS（6 方案 + 34 行严格镜像）；`git diff --check` 零错误。
  - ARM 交叉构建：Track A 与 Track B 构建均 `[SUCCESS]`，Flash `65,248 / 65,536 B (99.6%)`、RAM `7,680 B (37.5%)`，`SysTick_Handler (0x0800f380)` / `HardFault_Handler (0x0800f392)` 独立于 `Default_Handler (0x0800fa90)`。
  - 2D 物理仿真：`npm test` 全绿（6 套方案 `33.15–33.26 s`、`0` 次恢复、`18/18` 九宫格、A↔B 严格对称）；`npm run build` 成功。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机或实车复测。

### 提速优化：末段长直线全速冲线、丢线后停车（`ROUTE_STOP_SPRINT`）
- **改动**：
  - [`include/route.h`](include/route.h)：新增 `ROUTE_STOP_SPRINT(len, cruise)` 宏（`action = STOP`, `turn_speed = cruise`, `turn_approach_cm = 5.0f`）与 `route_is_stop_sprint()` 判定接口；传统 `ROUTE_STOP(len, cruise, stop_spd)`（`turn_approach_cm == 0`）语义保持完全不变。
  - [`src/route.c`](src/route.c)：单轮 `ROUTE_STOP_SPRINT` 行不再于终点 T 杠提前停车，跳过路口确认与 `ROUTE_BRAKING`，到达段距门禁后持续直冲越过终点横线，直至连续丢线（`GRAY_NONE` 满 `LINE_CONFIRM_SAMPLES` 帧且位移 `>= 5.0 cm`）方触发 `ROUTE_FINISHED`（`LINE_STOP_ROUTE_COMPLETE`）；为 `accept_target` 补充 `__attribute__((noinline))` 控制 `-O2` 下 Flash 占用。
  - [`src/line_follow.c`](src/line_follow.c)：`ROUTE_STOP_SPRINT` 跳过末段弯前制动包络（`braking_active = false`），且 `LINE_GAP_HOLD` 跨越终点横线（`GRAY_AMBIGUOUS`）及冲出终点进入 `GRAY_NONE` 期间均保持 `base_speed` 全速直行（不压至 `AMBIGUOUS_SPEED_CM_S` / `HOLD_SPEED_CM_S`）；若门禁前意外脱线仍由既有 `LINE_STOP_LOST` 有界保护停车。
  - [`src/route_table.c`](src/route_table.c)：全 6 套决赛方案（A/B × `138/349/248` 严格镜像）末行（`ret_R -> ret_L`，`720.29 cm` 长直线）由 `ROUTE_STOP(680.00f, 240, 50.0f)` 改为 `ROUTE_STOP_SPRINT(680.00f, 240)`。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) & [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)：新增 `test_final_straight_sprint_stop_on_loss()`（覆盖 240 cm/s 全速无制动、忽略 2 cm 接缝与 `0xFFFF` 终点 T 杠、过线丢线 `LINE_STOP_ROUTE_COMPLETE` 完赛以及门禁前脱线 `LINE_STOP_LOST` 保护），并同步 34 行镜像校验表。
- **验证**：
  - 主机回归：`sh test/run_finals_routes_tests.sh`（7 套方案 + 34 行镜像）与 `sh test/run_host_tests.sh` 全绿通过。
  - ARM 交叉构建：`pio run` `[SUCCESS]`（RAM `7,680 / 20,480 B (37.5%)`，Flash `65,240 / 65,536 B (99.5%)`）。
  - 实车验证状态：尚未烧录或实车复测。

### DAP 实车诊断修复八字环岛出环转向不足与仿真图外侧斜边偏差（`L5 ±78°` / `L4->ret_R 54 cm ±66°` + `ins_gap_frame`）
- **实车只读 DAP 证据**（片上 Flash 与本地 `firmware.bin` 65,084 B SHA256 `c25f072c...e164` `IDENTICAL`，Track A 34 步固件）：
  - 停车现场：`stop_reason = LINE_STOP_LOST`，`state_before_stop = LINE_GAP_HOLD`，`route_index = 33`（终点直道），`route_progress_cm = 30.04 cm`（`d = 1822.71 cm`，`origin = 1792.67 cm`，全程 `mask = 0x0000`）。
  - 回溯第 31~32 行：`L5`（第 31 行）于 `arc_confirm_cm = 1705.85` 确认并右转 `+70.88°` 进入第 32 行（`entry_heading = 9.8313 rad`，世界航向 `113.3°`）；第 32 行 `ins_straight_push` 全程未触发 `ins_line_hit`，而是走满 `48.00 cm` 兜底（`turn_approach_cm = 0.5 cm`，`search_origin_cm = 1775.26`）才在终点长直道南侧空白区原地右转 `+70.89°`（世界航向 `184.2°`），进入第 33 行后平行偏离长直道 `30 cm` 丢线停车。
- **根因**：
  1. **仿真赛道几何偏差**：实赛八字环岛外侧斜边 `L5 -> L4`（及上环对称边 `U4 -> U5`）相对竖直内收约 `24°~26°`（落点在 `L4` 左侧约 `8 cm` 处），而非正五边形 `18°`（`72°`）；原第 31 行仅转 `±72°` 导致出 `L5` 角度偏小、航迹紧贴 `15 cm` 竖直出口 `L4 -> ret_R`；
  2. **`ins_straight_push` 仅认 `GRAY_NONE` 过严**：16 路探头宽 `12 cm`（对 `2.5 cm` 线可视半径 `7.25 cm`），当航迹贴近 `L4 -> ret_R` 时竖直出口始终留在探头右缘，`ins_gap_samples` 无法累满 `3` 帧导致跨过 `ret_R -> ret_L` 长直道时被忽略，直冲满 `48 cm` 才在长直道外侧触发 `ap = 0.5 cm` 兜底转向。
- **改动**：
  - 仿真器 [`finals_2026.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/track/finals_2026.ts)：修正 `fig8_l_45` / `fig8_u_45` 内收落点（`U5_in` / `L4_in` 位于 `U3_x + 17.0 cm`，较 `U5/L4` 内收 `8 cm`，匹配实拍图），A/B 严格镜像并同步 `FINALS_2026_ROUTE_C`；
  - [`src/route_table.c`](src/route_table.c)（全 6 套方案 A/B × `138/349/248` 严格镜像）：第 31 行 `L5` 转向角 `±72° -> ±78°`；第 32 行 `L5->L4->ret_R` 调为 `54.00 cm / ±66°`（门禁 `31 cm` 避开底边横线，总转角 `78°+66°=144°` 保持对齐 `180°`，出环探头较 `L4` 净空由 `8.4 cm` 增至 `15.9 cm`）；第 33 行 `ROUTE_STOP` `700.00 -> 680.00 cm`（门禁 `657 cm` 适配内收后提前入直道落点）；
  - [`src/route.c`](src/route.c) 与仿真器 [`route.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/route.ts)：`ins_straight_push` 跨隙判据由仅认 `GRAY_NONE` 扩展为 `ins_gap_frame`（`GRAY_NONE` 或仅外侧边缘残余竖直出口窄线 `|pos|>=4.0 && wc<=4` / 8 路 `<=2`），避免贴近竖直出口时 `ins_gap_samples` 无法累满而漏捕长直道；并将命中终点长直道后的直行接近距由 `15.0 cm` 缩短至 **`7.0 cm`**（扣除 `66°` 枢轴弧线自身约 `8~10 cm` 前冲量，消除实车冲过长直道南侧无法回线的问题）；
  - [`test/test_finals_routes.c`](test/test_finals_routes.c)：同步更新第 31/32 行镜像、段距与 `7.0 cm` 接近距断言。
- **验证**：
  - 2D 物理仿真：`npm test` 全绿（6 套方案 `32.59–32.82 s`、`18/18` 九宫格、A↔B 严格对称，出弯落点 `dy_ret = -2.55 cm` 预留实车惯性滑移余量）；`npm run build` 成功。
  - ARM 交叉构建：`pio run` `[SUCCESS]`（RAM `7,680 B (37.5%)`，Flash `64,908 / 65,536 B (99.0%)`）。
  - 主机回归：`sh test/run_host_tests.sh` 全绿通过；`git diff --check` 零错误。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机或实车复测。

### DAP 实车诊断修复第 27 行（`v140_top`）门禁偏晚导致转弯延迟与平行偏离
- **实车只读 DAP 证据**（片上 Flash 与本地 `firmware.bin` 65,084 B SHA256 `bfaee160...24b9` `IDENTICAL`，Track A 34 步固件）：
  - 第 25/26 行稳定通过，第 27 行（`v140_bot -> v140_top`）成功完成 `+89.83°` 右转进入第 28 行，但随后 `pose_axle = (695.59, 47.42)`（较 CAD `v140_top.y = 65.0` 偏北 **`17.6 cm`**，平行于 `v140_top -> U0`），满 `30.14 cm` 触发 `LINE_STOP_LOST`；`navigation_warning = ROUTE_FAILURE_BRAKE_DISTANCE`。
- **根因**：`v140_bot -> v140_top` 物理长 `140 cm`，出 `v140_bot` 圆弧重锚后至 `17 cm` 前置探头抵达 `v140_top` 的实际轴行进距约 **`117 cm`**；原第 27 行 `segment_length_cm = 145.00f`（旧值为补偿仿真打滑虚增里程）导致门禁开在 `145 - 23 = 122 cm`（晚于实车真实 `v140_top` 约 `5 cm`），实车经过 `v140_top` 折角时被门禁前屏蔽，冲过角点至 `145 - 17 = 128 cm` 才由 `keep_line_end` 兜底触发右转，造成转弯整体延迟 `~17 cm` 并平行偏离出弯直道。
- **改动**：
  - [`src/route_table.c`](src/route_table.c)（全 6 套方案 A/B × `138/349/248` 严格镜像）与外部仿真器 [`finals_2026.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/track/finals_2026.ts) 1:1 同步：
    - 第 27 行 `v140_bot -> v140_top` `segment_length_cm` 由 `145.00f` 调至 **`130.00f`**（门禁提前至 `107.0 cm`，较实车 `117 cm` 提前 `10 cm` 开闸，同时提前制动包络消除 `ROUTE_FAILURE_BRAKE_DISTANCE`）；
    - 第 26 行 `jog_L_bot -> v140_bot` `segment_length_cm` 由 `82.00f` 调至 **`76.00f`**（门禁提前至 `53.0 cm`，为实车 `~64.4 cm` 行进距保留 `11.4 cm` 裕量）。
- **验证**：
  - 主机测试：`sh test/run_finals_routes_tests.sh` 全绿 PASS（6 方案 + 34 行严格镜像）；`git diff --check` 零错误。
  - ARM 交叉构建：默认 Track A `pio run`（RAM `7,680 B (37.5%)`，Flash `64,808 / 65,536 B (98.9%)`，`SysTick_Handler (0x0800f1c8)` / `HardFault_Handler (0x0800f1da)` 独立于 `Default_Handler (0x0800f8d8)`）与 Track B 构建均 `[SUCCESS]`。
  - 2D 物理仿真：`npm test` 全绿（6 套方案 `32.88–32.98 s`、`0` 次恢复、`18/18` 九宫格、A↔B 严格对称）；`npm run build` 成功。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机或实车复测。

### DAP 实车诊断修复旁侧虚线拉偏与尽头直角漏转（`ROUTE_ARC_*_KEEP` 守实线 + L 角兜底）
- **实车只读 DAP 证据**（片上 Flash 与本地 `firmware.bin` 65,524 B SHA256 `a758f9aa...2b63` `IDENTICAL`，Track A 34 步固件）：
  - 第 25/26 行均已顺利通过，停于第 27 行（`v140_bot -> v140_top` 140 cm 竖直段）：`stop_snapshot.reason = LINE_STOP_LOST`，`state_before_stop = LINE_GAP_HOLD`，`route_progress_cm = 152.01 cm`（越过 `v140_top` 约 `12 cm`），`clear_progress_cm = 32.65 cm`，`search_pending = true`，`junctions_seen = 4`（门禁前被虚线并线误计 4 次过口），`have_approach_center = false`，`candidate_reject = JUNCTION_REJECT_HISTORY`，位姿 `pose_axle = (643.64, 17.35)`。
- **根因**：实车场地旁侧虚线紧贴实线，在 16 路传感器上频繁与实线合并为单区加宽白块（`5~8` 路），导致：(1) 外环按整块质心被拉向虚线侧并偏离实线（`119.36 cm` 起失线）；(2) 门禁开启前误计 `passing_junction` 并清空 `have_approach_center`，到达 `v140_top` 纯 90° L 折角时因 `JUNCTION_REJECT_HISTORY` 或已偏离而漏转。
- **改动**：
  - [`include/route.h`](include/route.h) / [`src/route_table.c`](src/route_table.c)：新增 `ROUTE_ARC_LEFT_KEEP` / `ROUTE_ARC_RIGHT_KEEP` 宏（复用 `angle_deg` 编码守实线方向：`-1` 守左 / `+1` 守右），全 6 套方案第 25~27 行（`80 / 87.4 / 140 cm`）按 A `-1` / B `+1` 严格镜像配置。
  - [`src/line_follow.c`](src/line_follow.c)：`ROUTE_FOLLOW` 期间对 `keep_bias != 0` 行复用 `gray_select_fork_position(mask, keep_bias)`——双区时恒选实线侧区域、单区并线加宽时恒取实线侧最外 2 路质心，彻底杜绝虚线拉偏与跌入 `LINE_GAP_HOLD`；同时为 `PRESET_ROUTE_ENABLED=1` 隔离永不触发的 `pure_corner_searching` 死代码分支以释放 Flash 余量。
  - [`src/route.c`](src/route.c)：`keep_dir != 0` 行在门禁开启前屏蔽 `passing_junction` 误计数；同侧虚线行（Row 27）要求真实 90° L 折角延伸至目标侧最外 2 路且宽 `>=7` 路；到达探头偏移后（`d - origin >= segment_length - GRAY_FORWARD_OFFSET_CM`）若越过纯 L 折角进入 `GRAY_NONE`，由 `keep_line_end` 兜底触发目标 90° 转向。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) / [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)：新增分离+并线虚线零右偏闭环测试与 Row 27 同侧贴边虚线过滤 / `keep_line_end` 折角触发回归；外部仿真器 `/Users/zhendong/Documents/stm32car_simulator` 1:1 同步。
- **验证**：
  - 主机全量回归：`sh test/run_host_tests.sh` 全绿 PASS；`git diff --check` 零错误。
  - ARM 交叉构建：默认 `pio run`（Flash `64,808 / 65,536 B (98.9%)`，RAM `7,680 B (37.5%)`，`SysTick_Handler (0x0800f1c8)` / `HardFault_Handler (0x0800f1da)` 独立于 `Default_Handler (0x0800f8d8)`）与 Track B 构建均 `[SUCCESS]`。
  - 2D 物理仿真：`npm test` 全绿（6 套方案 `32.51–32.71 s`、`0` 次恢复、`18/18` 九宫格、A↔B 严格对称）；`npm run build` 成功。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机或实车复测。

### DAP 实车诊断修复九宫格后三条直边旁侧平行虚线干扰（防提前误转与高速巡线抗干扰）
- **实车只读 DAP 证据**（读取时本地 `.pio/build/genericSTM32F103C8/firmware.elf` 为 34 步 Track A 固件，`follow.route.count = 34`，未做整片 Flash 一致性比对）：
  - 停车现场：`stop_snapshot.reason = LINE_STOP_LOST`（随后拿起触发 `LINE_STOP_TILT`），`state_before_stop = LINE_GAP_HOLD`，`route_index = 27`（`v140_bot -> v140_top` 140 cm 竖直段），`route_progress_cm = 36.58 cm`，`clear_progress_cm = 30.06 cm`（满 `POSE_BOUNDED_LOSS_CM = 30 cm` 全程 `line_mask = 0`），`turn_rad = -1.5793 rad`（刚完成第 26 行 `-90.5°` 左转），实测位姿 `pose_axle = (631.48, 164.43)`（较 CAD `v140_bot.x = 662.11` 偏西约 **`30.6 cm`**）。
- **根因**：九宫格后三条直边（`80 / 87.4 / 140 cm`）旁侧新增平行虚线（A 赛道在行进方向右侧，B 赛道在左侧）导致两重干扰：
  1. 第 26 行（`jog_L_bot -> v140_bot`，`82 cm` 门禁开在 `59 cm ≈ x=633.7 cm`）刚开门禁即扫到右侧平行虚线，被 `junction_shape()` 判为 `JUNCTION_EVIDENCE_SEPARATED` 且未校验转向同侧，提前 `~30 cm` 触发左转 90° 冲入蓝底空白区丢线停车；第 27 行（A 右转 / B 左转）虚线与目标转向同侧，既有 `dashed_branch` 与 `SEPARATED` 同样会在门禁区内提前误触发；
  2. 巡线阶段 `route_is_narrow_line()` 强制 `region_count == 1`，丢弃了 `gray_classify()` 已按连续性选出的中心实线（`GRAY_VALID, region_count == 2`），导致直道反复跌入 `LINE_GAP_HOLD` 降速。
- **改动**：
  - [`src/route.c`](src/route.c)：
    - 新增 `has_wide_gap16()`（桥接单路掉点后仍存在 `>=2` 段白区即判为带 `>=2` 路蓝底间隙的平行虚线，严格区分实线 T/十字单路反光裂口）；
    - 移除已废弃的 U 型阶梯 `dashed_branch` 提升逻辑；16 路 `LEFT`/`RIGHT` 90° 行拒绝带宽蓝底间隙的 `JUNCTION_EVIDENCE_SEPARATED` 与单侧拆区提升（保留双侧 `outer == 3` 十字交叉与单路掉点）；
    - 门禁开启后对 `LEFT`/`RIGHT` 目标转向增加同侧方向校验，纯反侧单边证据一律拒绝。
  - [`src/line_follow.c`](src/line_follow.c)：16 路预设路径 `ROUTE_FOLLOW` 期间，对 `gray_classify()` 已按连续性选出中心实线的 2 区域平行虚线观测（`GRAY_VALID, region_count == 2, white_count <= 8, (selected_mask & GRAY_CENTER_MASK) != 0`）保持 `LINE_TRACKING` 连续高速巡线，不跌入 `LINE_GAP_HOLD` 降速。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c)：更新 16 路侧边虚线抗干扰回归（覆盖反侧/同侧平行虚线、反侧实线分支拒判、真实 90° 实线折角触发与闭环连续 `LINE_TRACKING` 巡线）。
  - 外部仿真器 `/Users/zhendong/Documents/stm32car_simulator`：在 `finals_2026.ts` 九宫格后三条直边（A 右侧 / B 左侧）加入平行虚线，1:1 同步 `route.ts` / `line_follow.ts` 并重建 `dist/`。
- **验证**：
  - 主机回归：`sh test/run_finals_routes_tests.sh` 与 `sh test/run_host_tests.sh` 全绿通过；`git diff --check` 零错误。
  - ARM 交叉构建：默认 `pio run`（Flash `65,248 / 65,536 B (99.6%)`，RAM `7,680 B (37.5%)`，`SysTick_Handler (0x0800f380)` / `HardFault_Handler (0x0800f392)` 独立于 `Default_Handler (0x0800fa90)`）与 Track B 构建均 `[SUCCESS]`。
  - 2D 物理仿真（含三条直边旁侧虚线）：`npm test` 全绿（6 套方案 `32.56–32.88 s`、`0` 次恢复、`18/18` 九宫格、A↔B 严格对称）；`npm run build` 成功。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机或实车复测。

### U 型阶梯改为直冲跨缺口（`ROUTE_STRAIGHT_GAP` 保持位姿、丢线不减速）
- **背景**：按规则允许不转弯直接冲过 U 型阶梯顶边 `60 cm` 无白线缺口（`step_L_top -> step_R_top`），将整段当成直线高速通过。
- **固件与测试改动**：
  - [`include/route.h`](include/route.h)：新增 `ROUTE_STRAIGHT_GAP(len, cruise, pass_spd, min_cm)` 宏（复用 `turn_approach_cm` 指定最小盲冲跨缺口距离，不破坏既有 `ROUTE_STRAIGHT` 语义）。
  - [`src/route.c`](src/route.c)：
    - `begin_action()` 为目标 `STRAIGHT` 步归零 `ins_gap_samples` 并锚定局部 2D 轮轴位姿 `(arc_anchor_x_cm, arc_anchor_y_cm)`；
    - 门禁开启后支持 `straight_gap_entry`（高速直接冲入 `GRAY_NONE` 缺口或见 L 折角 2 帧早确认立即切入 `ROUTE_EXECUTING`）；
    - `ROUTE_EXECUTING (STRAIGHT)` 在 `d - entry_cm < turn_approach_cm` 期间屏蔽过早退出（防止起点斜向离边被误判为出口线），跨过缺口后允许微偏心干净窄线（`!route_gray_shows_branch`）连续 3 帧即确认重捕并归零重锚下一段；
    - 同步将 `hexagon_update()` 中残留的 `sinf`/`cosf` 切换为项目已链接的 `fast_sincosf` 以节约 Flash。
  - [`src/line_follow.c`](src/line_follow.c)：
    - 目标 `STRAIGHT` 进入 `ROUTE_EXECUTING` 时锁存 20 ms 历史干净航向 `hold_heading_rad`，并通过 `compute_heading_hold_steering`（500 Hz 内环 + `lateral_cross_err_cm` 局部 2D 横偏纠偏）与 `outer_targets` 按表速全速直冲，丢线不触发 `HOLD_SPEED_CM_S` 降速或 `LINE_STOP_LOST`；
    - `ROUTE_CANDIDATE (STRAIGHT)` 过渡帧同样免于 `HOLD_SPEED_CM_S` 跌速；`ROUTE_CLEARING` 在跨缺口重捕后立即恢复窄线巡线。
  - [`src/route_table.c`](src/route_table.c)：全 6 套决赛方案（A/B × `138/349/248`，37 行精简为严格镜像 34 行）将原第 2~5 行 U 型阶梯虚线抄近道合并为单步 `ROUTE_STRAIGHT_GAP(22.00f, 240, 240.0f, 50.0f)`。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) / [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)：更新 34 行镜像校验并新增 `test_u_step_straight_gap_sprint()`（覆盖 L 折角与直接 `GRAY_NONE` 两种入缺口路径、60 cm 盲冲不降速及偏心窄线重捕）。
  - 外部仿真器 `/Users/zhendong/Documents/stm32car_simulator`：同步 [`src/sim/route.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/route.ts)、[`src/sim/line_follow.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/line_follow.ts)、[`src/sim/route_parser.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/route_parser.ts)、[`src/track/finals_2026.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/track/finals_2026.ts) 及测试并重编译 `dist/`。
- **验证**：
  - 主机回归：`sh test/run_finals_routes_tests.sh` 与 `sh test/run_host_tests.sh` 全绿通过；`git diff --check` 零错误。
  - ARM 交叉构建：`pio run` 与 Track B 构建均 `[SUCCESS]`（RAM `7,680 / 20,480 B (37.5%)`，Flash `65,024 / 65,536 B (99.2%)`，`SysTick_Handler` / `HardFault_Handler` 独立于 `Default_Handler`）。
  - 2D 物理仿真：`npm test` 全绿（6 方案全直冲跨过 60 cm 缺口、0 次恢复、18/18 九宫格，单圈 `32.40–32.97 s`，A↔B 严格对称，较虚线抄近道再快约 `1.5 s`）；`npm run build` 成功。
  - 实车验证状态：尚未烧录、未复位、未驱动电机或实车跑图验证。

## 2026-12-08

### DAP 实车诊断修复环岛右下折角（L5）高速圆弧外抛导致偏离赛道、错过终点长直道
- **实车只读 DAP 证据**（读取时本地 `.pio/build/genericSTM32F103C8/firmware.bin` 与片上 Flash 64,996 B SHA256 `40c88461...965e` `IDENTICAL`，赛道 A，`ESC_ENABLED=0`）：
  - 停车现场：`stop_snapshot.reason = LINE_STOP_LOST`（随后拿起触发 `LINE_STOP_TILT`），`state_before_stop = LINE_GAP_HOLD`，`route_index = 36`（终点长直道 `ROUTE_STOP`），`route_progress_cm = 30.07 cm`（满 `POSE_BOUNDED_LOSS_CM = 30 cm` 全程 `line_mask = 0` 停车）；`navigation_warning = ROUTE_FAILURE_BRAKE_DISTANCE`。
  - 回溯第 33~35 行：`U3`（`bar_hold_origin_cm = 1688.22`）已准确触发；第 34 行 `L5` 于 `arc_confirm_cm = 1745.04` 确认（距 `U3` `56.82 cm`，较 `50 cm` 边长晚触发 `6.82 cm`，且 `arc_confirm_heading_rad = 8.5106` → 出弯 `9.7682` 陀螺角 `+72.05°` 正常）；第 35 行 `ins_straight_push` 未触发 `ins_line_hit`，而是走到满段距 `48.00 cm`（`search_origin_cm = 1813.43`）以兜底 `turn_approach_cm = 0.5 cm` 立即执行 `+72°` 枢轴（`1814.03 -> 1832.27 cm`，出弯航向 `11.0069 rad`），进入第 36 行后全程平行偏离长直道未能捕线。
- **根因**：第 34 行 `L5`（无岔路 72° 尖角）原配置为 `ROUTE_CUSTOM_TURN_R(50, 145, 80, ±72°, true, 0, 14.0)`，无负压下向心加速度高达 `80²/14 = 457 cm/s² (0.47g)`，叠加 `145 -> 80` 制动余量耗尽（`ROUTE_FAILURE_BRAKE_DISTANCE`）与无岔路尖角晚触发 `6.8 cm` 后的 `corner_lead_cm = 15 cm` 延后，导致车辆在 `L5` 大幅外抛至 `L5->L4` 外侧（东侧 `~12–15 cm`，实拍画面吻合）；随后第 35 行 `ins_straight_push` 屏蔽灰度盲冲越过 `ret_R` 东侧空白区无法触发 `ins_line_hit`，满 `48 cm` 兜底（`ap = 0.5 cm`）提前在长直道外侧转向并丢线停车。
- **改动**：
  - [`src/route_table.c`](src/route_table.c)（全 6 套方案 A/B × `138/349/248` 严格镜像）与外部仿真器 [`finals_2026.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/track/finals_2026.ts) 1:1 同步：
    - 第 34 行 `U3->L5` 改回紧凑切点枢轴 `ROUTE_CUSTOM_TURN(50.00f, 115, 55.0f, ±72.0f, false, 5.0f)`（消除无负压 `0.47g` 外抛与制动超限，名义出弯位于 `L5->L4` 内侧 `-2.8 cm`，即使实车晚触发 `6.8 cm` 仍正中落回 `L5->L4` 并朝向长直道一侧）；
    - 第 35 行 `L5->L4->ret_R` 入口与枢轴速度收紧至 `110 / 60.0f`（原 `130 / 75.0f`），减小末段 `±72°` 枢轴半径与滑移。
  - 更新 [`test/test_finals_routes.c`](test/test_finals_routes.c)、外部仿真器 `tests/firmware_sync.test.ts` 与 [`AGENTS.md`](AGENTS.md)。
- **验证**：
  - 主机全量回归：`sh test/run_host_tests.sh` 全绿 PASS（退出码 `0`）；`git diff --check` 零错误。
  - ARM 交叉构建：`pio run` `[SUCCESS]`（RAM `7,680 / 20,480 B (37.5%)`，Flash `64,720 / 65,536 B (98.8%)`，`SysTick_Handler (0x0800f110)` / `HardFault_Handler (0x0800f122)` 独立于 `Default_Handler (0x0800f820)`）。
  - 仿真器验证：`npm test` 全绿（6 方案 `34.02–34.51 s`、A↔B 严格对称、15 项 `L5` 晚触发/外抛/航向偏差极限扰动矩阵 `15/15` 全通过）；`npm run build` 成功。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机。

### DAP 实车诊断修复环岛右下折角（L5）冲出赛道（`U3` 门禁过晚漏口导致误在 `L5` 触发 `±6°`）
- **实车只读 DAP 证据**（读取时本地 `.pio/build/genericSTM32F103C8/firmware.bin` 与片上 Flash 64,996 B SHA256 `c87b37bc...0b8d` `IDENTICAL`，赛道 A）：
  - 停车现场：`stop_reason = LINE_STOP_LOST`，`state_before_stop = LINE_GAP_HOLD`，`route_index = 34`（`U3->L5`），`route_progress_cm = 30.074 cm`（触发 `POSE_BOUNDED_LOSS_CM = 30 cm`），`search_pending = false`，`reliable_age_ms = 526 ms = sample_ms(43925) - segment_ms(43399)`，`capture_line_seen = false`（进入第 34 行首帧起全程 `raw=0xFFFF / line=0x0000`）。
  - 回溯第 33 行（`U2->U3` 八字中心 `±6°`）：`search_origin_cm = 1710.93`、`arc_confirm_cm = 1739.02`（多走 `37.1 cm` 才确认，且确认时 `bar_hold_heading_rad = 8.4987 rad ≈ 486.9°` 已对齐 `U3->L5` 理论方向 `486.0°`）。
- **根因**：原第 32 行 `ROUTE_HEXAGON_R(R=28.5, 105 cm/s)` 结束时距 `U3` 仅约 `10.7 cm`，而原第 33 行 `segment_length_cm = 32.00f` 门禁开在 `32 - 23 = 9.0 cm`（仅 `1.7 cm` 裕量）；实车无负压高速外抛/多滑行超过 `2 cm` 即在门禁未开时扫过 `U3` 将其按非目标直行漏过，随后沿 `U3->L5` 巡线至 `L5` 尖角才误将 `L5` 当作第 33 行触发 `±6°` 枢轴直冲出赛道进入空白区，进入第 34 行后全程丢线至 30 cm 停机。同时原第 34 行 `56.00f` 的 `bend_line_end` 门槛（`39 cm`）裕量偏紧。
- **改动**：
  - [`src/route_table.c`](src/route_table.c)（全 6 套方案 A/B × `138/349/248` 严格镜像）与外部仿真器 [`finals_2026.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/track/finals_2026.ts) 1:1 同步：
    - 第 32 行 `ROUTE_HEXAGON_R` `turn_speed` `105.0f -> 95.0f`（减轻无负压离心外抛，出弯更平滑落入第 33 行 `85 cm/s` 入口门禁）；
    - 第 33 行 `U2->U3` `segment_length_cm` `32.00f -> 24.00f`（门禁由 `9.0 cm` 提前至 `1.0 cm`，杜绝漏过 `U3`）；
    - 第 34 行 `U3->L5` `segment_length_cm` `56.00f -> 50.00f`（门禁 `27.0 cm` / 尖角脱线 `bend_line_end` `33.0 cm`，扩大 `L5` 触发裕量）。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) 增加第 `32..34` 行门禁与限速回归断言；同步 [`AGENTS.md`](AGENTS.md)。
- **验证**：
  - 主机全量回归：`sh test/run_host_tests.sh` 全绿 PASS（退出码 `0`）；`git diff --check` 零错误。
  - ARM 交叉构建：默认 `pio run`（RAM `7,680 / 20,480 B (37.5%)`，Flash `64,720 / 65,536 B (98.8%)`，`SysTick_Handler`/`HardFault_Handler` 独立于 `Default_Handler`）与 Track B 均 `[SUCCESS]`。
  - 仿真器验证：`npm test` 全绿（6 方案 `33.71–33.82 s`、`rec = 0`、A↔B 严格对称）；全线宽（`2.0/2.5/3.0 cm`）× 半径外抛扰动（`R = 26.5/28.5/30.5/32.0 cm`）`12/12` 全通过（原 `32/56/105` 为 `20/24` 失败于 `R=30.5/32.0`）。
  - 实车验证状态：仅做只读 DAP 诊断，尚未烧录、未复位、未驱动电机。

### U 型阶梯中间新增同宽密集虚线抄近道（路径表与仿真器 1:1 同步）
- **背景与几何**：第 2 弯后的 `60 × 60 × 60 cm` U 型阶梯中腰（距上/下边各 `30.0 cm`）新增一条与实线同宽（`effectiveLineWidthCm`，默认 `2.5 cm`）的密集虚线（`dash = 2.0 cm, gap = 2.0 cm`，15 周期横跨 `60 cm`）；赛道 A/B 严格镜像对称。
- **源码与仿真器改动**：
  - [`src/route.c`](src/route.c) / [`src/line_follow.c`](src/line_follow.c)：
    - `corner_arc_check()` 增加 `step_is_ins_hexagon_arc(next)` 判断：后继为短触发距的局部 INS `HEXAGON_R` 步时不再因 `CORNER_ARC_DISABLED_NEXT_LEG` 误关闭当前滚动圆弧，使 `step_L_top` / `step_R_mid` 保持 `R=11.5 cm` 平滑入弧；
    - `HEXAGON` 执行分支针对紧弯小半径（`R <= CORNER_ARC_RADIUS_CM + 4.0f`）复用 `route_corner_arc_settle_rad_r()` 收尾阻尼与防堵转下限（大半径环岛 `R = 28.5 cm` 行为不变），消除紧弯 90° 出弧时角速度过冲导致的虚线侧偏；
    - 16 路路口证据新增单侧密集虚线 T 口提升规则（`dashed_branch`）：门禁开启且反侧最外 4 路全暗、主线仍在内区、目标侧外区出现 `>=2` 路分段虚线白块时升级为目标侧强中心分支，同时严格拒绝双侧对称斑马线（如 `0x6186`）。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（A/B × `138/349/248`，严格 37 行镜像）改造 U 型阶梯第 `0..5` 行（第 0~1 行入口 `50 cm/s` 提升薄线/低摩擦稳定性；第 2 行 `ROUTE_ARC_RIGHT/LEFT(22.0f, 105, 55.0f)` → 第 3 行 `ROUTE_HEXAGON_R(7.50f, 65, 60.0f, ∓90.0f, 0.0f, 11.5f)` 切入虚线 → 第 4 行 `ROUTE_ARC_LEFT/RIGHT(44.0f, 165, 60.0f)` 沿 60 cm 密集虚线直行并在 `step_R_mid` T 口入弧 → 第 5 行 `ROUTE_HEXAGON_R(8.50f, 65, 60.0f, ±90.0f, 0.0f, 11.5f)` 汇入直道），同步收紧出九宫格第 26~27 行（`90/75`、`70/55`）消除零负压弱摩擦入 `jog_L_top` 制动超限。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) / [`test/run_pre_turn_decel_smoothness_tests.sh`](test/run_pre_turn_decel_smoothness_tests.sh)：扩展全 6 方案第 `2..5` 行镜像与 `CORNER_ARC_ENABLED_OK` 校验，新增 `test_u_step_dashed_shortcut_support()`；旧 8 路重车减速度夹具补齐 `-DTARGET_RISE_CM_S2=1000.0f` 隔离默认轻车参数。同步 [`AGENTS.md`](AGENTS.md) 与 [`README.md`](README.md)。
  - 外部仿真器 `/Users/zhendong/Documents/stm32car_simulator`：[`src/track/finals_2026.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/track/finals_2026.ts) 新增 A/B 对称 `step_mid_dashed_60`（同线宽、`dash=2.0, gap=2.0`）并逐字同步 37 行 `FINALS_2026_ROUTE_C`；1:1 同步 [`src/sim/config.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/config.ts)、[`src/sim/route_parser.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/route_parser.ts)、[`src/sim/route.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/route.ts)、[`src/sim/line_follow.ts`](file:///Users/zhendong/Documents/stm32car_simulator/src/sim/line_follow.ts)；更新测试并重编译 `dist/`。
- **主机、交叉构建与仿真器一致率结果**：
  - 主机全量回归：`sh test/run_host_tests.sh` 端到端全绿 PASS（退出码 `0`）；`git diff --check` 双仓零错误。
  - ARM 交叉构建：默认 `pio run` 与 `-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248` 均 `[SUCCESS]`（RAM `7,680 / 20,480 B (37.5%)`，Flash `64,600 / 65,536 B (98.6%)`）；`arm-none-eabi-nm` 核对 `SysTick_Handler (0x0800f098)`、`HardFault_Handler (0x0800f0aa)` 均独立于 `Default_Handler (0x0800f7a8)`。
  - 仿真器全量套件与 C/TS 逐帧一致率：`npm test` 全通过（6 方案全通过 `step_mid_dashed_60` 且绕开 `step_bottom_60`，`ROUTE_FINISHED` 耗时 `33.72–33.91 s`，0 次恢复，A↔B 严格对称，较绕底边旧路径提速约 `3.7–3.8 s`）；`FW_DIR=... npm run parity` 8/8 全通过（全 6 决赛方案 `16,862–16,954` 帧、`203–207` 个 FSM 事件 100% 一致，`0` 异常帧）；`npm run build` 成功构建 `dist/`。
- **实车验证状态**：尚未烧录、未复位、未驱动电机或实车跑图验证。

### 环岛（8 字双复合多边形）接入局部 INS 圆弧绕环与滚动圆弧提速，修复高速冲出赛道
- **根因**：
  1. 原第 31 行（`v140_top -> U0`，`±150°` 枢轴）`turn_approach_cm = 18.0f` 过长，导致单轮枢轴（有效半径 ~7 cm）将车体甩离 `U0->U1` 约 `12 cm`，出弯即几乎垂直斜切 `U1->U2`；
  2. 原第 32 行将含两处无岔路 60° 尖角（`U1`/`U2`）的 `U0->U1->U2->U3` 交给纯灰度巡线，提速至 `105 cm/s` 后在 `U1` 处直接脱线进入 `LINE_GAP_HOLD` 冲出赛道；
  3. 终点长直道前第 34 行（原 `±58°`）与实际直道存在角度差，`post_turn_aligning` 仅校验 `ref_h` 容差，导致整个 `720 cm` 终点直道全程锁死在 `POST_TURN_UNALIGNED_SPEED_CM_S (115 cm/s)` 无法提速至 `240 cm/s`。
- **源码与测试改动**：
  - [`include/route.h`](include/route.h) / [`src/route.c`](src/route.c) / [`src/line_follow.c`](src/line_follow.c)：
    - 新增 `ROUTE_HEXAGON_R` 与 `ROUTE_CUSTOM_TURN_R` 宏、`route_step_hexagon_radius_cm()`（`HEXAGON` 单步半径覆盖）及 `route_is_ins_hexagon_arc()`（`HEXAGON` 局部 INS 即时圆弧入口，托管过渡期丢线保护）；
    - `bend_line_end` 放开支持 `60°~90°` 滚动圆弧（`L5 ±72°`），高速越过无续线尖角脱线时可靠触发滚动圆弧；
    - `post_turn_aligning` 与 `route.post_turn_slow` 增加 `settled_straight`（出弯行驶 `>= 30 cm` 且连续 3 帧窄线居中、无分支、角速度收敛即解除低速锁存），释放终点长直道 `240 cm/s` 全速冲刺。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（37 行，A/B 严格镜像）改造环岛第 `31..35` 行：`U0` `ap=10.0f` 对齐切点 → `ROUTE_HEXAGON_R(1.00f, 115, 105.0f, ∓120.0f, 0.0f, 28.5f)` 局部 INS 圆弧高速绕过 `U1`/`U2` 直达 `U2->U3` → `U3` `±6°` 对齐 `U3->L5` → `L5` `ROUTE_CUSTOM_TURN_R(..., ±72.0f, true, 0.0f, 14.0f)` `80 cm/s` 滚动圆弧 → `L4->ret_R` 纯惯导直冲 + `±72°` 枢轴切入终点直道。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) / [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)：更新 37 行与 A/B 严格镜像校验，新增 `test_ins_hexagon_arc_roundabout()` 覆盖合法/非法半径校验与 `±120°` 即时 INS 圆弧闭环；同步 [`AGENTS.md`](AGENTS.md)。
- **主机回归、交叉构建与闭环仿真结果**：
  - 主机测试：`sh test/run_finals_routes_tests.sh`、`sh test/run_corner_arc_tests.sh`、`sh test/run_deepseek_issues_tests.sh`、`sh test/run_pose_node_authorization_tests.sh`、`test_hexagon.c` 均全绿 PASS；`git diff --check` 零错误。
  - ARM 交叉构建：`pio run` 成功（RAM `7,680 / 20,480 B (37.5%)`，Flash `64,196 / 65,536 B (98.0%)`），`SysTick_Handler` 与 `HardFault_Handler` 独立于 `Default_Handler`。
  - 真 C 固件 2D 物理闭环仿真（无负压 `ESC=0`）：A/B 双赛道 28 项环岛扰动应力矩阵（`μ=0.70~1.20`、线宽 `2.0/3.0 cm`、`dx=±5 cm`、`dy=±2.5 cm`、`dh=±4°` 及复合最坏扰动）**28/28 全通过**；A-138 整圈完赛 `34.434 s`（环岛段 `3.154 s`，终点直道达 `212+ cm/s`）。
  - 实车验证状态：尚未烧录、未复位、未驱动电机或实车验证。

## 2026-12-07

### 九宫格 16 步升级为局部 INS 滚动圆弧（无负压 `ESC_ENABLED=0`），并新增单步圆弧半径支持（`opt/arc_9grid`）
- **源码与文档改动**：
  - [`include/motion_config.h`](include/motion_config.h)：新增 `CORNER_ARC_GRID_RADIUS_CM = 11.5f`（九宫格单步半径，经无负压扫参锁定），保持全局 `CORNER_ARC_RADIUS_CM = 11.5f` 与 `ESC_ENABLED = 0` 不变。
  - [`include/route.h`](include/route.h)：`RouteStep` 末尾新增第 9 字段 `float arc_radius_cm`（`0.0f` 沿用全局半径），补齐现有 `ROUTE_*` 宏尾参数并新增 `ROUTE_ARC_LEFT_R` / `ROUTE_ARC_RIGHT_R`，声明 `route_step_arc_radius_cm()`、`route_arc_radius_cm()` 与 `route_corner_arc_settle_rad_r()`。
  - [`src/route.c`](src/route.c)：实现单步半径解析、`route_init()` 合法性校验（`isfinite && >= 0` 且圆弧行 `R > WHEEL_TRACK_CM * 0.5f`）与 `route_corner_arc_settle_rad_r()`；将 `corner_arc_check` / `begin_action` / `anchor_next_segment` / `corner_arc_update` 全部切换至单步半径，并修复 `corner_arc_update()` 静态缓存键缺漏 `c_R` 导致的切线长陈旧隐患。
  - [`src/line_follow.c`](src/line_follow.c)：圆弧执行分支改用单步 `arc_r = route_arc_radius_cm()` 与 `route_corner_arc_settle_rad_r()`；当单步 `arc_r < CORNER_ARC_RADIUS_CM - 0.05f` 时动态抬升 `max_diff_ratio` 至 `clamp(W/(2·arc_r·yaw_scale)+0.12, 0.86, 0.92)`（`R = 11.5 cm` 零变化，小半径保留内轮 `>= 0.08·axle > 0`）。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（赛道 A/B × `138`/`349`/`248`，严格镜像）仅改造九宫格第 `10..25` 行（15 处单格 `ROUTE_ARC_{LEFT,RIGHT}_R(28.00f, 55, 55.0f, CORNER_ARC_GRID_RADIUS_CM)` + 1 处 80 cm 直穿 `ROUTE_ARC_{LEFT,RIGHT}_R(58.00f, 110, 55.0f, CORNER_ARC_GRID_RADIUS_CM)`）；非九宫格第 `0..9` 与 `26..35` 行（含既有 `de0a89e` Row 30/32 边界）完全未改动。
  - 测试与文档：更新 [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)（`flip_macro`）、[`test/test_finals_routes.c`](test/test_finals_routes.c)（校验全 6 方案第 `10..25` 行 `route_uses_corner_arc()==true` 且 `arc_disabled_reason==0`、非九宫格 `arc_radius_cm==0`）、[`test/test_corner_arc.c`](test/test_corner_arc.c)（单步半径合法性、`settle_rad_r`、`c_R` 缓存失效回归）、[`test/test_lite_refactor.c`](test/test_lite_refactor.c)、[`test/test_pre_turn_decel_smoothness.c`](test/test_pre_turn_decel_smoothness.c)，同步 [`AGENTS.md`](AGENTS.md) 与 [`README.md`](README.md)。
- **主机回归与 ARM 交叉构建结果**：
  - `git diff --check` 零错误；`sh test/run_host_tests.sh` 端到端全绿 PASS（退出码 `0`）。
  - `pio run`（禁用 `-flto`）全 4 组构建通过：默认（赛道 B · 138）、`-DROUTE_TRACK_SIDE=0 -DROUTE_GRID_MODE=138`、`-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248` 均为 Flash `63,616 / 65,536 B (97.1%，余量 1,920 B)` / RAM `7,680 / 20,480 B (37.5%)`，`arm-none-eabi-nm` 核对 `SysTick_Handler (0x0800ece0)` 与 `HardFault_Handler (0x0800ecf2)` 均独立于 `Default_Handler (0x0800f3f0)`；纯巡线（`-DPRESET_ROUTE_ENABLED=0`）Flash `39,152 B (59.7%)` / RAM `7,608 B (37.1%)`。
- **仿真验证结果（无负压 `ESC=0`，1:1 同步至 `stm32car_simulator`）**：
  - 全 6 方案（A/B × 138/349/248）均 `ROUTE_FINISHED` 完赛且 A↔B 严格对称：九宫格 `[10..25]` 耗时由基线 `16.688–16.880 s` 降至 `10.484–10.696 s`（提速 `6.18–6.20 s`），单圈由 `43.790–43.848 s` 降至 `37.506–37.612 s`（提速 `6.18–6.32 s`）；全九宫格 `route_arc_disabled_reason == 0`、`arc_brake_fallback_pivot == 0`、`navigation_recoveries == 0`，内轮实测最低 `10.6 cm/s > 0`，33/33 九宫格扰动应力（含 `-25%` 摩擦）通过。
- **实车验证状态**：尚未烧录、未复位、未驱动电机或实车验证（待后续上车实测复核九宫格滚动圆弧与既有 Row 30/32 裕量）。

### 环岛右下折角（L5）拆分显式 ±72° 紧凑切点枢轴步，并补齐锐角尖端脱线 `bend_line_end` 触发
- **根因**：拆分八字中心（U3）后，原第 33 行（`U3->L5->L4`）在 `L5` 处无显式转向步；拆分 `L5` 为 `±72°` 紧凑枢轴后，`L5` 为无直行续线的尖角，探头高速越过顶点会直接从居中/小偏位跌入 `GRAY_NONE (0x0000)`，未满足原 `bend_deflected`（`o.kind == GRAY_VALID && |position| >= 3.0`）而被重置回 `ROUTE_FOLLOW`，随后落入 `LINE_GAP_HOLD` 笔直冲出赛道。
- **固件改动**：
  - [`src/route.c`](src/route.c)：对 `45°~90°` `CUSTOM_TURN`（`bend_gate`）将 `bend_deflected` 偏位门槛由 `3.0` 降至 `2.0`；并对非圆弧 `45°<=|angle|<90°` `CUSTOM_TURN` 新增 `bend_line_end`（本段确认过中心线 `have_approach_center` 且过门禁后探头越过尖角进入 `GRAY_NONE` 即按目标方向触发，不再因 1.5 cm `recent_center` 过期失效，同时杜绝全程无线盲转）。
  - [`include/route.h`](include/route.h) / [`src/route.c`](src/route.c) / [`src/line_follow.c`](src/line_follow.c)：
    - 新增 `route_is_ins_straight_push()` 纯惯导直冲出八字模式（`CUSTOM_TURN && !arc && turn_approach_cm >= 20`）：前段（`< segment_length - LOOKAHEAD`）全程冻结灰度外环、按上步出弯航向 `line_exit_heading_rad` 纯陀螺仪直行（同时托管丢线保护，免疫八字底边短横线拉偏与跨间隙误停），越过 `25 cm` 门禁后一见底边长直道（`>= 2` 路白线连续 2 帧）或达满段距即直行 `8 cm` 对准轴心并做 `±58°` 枢轴切入终点直道；
    - `update_bar_hold()` 对小角度直穿交叉口（`CUSTOM_TURN && |angle| < 15°`，即八字中心 `U3`）在门禁已开后一见斜交叉双区或加宽分支即刻锁直航向，防止外侧斜线拉偏灰度外环。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（共 36 行，A/B 严格镜像）第 32 行（`U3`）调整为 `65.00f / ∓10.0f / ap=6.0f`（DAP 证实第 32 行已准确于 `U3` 触发，增大左偏角由 `5°` 到 `10°` 并缩短直行由 `10 cm` 到 `6 cm`，消除出 `U3` 车头偏右、白线在左的偏差）、第 33 行（`U3->L5`）对应设为 `32.00f`、第 34 行（`L5->L4->ret_R`）保持 `ROUTE_CUSTOM_TURN(48.00f, 45, 45.0f, 58.0f / -58.0f, false, 24.0f)`。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) / [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)：更新 36 行与 A/B 镜像校验，新增 `test_sharp_bend_line_end_trigger()` 验证 `±72°` 尖角脱线在门禁前不误触、过门禁后立即触发 `ROUTE_EXECUTING`。

### 修复 16 路九宫格短段路口漏检（偏心外侧分支、宽分支历史门槛与横移误杀）
- **根因**：九宫格单格 `40 cm`，90° 紧凑切点枢轴（`ap = 7.5 cm`）出弯后仅余约 `15–18 cm` 即遇下一路口，车体常带着轻微偏心/余摆进路口，在 16 路（`0.8 cm` 间距）下同时触发三处过严门槛导致漏检：
  1. [`include/motion_config.h`](include/motion_config.h)：16 路 `JUNCTION_EDGE_MAX_WIDTH = 6U`（`4.8 cm`，约 2 倍单线宽），导致出弯收敛锁存 `smooth_edge_sides` 后将 5~6 路真实 L/T 分支误杀为 `JUNCTION_REJECT_SMOOTH_EDGE`。
  2. [`include/gray_bus_config.h`](include/gray_bus_config.h)：16 路 `GRAY_HISTORY_WIDE_MIN_BITS = 9U`（`7.2 cm`），偏心进 L/T 路口仅点亮 6~8 路且 `recent_center` 未命中时直接报 `JUNCTION_REJECT_HISTORY` 丢弃。
  3. [`src/route.c`](src/route.c)：`LEFT`/`RIGHT` 门禁已开时缺少外侧偏心宽分支兜底（偏心 `> 1.6 cm` 未触及中心 4 路 `GRAY_CENTER_MASK` 时 `junction_shape()` 返回 `NONE`），且 1 路 ADC 临界断裂成 2 区域（`region_count == 2`）时未纳入 `history` 宽分支放行。
- **固件改动**：
  - [`include/motion_config.h`](include/motion_config.h)：16 路 `JUNCTION_EDGE_MAX_WIDTH` 由 `6U` 收紧至 `4U`（2~4 路单线仍受横移抑制，≥5 路真实分支不再被误杀）。
  - [`include/gray_bus_config.h`](include/gray_bus_config.h)：16 路 `GRAY_HISTORY_WIDE_MIN_BITS` 由 `9U` 降至 `6U`。
  - [`src/route.c`](src/route.c)：门禁已开（`route_target_ready`）时，`history` 放行 `>= GRAY_HISTORY_WIDE_MIN_BITS` 的外侧单区宽分支与触及中心的双区宽分支；`LEFT`/`RIGHT` 目标方向同侧单区宽分支（`>= GRAY_JUNCTION_MIN_BITS` 且 `> JUNCTION_EDGE_MAX_WIDTH`）即使未触及中心 4 路也按 `JUNCTION_EVIDENCE_CENTER_BRANCH` 确认。
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案九宫格单格枢轴行（不含 80 cm 直穿行 `58.00f` 与出口 `±45°` 圆弧行）`segment_length_cm` 由 `26.00f` 降至 `23.50f`（开门由 `3.0 cm` 提前至 `0.5 cm`，`ROUTE_CLEAR_POSE_CM = 2.0 cm` 退出后即立即可授权，杜绝单格行因前弯滑行/晚锚定导致 `route_target_ready == false` 而被判 `passing_junction` 正中直穿漏口）。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c)：新增 `test_nine_grid_offcenter_junctions()` 覆盖偏心 6 路外侧 L/T 分支（含横移锁存 + 单线负例）、7 路无 `recent_center` T 口及单路断裂 2 区域交叉口。
- **验证**：`sh test/run_finals_routes_tests.sh`、`sh test/run_smooth_center_branch_tests.sh` 通过；`pio run` 通过（RAM `7648 B / 37.3%`，Flash `61948 B / 94.5%`）；尚未烧录实车验证。

### 八字中心（U3）拆分小角度偏转步，消除 24 cm `bar_hold` 直穿偏右丢线
- **根因**：原第 32 行将 `U0->U1->U2->U3(直穿)->L5->L4` 合并为单段 `188 cm` 且 `turn_approach_cm = 24.0f`（供 `L4` 冲到底边直道用）；过 `U3` 八字中心交叉口时，`update_bar_hold()` 触发并按 `24 cm` 盲走锁死入弯航向，而 `U3->L5` 相对 `U2->U3` 存在左偏折角，导致车头持续偏右直至探头脱线。
- **固件改动**：
  - [`src/route_table.c`](src/route_table.c)：全 6 套方案（赛道 A `1..3` 与赛道 B 镜像 `4..6`）将原第 32 行拆分为：
    - 第 32 行（`U0->U1->U2->U3` 八字中心）：`ROUTE_CUSTOM_TURN(105.00f, 45, 45.0f, -12.0f / +12.0f, false, 10.0f)`（`|angle| < 15°` 不触发 `bend_gate`，仅在 `U3` 真实交叉口授权；短 `ap=10 cm` 并向左/镜像向右偏转 `12°` 对齐 `U3->L5`）。
    - 第 33 行（`U3->L5->L4`）：`ROUTE_CUSTOM_TURN(72.00f, 45, 45.0f, 58.0f / -58.0f, false, 24.0f)`（门禁开在 `49 cm` 避开 `L5`，保持 `L4->ret_R` 的 `±58°` 枢轴与 `ap=24 cm`）。
    - 方案 4 末行 `ROUTE_STOP` 同步镜像方案 1 的 `200 cm/s`，保持 A/B 35 行严格镜像。
  - [`src/route.c`](src/route.c)：`route_turn_threshold_rad()` 对 `threshold > JUNCTION_TURN_TARGET_RAD` 增加小角度下限 `target + JUNCTION_WRONG_WAY_RAD`，确保 `±12°` 等小角 `CUSTOM_TURN` 在清口阶段保留至少 `20°` 超调裕量而不误报 `ROUTE_FAILURE_TURN_LIMIT`。
  - [`test/test_finals_routes.c`](test/test_finals_routes.c) / [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)：更新 35 行与 A/B 镜像校验，新增 `test_figure8_center_small_turn()` 验证 `±12°` 枢轴与清口微超调。
- **验证**：`sh test/run_finals_routes_tests.sh` 与 `sh test/run_host_tests.sh` 通过；`pio run` 通过（RAM `7648 B / 37.3%`，Flash `61820 B / 94.3%`）；尚未烧录实车验证。

### 方框内发车直行捕线（保持姿态直行、忽略方框边缘全白、捕线后开始计距并巡线）
- **固件改动**：
  - [`include/motion_config.h`](include/motion_config.h)：新增 `START_LINE_SEEK_SPEED_CM_S`（默认 `HOLD_SPEED_CM_S`）、`START_LINE_SEEK_TIMEOUT_MS = 3000U`、`START_LINE_SEEK_MAX_CM = 80.0f`（均支持 `-D` 覆盖）。
  - [`include/line_follow.h`](include/line_follow.h) / [`src/line_follow.c`](src/line_follow.c)：
    - `start_allowed()` 不再要求发车瞬间已压在线上，仍严格保留故障锁存、标定、路径表与灰度总线健康（`gray_bus_healthy`）门禁。
    - 收到发车信号时若未见连续 `LINE_CONFIRM_SAMPLES` 帧可靠窄线，立即进入 `start_line_seeking`（`LINE_GAP_HOLD`）保持初始发车航向直行（编码器模式调用 `compute_heading_hold_steering` + 速度闭环，开环模式直行输出）。
    - 捕线前每周期清零正式里程/位姿坐标（`odometry.distance_cm = 0`, `x_cm = y_cm = 0`，内部累计 `start_seek_distance_cm` 仅作有界安全上限）且不推进路径；方框内无白线（`GRAY_NONE`）及方框边缘全白（`0xFFFF`/`0xFF`、`GRAY_AMBIGUOUS`）均不作为歧义处理、不触发 `bar_hold`/路口计数。
    - 捕到连续 3 帧可靠窄线后退出 `start_line_seeking`，调用 `route_start(&f->route, 0.0f, now_ms)` 归零路径原点并平滑切入 `LINE_TRACKING`（不复位速度环与启动斜坡，避免速度跳变）。
  - [`include/main.h`](include/main.h) / [`src/main.c`](src/main.c)：诊断新增 `g_diagnostics.start_line_seeking`；`timing_guard` 重置条件改为 `start_this_cycle && follow.start_result == LINE_START_ACCEPTED`。
- **测试与构建验证**：
  - 新增 [`test/test_gray_16ch.c`](test/test_gray_16ch.c) 16 路方框内发车闭环测试（`0x0000` → `0xFFFF` 全白方框边缘 → `0x0180` 捕线 + 航向扰动纠偏 + 捕线后起算里程），并同步更新 [`test/test_configured_start.c`](test/test_configured_start.c)、[`test/test_line_only.c`](test/test_line_only.c)、[`test/test_open_loop.c`](test/test_open_loop.c)、[`test/test_loss_stop.c`](test/test_loss_stop.c)、[`test/test_floor_seam.c`](test/test_floor_seam.c) 全部通过。
  - ARM 交叉编译：`pio run` 通过（RAM `7648 B / 37.3%`，Flash `61756 B / 94.2%`）。
  - 硬件状态：未烧录、未复位、未驱动真实电机/电调。

---

## 2026-12-05

### 适配 AM32 3-6S 带 BEC 无刷电调信号配置（400 Hz PWM + 双向中位 1500 µs 解锁，BEC 红线不接）
- **固件与文档改动**：
  - [`include/board_config.h`](include/board_config.h)：`ESC_PWM_HZ` 默认由 `50U` 升至 `400U`（`PB11 / TIM2_CH4`，仍可用 `-DESC_PWM_HZ=50U` 回退）；新增 `ESC_BIDIRECTIONAL`（默认 `1`），默认 `ESC_IDLE_US = ESC_NEUTRAL_US = 1500U`（AM32 双向/3D 出厂中位停转/解锁，正转 `[1500, 2000] µs`；可用 `-DESC_BIDIRECTIONAL=0` 切回单向 `1000~2000 µs`）；明确三线信号线接线（黄线→`PB11`、棕线→`GND` 共地、红线板载 BEC `+5 V` 退针绝缘不接）。
  - [`include/esc.h`](include/esc.h) / [`src/esc.c`](src/esc.c)：抽取纯软件可测函数 `esc_throttle_to_pulse_us(throttle, idle_us, max_us)`，上电 `esc_init()` 与急停 `esc_stop()` 统一写入 `ESC_IDLE_US`（`1500 µs`），保持 `ESC_ENABLED = 0`（[`include/motion_config.h`](include/motion_config.h)）。
  - [`test/test_lite_refactor.c`](test/test_lite_refactor.c)：新增 AM32 双向（`1500~2000 µs`）与单向（`1000~2000 µs`）脉宽映射及越界/`NaN` 保护单测；同步更新 [`README.md`](README.md) 与 [`AGENTS.md`](AGENTS.md)。
- **验证**：
  - **主机回归**：`sh test/run_host_tests.sh` 端到端全绿 PASS（退出码 `0`）。
  - **ARM 交叉编译**：`pio run`（默认 `ESC_ENABLED=0`）、`-DESC_ENABLED=1`、`-DESC_ENABLED=1 -DESC_BIDIRECTIONAL=0` 均成功构建（默认配置 RAM `7456 B / 36.4%`，Flash `53436 B / 81.5%`）。
  - **硬件状态**：未烧录、未复位、未驱动真实电机/电调。

### 接入 2026 决赛正式赛道（A/B 上下对称双赛道 × 138/349/248 九宫格 6 套预设路径）与 1:1 仿真器对齐
- **固件改动**：
  1. **二轴路径编译期选择与起点位姿（[`include/motion_config.h`](include/motion_config.h)、[`include/route.h`](include/route.h)）**：
     - `PRESET_ROUTE_ENABLED` 默认置 `1`（仍支持 `-DPRESET_ROUTE_ENABLED=0` 切回纯高速巡线）；新增 `ROUTE_TRACK_SIDE`（`ROUTE_TRACK_A=0` / `ROUTE_TRACK_B=1`）与 `ROUTE_GRID_MODE`（`138` / `349` / `248`），自动映射至 `ROUTE_SCHEME_SELECT`（`1..3` 赛道 A，`4..6` 赛道 B，`0` 纯巡线占位），并自动切换赛道 A `(51.8128, 158.2066, -π/2)` / 赛道 B `(51.8128, 121.7934, +π/2)` 起点位姿与 `ROUTE_REPEAT_ACTION`。
     - [`include/route.h`](include/route.h) 补齐 `ROUTE_CUSTOM_TURN` 与 `ROUTE_HEXAGON` 构造宏，与仿真器 `route_parser.ts` 保持一致。
  2. **6 套正式决赛预设路径表（[`src/route_table.c`](src/route_table.c)）**：
     - 完整覆盖 `840 × 280 cm` 决赛场地：起点 `50/15/30 cm` 45° 倒角 + `60×60` U 型阶梯 + `50 cm` 60° 等边三角形三处 `120°` 锐角枢轴 + `45°` 旋转 `3×3` 菱形九宫格（`138 / 349 / 248`，单处直穿交叉合并，格内 90° 走 `ap=11.5 cm` 紧凑切点枢轴）+ 中段 `30/80/87.4/140 cm` 阶梯 + 右侧 8 字双复合多边形直穿 S 路径（`72°/72°/+6°交叉/60°/60°/30°` + `L4` 处 `±180°` 发卡枢轴）+ `720.29 cm` 底边直道 `10 cm` 终点 T 杠 `STOP`；赛道 B 方案 `4..6` 与赛道 A 方案 `1..3` 严格左右镜像。
  3. **两处通用转弯算法增强（1:1 同步至仿真器）**：
     - [`src/route.c`](src/route.c)：`bend_gate` 上限由 `60°` 放宽至 `90°`，确保 8 字五边形 `72°` 纯折角无岔路时可靠触发。
     - [`src/line_follow.c`](src/line_follow.c)：紧凑切点枢轴航向误差改用未折叠 `target_heading - heading_rad`（不经 `fast_wrap_rad`），修复 `±180°` 发卡弯在 `±π` 处反号触发 `ROUTE_FAILURE_WRONG_WAY` 的边界缺陷。
  4. **主机回归测试**：新增 [`test/test_finals_routes.c`](test/test_finals_routes.c) 与 [`test/run_finals_routes_tests.sh`](test/run_finals_routes_tests.sh)（校验 7 组方案合法性、A/B 38 行严格镜像、`72°` `bend_gate` 与 `±180°` 未折叠枢轴）并接入 [`test/run_host_tests.sh`](test/run_host_tests.sh)；同步修复 [`test/test_imu_sample_stability.c`](test/test_imu_sample_stability.c) 历史旧 `RouteStep` 字段顺序及 [`test/run_deepseek_issues_tests.sh`](test/run_deepseek_issues_tests.sh) 起点航向覆盖。
- **验证**：
  - **主机回归**：`sh test/run_host_tests.sh` 端到端全绿 PASS（退出码 `0`）。
  - **ARM 交叉编译**：默认 `pio run`（`PRESET_ROUTE_ENABLED=1`, 赛道 A `138`）RAM `7456 B (36.4%)` / Flash `54236 B (82.8%)`，`arm-none-eabi-nm` 核对 `SysTick_Handler (0x0800c8c8 T)` 与 `HardFault_Handler (0x0800c8da T)` 独立于 `Default_Handler (0x0800cfb4 T)`；赛道 B `248`（`-DROUTE_TRACK_SIDE=1 -DROUTE_GRID_MODE=248`）RAM `7456 B (36.4%)` / Flash `54236 B (82.8%)`；纯巡线（`-DPRESET_ROUTE_ENABLED=0`）RAM `7560 B (36.9%)` / Flash `35872 B (54.7%)`。
  - **硬件状态**：未烧录、未复位、未驱动真实电机。

---

## 2026-12-02

### 升级 16 路 5-GPIO 多路复用数字灰度（方式二），同步新底盘尺寸（12 cm 宽 / 17 cm 前伸 / 12 cm 轮距）与仿真器
- **固件改动**：
  1. **16 路方式二 5-GPIO 采集驱动（[`include/gray_bus_config.h`](include/gray_bus_config.h)、[`include/board_config.h`](include/board_config.h)、[`include/gray_driver.h`](include/gray_driver.h)、[`src/gray_driver.c`](src/gray_driver.c)）**：
     - 默认 `GRAY_BUS_MODE = GRAY_BUS_GPIO (0)`、`GRAY_CHANNEL_COUNT = 16U`（兼容 8 路 `GRAY_BUS_I2C=1` / `GRAY_BUS_UART=2`），新增 `GRAY_CHANNEL_REVERSE`（默认 `0`）。
     - 按传感器左→右引脚顺序 `As, S0~S3` 接入 STM32 `PA10(5V耐压FT输入, GPIO_NOPULL), PA1..PA4(推挽输出, S0..S3)`，适配丝印 5 V 供电灰度模块（`PA0` 非 5 V 耐压），每通道建立延时 `GRAY_MUX_SETTLE_US = 4U`（全帧约 `64 µs`），`PA0/PA5/PB0/PB1` 空闲。
  2. **全链路 16 位掩码与通道派生阈值（[`include/gray_sensor.h`](include/gray_sensor.h)、[`src/gray_sensor.c`](src/gray_sensor.c)、[`include/steer_control.h`](include/steer_control.h)、[`src/steer_control.c`](src/steer_control.c)、[`include/route.h`](include/route.h)、[`src/route.c`](src/route.c)、[`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c)、[`include/main.h`](include/main.h)、[`src/main.c`](src/main.c)、[`tools/read-hexagon-trace.gdb`](tools/read-hexagon-trace.gdb)）**：
     - 全部掩码字段扩宽为 `uint16_t`，`ControlDiagnostics` 新增 `gray_channel_count`，区域数组扩至 `GRAY_CHANNEL_COUNT / 2`（防 `0xAAAA` 多区域越界）；16 路权重归一化至 `[-7.0, +7.0]` 复用现有串级 PD。
     - 修复 16 路 135° 锐角线索清除过早问题：16 路 `GRAY_CORNER_CUE_ASYM_CH = 2.5f`，新增 `PURE_CORNER_CLEAR_CM = 5.0f`。
  3. **几何尺寸更新（[`include/motion_config.h`](include/motion_config.h)）**：
     - `WHEEL_TRACK_CM = 12.0f`、`GRAY_FORWARD_OFFSET_CM = 17.0f`、16 路 `GRAY_SENSOR_PITCH_CM = 12.0f / 15.0f (0.8f)`（总长 `12 cm`，半跨 `6.0 cm`，`ROUTE_GATE_LOOKAHEAD_CM = 23.0 cm`）。
  4. **测试**：新增 [`test/test_gray_16ch.c`](test/test_gray_16ch.c) 与 [`test/run_gray_16ch_tests.sh`](test/run_gray_16ch_tests.sh)（HAL 复用驱动模拟 + 16 路全矩阵闭环测试）并接入 [`test/run_host_tests.sh`](test/run_host_tests.sh)；旧 8 路夹具统一传 `-DGRAY_CHANNEL_COUNT=8U`。
- **仿真器同步（`/Users/zhendong/Documents/stm32car_simulator`）**：
  - 同步 `config.ts`、`gray_sensor.ts`、`steer_control.ts`、`route.ts`、`line_follow.ts`、`physics.ts`、`car_renderer.ts`、`index.html`、`src/main.ts`、`src/style.css`、`src/track/map_data.ts`（`near_edge` 偏移调至 `4.2 cm` 适配 `12 cm` 宽 16 路杆）及测试套件。
- **验证**：
  - **主机回归**：`sh test/run_host_tests.sh` 全套 PASS（退出码 `0`）。
  - **ARM 交叉编译**：默认 `pio run`（16 路 GPIO、`PRESET=0`）RAM `7440 B (36.3%)`、Flash `33408 B (51.0%)`；`-DPRESET_ROUTE_ENABLED=1` RAM `7336 B (35.8%)`、Flash `50576 B (77.2%)`；`-DGRAY_BUS_MODE=1` RAM `7440 B (36.3%)`、Flash `33496 B (51.1%)`；`-DGRAY_BUS_MODE=2` RAM `7740 B (37.8%)`、Flash `34272 B (52.3%)`；`arm-none-eabi-nm` 核对 `SysTick_Handler (0x080079e0 T)` 与 `HardFault_Handler (0x080079f2 T)` 独立于 `Default_Handler (0x08008218 T)`。
  - **仿真器测试与构建**：`npm test` 全部 5 项测试（含 `corner135_R` 与全要素跑圈）PASS，`npm run build` (`tsc && vite build`) PASS。
  - **硬件状态**：未烧录、未下发指令、未实车验证。

---

## 2026-12-01

### 联合仿真器修复转弯控制算法，新增可调物理抓地模型与三档可移植速度配置（稳定版 / 快速版 / 极速版）
- **背景**：正式赛道尚未公布，需要在不写死赛道几何的前提下，结合 200 g 车重、1~5 N 负压、`μ_s=0.75 / μ_k=0.55` 及参数波动的真实动力学仿真，修复各类弯道（含大曲率、S 弯、直角与 120°~135° 锐角折弯）转向与抓地极限问题，并提供稳定/快速/极速三档可移植配置。
- **固件改动**：
  1. **赛道无关物理抓地模型与三档速度配置（[`include/motion_config.h`](include/motion_config.h)）**：
     - 新增可 `-D` 覆盖的物理参数宏：`VEHICLE_MASS_KG = 0.2f`、`DOWNFORCE_MIN_N = 1.0f`、`DOWNFORCE_MAX_N = 5.0f`、`TIRE_MU_STATIC = 0.75f`、`TIRE_MU_KINETIC = 0.55f`、`TRACTION_REAR_LOAD_SHARE = 0.75f`、`CURVE_GOVERNOR_MIN_SPEED_CM_S = 30.0f`、`CURVE_GOVERNOR_SPEED_FLOOR_CM_S = 20.0f`。
     - 新增 `SPEED_PROFILE` 编译期三选一（默认 `SPEED_PROFILE_STABLE = 1`），派生横向摩擦圆加速度 `PROFILE_LAT_ACCEL_CM_S2`、纵向牵引加速度 `PROFILE_TRACTION_ACCEL_CM_S2` 与纯巡线油门 `PROFILE_ESC_CRUISE_THROTTLE`：
       - `1` 稳定版 (`STABLE`)：`ESC=0` `60/45 cm/s`、`ESC=1` `120/100 cm/s`，假设负压 `1.0 N`、`μ_lat = 0.8·μ_k`、`μ_trac = 0.85·μ_s`、`ESC = 0.85`；
       - `2` 快速版 (`FAST`)：`ESC=0` `75/55 cm/s`、`ESC=1` `150/120 cm/s`，假设负压 `2.0 N`、`μ_lat = μ_k`、`μ_trac = 0.5·(μ_k+μ_s)`、`ESC = 0.90`；
       - `3` 极速版 (`EXTREME`)：`ESC=0` `90/65 cm/s`、`ESC=1` `165/140 cm/s`，假设负压 `3.5 N`、`μ_lat = 0.9·μ_s`、`μ_trac = μ_s`、`ESC = 1.00`。
     - 锐角折弯搜线边界扩展至 `PURE_CORNER_SEARCH_MAX_CM = 40.0f`、`PURE_CORNER_SEARCH_TIMEOUT_MS = 1200U`、`PURE_CORNER_SEARCH_MAX_TURN_RAD = 3.3f`，并新增 `PURE_CORNER_TIGHTEN_START/END_RAD = 1.0f/1.6f`、`PURE_CORNER_PIVOT_RADIUS_CM = 6.0f`、`PURE_CORNER_MIN_SPEED_CM_S = 25.0f`。
  2. **转向纯几何前瞻与摩擦圆限速（[`include/steer_control.h`](include/steer_control.h)、[`src/steer_control.c`](src/steer_control.c)）**：
     - 新增 `steer_line_preview_curvature()`、`steer_curve_speed_limit()`、`steer_corner_search_radius()`、`steer_friction_circle_speed()`、`steer_friction_outer_wheel_cap()` 与 `steer_corner_cue_direction()`。
  3. **纯巡线转向/搜线与牵引限幅集成（[`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c)、[`include/speed_control.h`](include/speed_control.h)、[`src/speed_control.c`](src/speed_control.c)）**：
     - 纯巡线 `compute_tracking_steering()` 在 `|position| > 1.0 && fwd > 20 cm/s` 时平滑叠加 `0.85 × blend × sign × fwd × κ_preview` 纯追踪曲率前馈；
     - 巡线与急弯搜线集成摩擦圆速度上限、反侧假边线屏蔽（`opposite_search_edge`）、半径 `9.5 → 6.0 cm` 渐进收紧及入弯初速过渡；
     - `SpeedControl` 新增 `traction_accel_cm_s2` 加速斜率限幅防止起步/出弯猛踩空转；纯巡线 ESC 巡航油门切至 `PROFILE_ESC_CRUISE_THROTTLE`。
  4. **测试**：新增 [`test/test_speed_profiles.c`](test/test_speed_profiles.c) 与 [`test/run_speed_profiles_tests.sh`](test/run_speed_profiles_tests.sh)（覆盖 `SPEED_PROFILE=1/2/3 × ESC_ENABLED=0/1` 6 组矩阵），接入 [`test/run_host_tests.sh`](test/run_host_tests.sh)。
- **仿真器同步改动（`/Users/zhendong/Documents/stm32car_simulator`）**：
  - 同步固件三档配置、前瞻曲率前馈、摩擦圆限速、牵引加速限幅与锐角渐进收紧搜线算法；新增可调库仑摩擦/负压/车重及参数波动动力学模型（`src/sim/vehicle_dynamics.ts`）、多弯型测试画廊（`src/track/curve_gallery.ts`）及鲁棒性测试脚本（`tests/robustness.mjs`）；清理临时调试脚本 `tests/dbg/dbg_gallery.mjs`、`tests/dbg/dbg_physics_route.mjs`。
- **验证**：
  - **主机回归**：`sh test/run_host_tests.sh` **端到端全绿 PASS（退出码 `0`）**，其中 `run_speed_profiles_tests.sh` 6 组矩阵（`profile=1/2/3 × esc=0/1`）全部 PASS。
  - **ARM 交叉编译**：全部 6 组配置 **`[SUCCESS]`**，项目源码零警告：`SPEED_PROFILE=1/2/3`（默认 `PRESET_ROUTE_ENABLED=0, STEER_INNER_MODE=1`）均为 RAM `7324 B (35.8%)`、Flash `34144 B (52.1%)`；`-DESC_ENABLED=1` 为 RAM `7324 B (35.8%)`、Flash `34748 B (53.0%)`；`-DPRESET_ROUTE_ENABLED=1` 为 RAM `7220 B (35.3%)`、Flash `51132 B (78.0%)`；`-DSTEER_INNER_MODE=2` 为 RAM `7324 B (35.8%)`、Flash `33756 B (51.5%)`；`arm-none-eabi-nm` 核对 `SysTick_Handler (0x08007cd8 T)` 与 `HardFault_Handler (0x08007cea T)` 独立于 `Default_Handler (0x08008510 T)`。
  - **仿真器测试**：`npm test`（`node tests/run.mjs`）**全项 PASS**；`FW_DIR=... npm run parity` C-vs-TS 逐帧一致性 **PASS**（scheme 0: 16985 帧 / 88 事件 / 最大目标误差 `0.000057 cm/s`；scheme 1: 19038 帧 / 133 事件 / 最大目标误差 `0.562973 cm/s`）；`node tests/robustness.mjs` 含参数波动弯道画廊回归 **PASS**（稳定版 `114/114 = 100.0%`、总均时 `81.22 s`；快速版 `90/114 = 78.9%`、`55.06 s`；极速版 `72/114 = 63.2%`、`39.07 s`）；`npx tsc --noEmit` 零错误。
  - **硬件状态**：未烧录、未下发指令、未实车验证。

---

## 2026-11-30

### 逐一修复并优化 DeepSeek 提交的全部 15 个 issue（`#1`–`#15`）
- **改动汇总**：
  1. **#1（小角度纯弯无分支触发）**：[`include/route.h`](include/route.h)、[`src/route.c`](src/route.c) 为 `15°–60°` 小角度 `CUSTOM_TURN` 增加 `bend_gate` / `bend_deflected` 授权路径，段距门禁后无岔路分支亦可随持续弯道偏转触发，不再在 `search_pending` 卡死低速爬行。
  2. **#2（默认纯巡线急弯脱线保护）**：[`include/motion_config.h`](include/motion_config.h)、[`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c) 为 `PRESET_ROUTE_ENABLED=0` 增加 `PURE_CORNER_MEMORY_*`（`120 ms / 10 cm`）单边急弯记忆与 `PURE_CORNER_SEARCH_*`（`9.5 cm` 半径、`26 cm / 800 ms / 1.95 rad`）有界搜线，并加入 `PURE_CURVE_SLOWDOWN_MAX = 0.35f` 弯道适度减速；重获 `GRAY_VALID` 后保留搜线状态直至稳定退出异常保持。
  3. **#3（外环急弯曲率不足）**：[`include/motion_config.h`](include/motion_config.h)、[`src/steer_control.c`](src/steer_control.c) 维持直道基础增益 `OUTER_KP1_RAD_S = 0.040f` / `OUTER_KP2_RAD_S = 0.032f` 不变，在默认主参数且 `|e| > 3.0f` 进入外侧通道时平滑 `C¹` 接入 `OUTER_EDGE_KP2_RAD_S = 0.270f`，并提升速度放缩上限 `OUTER_CURVE_SPEED_MAX_SCALE = 2.2f`，兼顾直道稳态抑制与小半径过弯能力。
  4. **#4（`<= 70 cm` 短段强制 `60 cm/s` 钳位）**：[`src/route.c`](src/route.c) 移除 `route_cruise_speed()` 中按 `ROUTE_LONG_SEGMENT_CM` 截断为 `ROUTE_SHORT_SPEED_CM_S` 的逻辑，正段距直接按路径表 `cruise_speed` 执行。
  5. **#5（滚动圆弧统一按 90° 校验腿长且静默失效）**：[`include/route.h`](include/route.h)、[`src/route.c`](src/route.c)、[`include/main.h`](include/main.h)、[`src/main.c`](src/main.c) 重写 `corner_arc_check()` 按实际转角校验出弯直道 `>= 2*R*tan(|target|/2) + 4 cm`，并新增 `CornerArcDisabledReason` 显式输出到 `g_diagnostics.route_arc_disabled_reason`。
  6. **#6（`VEHICLE_MAX_SPEED_CM_S` 注释漂移与路径表上界缺失）**：[`include/motion_config.h`](include/motion_config.h) 对齐 `240.0f` 注释；[`src/route.c`](src/route.c) 在 `route_init()` 中校验 `cruise_speed <= fminf(VEHICLE_MAX_SPEED_CM_S, WHEEL_TARGET_MAX_CM_S)`。
  7. **#7（`ROUTE_BRAKING` 滑过 `E` 沿用旧确认锚点）**：[`src/route.c`](src/route.c) 在 `begin_action()` 显式处理超 `E` 滑行：越过 `<= enter_tol` 时在当前轮轴重锚定 `arc_entry_override` 启动圆弧，`enter_tol < overrun <= K + enter_tol` 降级切点枢轴 (`arc_brake_fallback_pivot`)，超出 `K + enter_tol` 报 `ROUTE_FAILURE_ENTRY_SPEED`。
  8. **#8（非 90° 圆弧 `arc_progress_rad` 跨 `E` 回跳）**：[`include/route.h`](include/route.h)、[`src/route.c`](src/route.c) 引入 `arc_entry_lead_rad` 锁存跨点前馈角，确保 `arc_progress_rad` 跨越 `E` 严格单调递增。
  9. **#9 / #10（枢轴 3.4° 阶跃与 `settle_rad` 口径不统一）**：[`include/route.h`](include/route.h)、[`src/route.c`](src/route.c)、[`src/line_follow.c`](src/line_follow.c) 抽取统一 `route_corner_arc_settle_rad()`（含 `ODOMETRY_HEADING_SCALE`），并在备用枢轴中以动态缩放后的 `JUNCTION_SETTLE_BAND_RAD`（下限 `0.12 rad`）平滑平方根收敛配合抗低速堵转兜底。
  10. **#11 / #12（`HEXAGON` 缩放不一致与 500 Hz 零滞后角速度统一）**：[`src/line_follow.c`](src/line_follow.c)（及同步 [`test/test_hexagon.c`](test/test_hexagon.c)）使 `HEXAGON` 在 IMU/编码器模式统一使用 `ODOMETRY_HEADING_SCALE`，并将 `HEXAGON`、`corner_arc`、`ROUTE_RECOVERING`、枢轴阻尼切到无 30 ms 滤波滞后的 `yaw_rate_rad_s`（`bar_hold` 保留 `turn_yaw_rate_rad_s`）；同步更新内环注释为 `500 Hz`。
  11. **#13（灰度总线故障静默回放旧帧）**：[`include/control_config.h`](include/control_config.h)、[`include/line_follow.h`](include/line_follow.h)、[`src/line_follow.c`](src/line_follow.c)、[`include/main.h`](include/main.h)、[`src/main.c`](src/main.c) 在 `!gray_ok` 时复位 `gray_sensor` 并通过 `line_follow_set_gray_health()` 屏蔽 `GRAY_NONE`、拦截带故障 `START`，连续 `GRAY_BUS_FAULT_CONFIRM_FRAMES(3)` 帧且超时/超距即停机。
  12. **#14（`ROUTE_REPEAT_COUNT=0U` 导致默认 `STOP` 表死循环）**：[`include/motion_config.h`](include/motion_config.h) 设 `ROUTE_REPEAT_COUNT 1U`；[`src/route.c`](src/route.c) 在 `route_init()` 拒绝“仅 1 项 `STOP` 且 `repeat_count == 0U`”。
  13. **#15（文档同步）**：同步 [`AGENTS.md`](AGENTS.md)、[`README.md`](README.md) 中全部 drift 参数与 `board_config.h` 极性/编码器方向/帧容量/内环频率/新机制说明。
- **验证**：
  - 新增专项测试 [`test/test_deepseek_issues.c`](test/test_deepseek_issues.c) 与脚本 [`test/run_deepseek_issues_tests.sh`](test/run_deepseek_issues_tests.sh) 并接入 [`test/run_host_tests.sh`](test/run_host_tests.sh)。
  - `sh test/run_deepseek_issues_tests.sh`（6 组配置）及全量 `sh test/run_host_tests.sh` **全部 PASS（退出码 `0`）**。
  - 三种 PlatformIO ARM 交叉编译（`-Werror` 下源码零警告）与向量检查全部通过：
    - 默认（`PRESET_ROUTE_ENABLED=0, STEER_INNER_MODE=1`）：RAM `7200 B (35.2%)`，Flash `29948 B (45.7%)`；`SysTick_Handler (08006e3c T)` / `HardFault_Handler (08006e4e T)` 独立于 `Default_Handler (08007528 T)`。
    - `-DPRESET_ROUTE_ENABLED=1`：RAM `7200 B (35.2%)`，Flash `50964 B (77.8%)`。
    - `-DSTEER_INNER_MODE=2`：RAM `7200 B (35.2%)`，Flash `29560 B (45.1%)`。
  - **硬件状态**：未烧录、未下发指令、未实车验证。

---

## 2026-11-29

### 放行 MPU-65xx 家族 WHO_AM_I，修复陀螺仪初始化永久失败
- 根因（实车只读 DAP 读回，未烧录前先诊断）：
  - 本车 MPU 模块 `WHO_AM_I = 0x74`（MPU-6515），而 `mpu6050_init_once()` 的探测循环写死 `who == 0x68U`，
    读到正确 ID 反而判定“未找到”，`init_failure_stage = 2`、`ready = 0`，PC13 持续闪烁，航向永久降级编码器。
  - 该失败被诊断字段自身掩盖：`uint8_t who = 0;` 每个地址重新初始化，0x68 读到 0x74 被拒后继续探 0x69
    （该地址本就无器件），于是 `last_who_am_i` 被写成 0、`last_i2c_error` 被写成 `HAL_I2C_ERROR_AF`，
    现象看起来像“总线 NACK”，把真正原因藏起来了。
- 改动：
  - [`src/mpu6050.c`](src/mpu6050.c)：新增 `who_am_i_supported()`，放行 MPU6050(`0x68`)/MPU6500(`0x70`)/
    MPU9250(`0x71`)/MPU9255(`0x73`)/MPU6515(`0x74`)；这些器件寄存器映射与量程编码与 MPU6050 一致
    （`±2000 °/s` = `0x18U`、16.4 LSB/(°/s)；`±2 g` = `0x00U`、16384 LSB/g），换算无需改动，未知 ID 仍然拒绝。
  - [`src/mpu6050.c`](src/mpu6050.c)：新增 `MPU6050_BUS_SCAN`（默认 `0`）与 `g_imu_scan` 位翻转 I2C 扫描，
    排障时置 1 可扫 `0x08~0x77`，并在 `33 / 100 / 400 kHz` 三档复核 ACK 与 `WHO_AM_I`。不参与控制路径。
  - [`include/motion_config.h`](include/motion_config.h)：新增 `MPU6050_I2C_CLOCK_HZ`（默认 `400000U`，可 `-D` 覆盖），
    替换 `src/mpu6050.c` 中写死的 400 kHz；同文件 `MPU6050_POWER_SETTLE_MS` 恢复 `100U`。
- 验证：
  - 交叉构建 `pio run`（`genericSTM32F103C8`，`-DESC_ENABLED=1`）SUCCESS，源码零警告，
    Flash `29376 B (44.8%)` / RAM `7132 B (34.8%)`。
  - 实车只读 DAP 复核（pyOCD / OpenOCD，halt → 读 → resume → detach，未复位、未改 RAM）：
    `init_failure_stage = 0`、`ready = 1`、`init_attempts = 1`、`last_i2c_status = HAL_OK`、
    `last_who_am_i = 0x74`、`address_7bit = 0x68`、零偏 `27 LSB`、中心跨度 `4 LSB`、
    `heading_source = HEADING_IMU`、`imu_sample_state = OK`（`2657/2657` 帧，`stale/fault/retry = 0`）、
    `task_duration_us = 1000`（预算 `2000`，峰值 `1048`，无计时故障）。
  - 位翻转扫描实测 `0x68` 在 `33 / 100 / 400 kHz` 三档均 ACK 且 `WHO_AM_I = 0x74`，总线健康，故保留 `400 kHz`
    （运行期 15 字节 burst 约 `0.34 ms`；若降到 `100 kHz` 会涨到约 `1.35 ms`，挤占 `2 ms` 控制周期）。
  - **未运行 `sh test/run_host_tests.sh`**：本次排障机为 Windows，无 host gcc / bash，只在 Mac 侧执行。
  - **未改动 `platformio.ini`**。
- 遗留（未在本次修改）：
  - [`include/motion_config.h`](include/motion_config.h) 的 `ESC_ENABLED` 默认仍是 `0`，与 2026-11-28 条目
    “默认设为 `1`”不一致；实车必须 `-DESC_ENABLED=1` 编（或改默认值），否则负压风扇不输出 PWM，电调不响。
  - 实车电调仍不响：DAP 实测 PB11 空载 `5.0%` 占空比（`50 Hz / 1000 µs`）正常，接上电调信号线后被拉至 `0 V`，
    疑为电调未上电（输入 ESD 钳位）或信号线/插头对地短路，属硬件待查，与固件无关。

---

## 2026-11-28

### 开启丢线保护并新增按下 START 后 5 秒延时启动机制
- 改动：
  - [`include/control_config.h`](include/control_config.h)：将 `LOST_LINE_STOP_ENABLED` 默认值设为 `1`（开启纯巡线模式丢线保护：距最后稳定窄线满 `400 ms` 或编码器里程满 `8.0 cm` 触发 `LINE_STOP_LOST` 安全停车，同步切断电机与负压风扇）；新增 `START_DELAY_MS = 5000U`（支持 `-DSTART_DELAY_MS=...` 编译期覆盖，设 `0U` 立即启动）。
  - [`include/start_delay.h`](include/start_delay.h) / [`src/start_delay.c`](src/start_delay.c)：新增非阻塞启动延时状态机 `StartDelay`（处理倒计时、32 位毫秒回绕、重复触发不重置、一次性触发、取消与剩余时间查询）。
  - [`src/main.c`](src/main.c) / [`include/main.h`](include/main.h)：接入按键与 `g_control_request` 启动流程——按下 START 后保持电机与风扇停转等待 5 秒，到期后再进入 ESC 预增压/起步；倒计时期间再次按键或触发 3D 拿起保护（`LINE_STOP_TILT`）立即取消；诊断结构体新增 `start_delay_active` 与 `start_delay_remaining_ms`。
  - [`include/board_config.h`](include/board_config.h) / [`include/motion_config.h`](include/motion_config.h) / [`src/esc.c`](src/esc.c)：将负压无刷电调 PWM 信号引脚由 `PA15 / TIM2_CH1`（`TIM2_PARTIAL_1`）切换为 **`PB11 / TIM2_CH4`**（`TIM2_PARTIAL_2`），并将 `ESC_ENABLED` 默认值设为 `1`（上电即输出 `1000 µs` 解锁脉宽，防止电调丢信号蜂鸣）。
  - [`test/test_start_delay.c`](test/test_start_delay.c) / [`test/run_start_delay_tests.sh`](test/run_start_delay_tests.sh)：新增主机单测并接入 [`test/run_host_tests.sh`](test/run_host_tests.sh)。
- 验证：
  - `sh test/run_start_delay_tests.sh` PASS（ASan/UBSan `-Werror`）；`pio run`（默认 `genericSTM32F103C8`）SUCCESS，Flash `28200 B (43.0%)` / RAM `7592 B (37.1%)`，源码零警告。未烧录与未实车验证。

---

## 2026-11-27

### 删除元件特例并重构为 1 kHz 串级转向控制（外环二次项非线性 PD + 内环陀螺 LADRC / 备选高速 PID）
- 背景：决赛赛道取消全部印刷电子元器件（电阻、三极管、电池极板），核心考验纯高速巡线、物理抗干扰与直道/弯道极限速度。
- 改动：
  - **删除元件与废弃特例**：[`include/gray_sensor.h`](include/gray_sensor.h)、[`src/gray_sensor.c`](src/gray_sensor.c)、[`src/route.c`](src/route.c)、[`src/line_follow.c`](src/line_follow.c)、[`include/control_config.h`](include/control_config.h)、[`include/motion_config.h`](include/motion_config.h) 删除 `gray_is_component_pattern()`、`gray_is_parallel_pair()`、空洞图形放行、`component_recovery`/`component_cross_*`、`COMPONENT_RECOVERY_*`、`ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS`、`JUNCTION_POSE_GRAY_SPREAD`、`HEXAGON_ENTRY_APPROACH_MAX_CM` 死分支等元件与旧赛道特例；`JUNCTION_EVIDENCE_SEPARATED` 现要求中心两路非空 `(o.line_mask & 0x18U) != 0U`，避免斑马线/双平行线误触发路口计数；同步清理了旧元件及旧赛道测试文件，并将 4 个历史未触达测试夹具（[`test/test_mpu6050.c`](test/test_mpu6050.c)、[`test/test_imu_heading.c`](test/test_imu_heading.c)、[`test/fakes/stm32f1xx_hal.h`](test/fakes/stm32f1xx_hal.h)、[`test/test_encoder_hal.c`](test/test_encoder_hal.c)、[`test/test_motor_hal.c`](test/test_motor_hal.c)）对齐当前硬件定义。
  - **转向外环（巡线核心）**：新增 [`include/steer_control.h`](include/steer_control.h) / [`src/steer_control.c`](src/steer_control.c)，实现**二次项非线性 PD**（$u_p = k_{p1} e + k_{p2} s_v |e| e + k_d \dot{e}_{\text{filt}}$，严格 **`I = 0`** 防过弯积分饱和与出弯甩尾），小偏差直道平顺不画龙、大偏差按平方级结合车速增益放大拉回，输出期望偏航角速度 $\omega_{\text{ref}}$（上限 `18.0 rad/s`）。
  - **转向内环（抗干扰核心）**：实现 **1 kHz 陀螺仪偏航角速度闭环**，[`src/main.c`](src/main.c) 直接喂入零相位滞后角速度 `imu.gyro_z_rate_rad_s`。`STEER_INNER_MODE` 编译期二选一：默认 **`1` 一阶 LADRC**（二阶离散 LESO 实时观测并抵消减速带/单轮打滑/侧风/负压波动等总扰动，`LADRC_B0=6.0`、`WC=28`、`WO=90`、`Z2_LIMIT=240`、`Z2_LEAK=23.5`），备选 **`2` 高速位置式 PID**（`YAW_RATE_PID_*`）；IMU 不可用时无缝回退编码器阻尼前馈。
  - **全白/全黑/斑马线 20 ms 历史航向保持**：[`src/line_follow.c`](src/line_follow.c) 新增 16 槽历史航向环形缓冲，遇到全白 `0x00`、全黑 `0xFF` 或多区域斑马线立即冻结外环 PD 切入 `LINE_GAP_HOLD`，锁存**进入干扰前 `HEADING_HOLD_LOOKBACK_MS = 20 ms`** 的历史干净陀螺航向直行直至重新稳定入线；`LINE_GAP_HOLD` 统一走 `outer_targets()` 避免状态切换轮速阶跃。
  - **1 kHz 时基、陀螺 `±2000 °/s` 与隐藏 Bug 修复**：`CONTROL_PERIOD_MS` 设为 `1U`（1000 Hz），`SENSOR_FILTER_SAMPLES` 保留 `3U`（1 kHz 下 2-of-3 多数表决 = 2 ms），`timing_guard` 为 `1000 µs` 预算 / `3000 µs` 单次硬上限；[`src/mpu6050.c`](src/mpu6050.c) DLPF 默认 `2U (98 Hz)`、硬件 `±2000 °/s`（`0x18U`），并将软件合法角速度上界 `MPU6050_MAX_YAW_RATE_RAD_S` 由 **`12.0f` (`687 °/s`)** 提高至 **`34.0f` (`~1948 °/s`)** 消除急弯误降级、`STALE` 帧保留角速度；[`platformio.ini`](platformio.ini) 移除 `-flto`（修复 GCC 7.2.1 下 `SysTick_Handler`/`HardFault_Handler` 退化为 `.weak Default_Handler` 的严重隐患）。
  - 同步更新 [`AGENTS.md`](AGENTS.md)、[`README.md`](README.md)（含 Mermaid 架构与状态图，未做渲染验证）。
- 验证与边界：
  - 主机回归：`sh test/run_host_tests.sh` **全套端到端 PASS**（ASan/UBSan `-Werror`，含新增 [`test/test_steer_control.c`](test/test_steer_control.c) `mode=1,2 × invert=0,1`：1 ms 减速带冲击响应下 LADRC 航向偏移 `0.0519 rad` vs PID `0.0940 rad`）。
  - 交叉构建：`pio run` 默认（`PRESET_ROUTE_ENABLED=0`, `STEER_INNER_MODE=1` LADRC）**Flash `27572 B (42.1%)` / RAM `7348 B (35.9%)`**；`-DPRESET_ROUTE_ENABLED=1` **Flash `49128 B (75.0%)` / RAM `7348 B (35.9%)`**；`-DSTEER_INNER_MODE=2`（PID）**Flash `27184 B (41.5%)` / RAM `7348 B (35.9%)`**；项目源码零警告，`arm-none-eabi-nm` 确认 `SysTick_Handler`（`08006430 T`）与 `HardFault_Handler`（`08006442 T`）独立于 `Default_Handler`（`08006a68 T`）。
  - **未烧录与未实车验证**：仅完成主机与交叉编译检查，实车联调仍须按 [`README.md`](README.md) 第 0 节上电前自查与分级整定参数。

---

## 2026-11-25

### 删除旧赛道预设路径与特例 waypoint，保留全部通用控制与导航算法
- 背景：决赛赛道地图与规则完全改变，清理绑定旧赛道几何的预设路径表与场景特例，为新赛道保留干净的通用算法基线。
- 改动：
  - [`include/motion_config.h`](include/motion_config.h)：`PRESET_ROUTE_ENABLED` 默认改为 `0`（纯高速巡线，填表后置 `1` 即可启用路径规划）；`ROUTE_START_X_CM/Y_CM/HEADING_RAD` 归零为 `(0, 0, 0)`；移除虚线行特例宏（`DASHED_*`）、三极管/短连接特例宏（`TRANSISTOR_*`、`SHORT_LINK_TURN_EARLY_CM`、`EXIT_COMPONENT_EXTEND_ENABLED`）及旧赛道固定环岛几何宏（`HEXAGON_CENTER_X/Y_CM`、`HEXAGON_SIDE_CM` 等）。
  - [`src/route_table.c`](src/route_table.c)：删除旧赛道方案 0~10（`ROUTE_SCHEME_SELECT`）、方案起点锚点与虚线行识别函数，保留 1 项通用 `STOP` 占位模板。
  - [`include/route.h`](include/route.h)、[`src/route.c`](src/route.c)、[`src/line_follow.c`](src/line_follow.c)：移除 `RouteStartPose`、`route_scenario_start_pose`、`route_scenario_dashed_row`、`route_dashed_hold`、`route_entering_dashed_row`、`route_scenario_close_corner` 与 `RoutePlanner`/`HexagonNavigation` 残留旧特例字段；完整保留通用 `waypoint_x_cm/y_cm` 链、硬授权链路、局部 INS 滚动圆弧、紧凑切点枢轴、动态锚定 INS 环岛圆弧、`bar_hold`、弯前减速包络与出弯对齐加速。
  - [`test/run_lite_tests.sh`](test/run_lite_tests.sh)：显式传入 `-DPRESET_ROUTE_ENABLED=1` 以持续验证通用圆弧与 ESC 协同逻辑。
- 验证：
  - 交叉构建：`pio run`（默认 `PRESET_ROUTE_ENABLED=0`）SUCCESS，Flash `22560 B (34.4%)` / RAM `7568 B (37.0%)`；`PLATFORMIO_BUILD_FLAGS="-DPRESET_ROUTE_ENABLED=1" pio run` SUCCESS，Flash `44240 B (67.5%)` / RAM `7568 B (37.0%)`（源码零警告）。
  - 主机测试：`run_lite_tests.sh`（极性 0/1）、`run_control_schedule_tests.sh`、`run_imu_sample_stability_tests.sh`、`run_status_led_tests.sh`、`run_timing_guard_tests.sh` 全 PASS。未烧录与实车验证。

---

## 2026-11-19

### 修复局部惯导（INS）圆弧转弯外冲平行偏线问题，并缩减固件 Flash 占用
- 根因：
  1. `src/line_follow.c` 在圆弧控制中仅对 `HEADING_ENCODER` 启用了 `ODOMETRY_HEADING_SCALE (0.748)` 缩放，IMU 模式下按 `1.0` 计算前馈与差速上限，导致实车在物理转向增益 `0.748` 下曲率前馈偏弱约 25%、实测转弯半径偏大（约 17.4 cm vs 13.0 cm），转弯外冲；同时 `CORNER_ARC_MAX_DIFF_RATIO (0.78)` 与 `CORNER_ARC_RADIAL_KP (0.08)` 余量不足、收尾段直接衰减径向修偏，且 `ROUTE_CLEARING` 无线期间仅按出弯航向保持无局部 INS 横偏收敛，偏出传感器半跨后与白线平行直走。
  2. STM32F103C8T6（64 KB Flash）原固件占 `61,424 B (93.7%)`，主要因 `newlib` 的 `sinf`/`cosf`/`tanf`/`atan2f`/`sqrtf`/`hypotf` 拉入了 Payne-Hanek 降阶表（`two_over_pi` + `__kernel_rem_pio2f`）与软浮点 `double` 库（`__adddf3`/`__subdf3`/`__muldf3`/`__divdf3` 共 ~2.8 KB），且构建未开启 `-flto` 与 `-fno-math-errno`。
- 改动：
  - [`include/motion_config.h`](include/motion_config.h)：`CORNER_ARC_HEADING_KP` `22→26`、`CORNER_ARC_RADIAL_KP` `0.08→0.14`、`CORNER_ARC_RADIAL_MAX_RAD` `0.30→0.45`、`CORNER_ARC_EXIT_DAMPING` `2.5→5.0`、`CORNER_ARC_DIFF_SLEW_CM_S2` `1200→1600`、`CORNER_ARC_MAX_DIFF_RATIO` `0.78→0.86`、`CORNER_ARC_MAX_EXTRA_DIFF_CM_S` `10→18`。
  - [`src/line_follow.c`](src/line_follow.c) 与 [`src/route.c`](src/route.c)：IMU/编码器模式统一使用物理 `ODOMETRY_HEADING_SCALE` 缩放曲率前馈与反馈；外偏（`arc_radius_err_cm > 0.5 cm`）时自适应适度降低轴速（最低 `0.60·v_nom`）收紧曲率、同时保证内轮正转不停止；明显外偏（`> 2.0 cm`）在收尾段保留向内收敛修偏；`ROUTE_CLEARING` 出弯无线保持阶段叠加基于局部 INS 出弯轴（`arc_anchor_x/y_cm` + `line_exit_heading_rad`）的横偏收敛 `JUNCTION_CROSS_KP * across`，消除平行偏线。
  - [`include/fast_math.h`](include/fast_math.h)、[`src/fast_math.c`](src/fast_math.c) 与 [`platformio.ini`](platformio.ini)：新增 STM32 专用纯单精度 `fast_sinf`/`fast_cosf`/`fast_atan2f`/`fast_sqrtf`（主机精度验证：`sin/cos < 4e-7`、`atan2/sqrt < 2e-6`），去除 `tanf`/`hypotf`/`ceilf` 依赖并开启 `-fno-math-errno -fsingle-precision-constant`（**禁用 `-flto`**：GCC 7.2.1 下 `-flto` 会导致 `stm32f1xx_it.c` 中的 `SysTick_Handler` 无法覆盖汇编启动文件里的 `.weak Default_Handler`，造成上电首个 1 ms 中断死循环、PC13 不亮且无法启动）。
  - [`src/route_table.c`](src/route_table.c) 与 [`src/route.c`](src/route.c)：第二次到达右下角 `(345,220)->(375,220)`（方案 1/4/5/8 第 12 行，全长 30 cm）改为显式短连接 `short_link_cm = 30.0f`（方案 1 第 11/12 行关闭圆弧），不再依赖角点灰度检测；当第 11 行左转完成时前置 24 cm 探头已物理越过 30 cm 死角（`short_link_forward_cm + 24 >= short_link_cm - 1`）且未见出口线时，直接按 `blind_short_link` 交棒编码器+IMU 投影直走剩余距离并左转北上，防止进入无意义搜线冲出底边。
  - [`test/test_corner_arc.c`](test/test_corner_arc.c)：新增实车物理轮胎转向增益（`plant_yaw_scale = ODOMETRY_HEADING_SCALE = 0.748`）在 IMU 与编码器双模式下的 `scheme1_row0_row1_row2` 闭环回归用例。
- 验证与边界：
  - 主机测试：[`test/run_corner_arc_tests.sh`](test/run_corner_arc_tests.sh)（ASan/UBSan，8 组含实车 `0.748` IMU 用例）全 PASS；`fast_math.c` 精度与边界测试 PASS；`run_dashed_hold_tests.sh`、`run_imu_sample_stability_tests.sh`、`run_encoder_heading_scale_tests.sh` PASS。
  - 交叉构建：`pio run`（`genericSTM32F103C8`）SUCCESS，Flash 由 `61,424 B (93.7%)` 降至 **`55,668 B (84.9%)`**（减少 `5,756 B`），RAM 由 `11,336 B (55.4%)` 降至 `11,232 B (54.8%)`；已用 `nm` 确认 `SysTick_Handler`（`0x0800d13c T`）等中断向量为强符号，不再落入 `Default_Handler`（`0x0800d578 T`）。未烧录与实车验证。

---

## 2026-11-18

### 重构局部惯导（INS）滚动圆弧转弯（弯前降速、内轮不停转、陀螺仪达角退出与稳定后快速提速）
- 根因：
  1. 原实现与 `13eb63e` 初版仍依赖全局累积 `waypoint` 重建圆弧（表长偏移如第 1 行 `30 cm` 会系统平移切点），并以 `predicted = heading_err + yaw_rate * 0.05 <= 0.05` 在约 `77°` 提前几何交棒，而不是由陀螺仪判定达到设定角度。
  2. 在编码器降级/高差速条件下，固定 `CORNER_ARC_ENTER_TOL_CM = 2.0 cm` 不足覆盖约 70 ms 电机响应滞后，且差速缺乏相对名义曲率的超调限幅；收尾段未接入 `decel_engaged` 撤前馈与减速轮负积分清零，导致外轮在达 90° 时仍维持高轮速过冲；转弯中误置 `f->exit_accelerating = true` 且常直行不清理 `arc_just_exited`；此外，圆弧出弯切点比单轮枢轴多沿出弯段前进 `~6–8 cm`，`anchor_next_segment()` 未回退原点时会令后续 `L_geom - 5` 短段错失段距门禁。
- 改动：
  - [`include/motion_config.h`](include/motion_config.h)：`CORNER_ARC_DIFF_SLEW_CM_S2` `900→1200`、`CORNER_ARC_MAX_DIFF_RATIO` `0.85→0.78`、`CORNER_ARC_SETTLE_RAD` `0.55→0.45`，新增 `CORNER_ARC_CONFIRM_LAG_CM (1.5f)`、`CORNER_ARC_ENTRY_LEAD_S (0.090f)`、`CORNER_ARC_MAX_EXTRA_DIFF_CM_S (10.0f)`、`CORNER_ARC_SETTLE_ACCEL_RAD_S2 (16.0f)`、`CORNER_ARC_SETTLE_DAMPING (4.5f)`、`CORNER_ARC_EXIT_TOL_RAD (0.02f)` 与 `CORNER_ARC_MIN_PROGRESS_RATIO (0.55f)`（经两次实车 DAP 复盘：`d=88.06`/`89.17` 确认帧相对几何角点滞后 2~3 cm 致 `pose_axle_y_cm=-3.52/-3.95 cm` 落在传感器边缘触发偶发丢线，扣除确认滞后并配合入弧前瞻将角点拉回线中）。
  - [`include/route.h`](include/route.h) 与 [`src/route.c`](src/route.c)：扩展 `arc_confirm_cm`/`arc_confirm_heading_rad`/`arc_base_heading_rad`/`arc_corner_cm`/`arc_start_cm`/`arc_exit_speed_cm_s`/`arc_settle_rad`；确认路口时锁存局部 INS 状态，在 `begin_action()` 跳过 `turn_approaching` 并对齐 `hbase`；`corner_arc_update()` 按 `max(2.0, v * 0.075)` 补偿入弧滞后，收尾带线性衰减径向微调，取消预测早退改为由陀螺仪到达设定角（`arc_turn >= target - CORNER_ARC_EXIT_TOL_RAD` 且弧长 `>= 0.55·R·target`）判完成；`anchor_next_segment()` 减去 `extra_out = clamp(arc_out - track/2, 0, R + 4)` 对齐下一段段距基准；对准完成后清零 `arc_just_exited`。
  - [`src/line_follow.c`](src/line_follow.c)：统一 `ROUTE_EXECUTING` 局部 INS 圆弧控制，结合角速度平方收尾包络、平方根衰减前馈、非对称差速限幅（保两轮正目标、内轮全程正转）与减速轮负积分清零；收尾及刚出弯超速时同步开启 `decel_engaged`；取消转弯内误置 `exit_accelerating`，改由 `post_turn_aligning` 确认 3 帧居中且航向/角速度收敛后解锁 `400 cm/s²` 快速提速；`ROUTE_CLEARING` 期间短暂无线保持 `arc_exit_speed_cm_s`。
  - [`test/test_corner_arc.c`](test/test_corner_arc.c)：扩展覆盖不进 `turn_approaching`、`ROUTE_BRAKING` 滑行保持确认点锚定、出弯未对准（含电阻/偏线）保持 `50 cm/s²` 至 3 帧稳定后切 `400 cm/s²`、`100→50` / `160→64` / 自定义 `+60°` / 方案 1 跨段 `135 cm` 与 `45 cm` 门禁闭环验证，以及全程内轮目标与物理轮速严格 `> 0`。
- 验证与边界：
  - [`test/run_corner_arc_tests.sh`](test/run_corner_arc_tests.sh)（ASan/UBSan，8 组 `invert=0/1 × imu=0/1 × pose=0/1`）全 PASS；`test_turn_speed_unlock.c` 第 2/3/4 节（含第 4b 节滚动圆弧速度断言）8 组全 PASS；`run_dashed_hold_tests.sh`、`run_encoder_heading_scale_tests.sh`、`run_r25_wide_exit_tests.sh`、`run_timing_guard_tests.sh`、`run_control_schedule_tests.sh`、`run_status_led_tests.sh`、`run_imu_sample_stability_tests.sh` 与 `test_hexagon.c` 均 PASS。
  - `sh test/run_host_tests.sh` 依次通过 `run_timing_guard_tests.sh`、`run_control_schedule_tests.sh`、`run_corner_arc_tests.sh`、`run_status_led_tests.sh`、`run_imu_sample_stability_tests.sh` 与 `test_hexagon.c` 后，停在 `13eb63e` 遗留表值漂移红测 `run_ins_hexagon_tests.sh`（`test_ins_hexagon_schemes.c:369`）；`pio run`（`genericSTM32F103C8`）零警告 SUCCESS（Flash 63680 B / RAM 11336 B），`git diff --check` 通过。未改动 `src/route_table.c`；未烧录与实车验证。

---

## 2026-11-16

### 竞速直线优化（`opt/speed`）：`>=3` 口长直行过元件与路口不降速、提速 `160 cm/s` 及弯前闭环刹停
- 根因：
  1. 长直行过印刷元件与中间路口会依次触发多处降速：`passing_without_exit` 把目标与 `braking_slew` 压到 `COMPONENT_RECOVERY_SPEED_CM_S(60)`、中段 `bar_hold` 把双轮封到 `step.turn_speed`（28/50 cm/s）、`enter_clear` 对非目标过口也置 `post_turn_slow = p->pose_mode` 导致离口 2 cm 后速度跌至 `JUNCTION_EXIT_SPEED_CM_S(20)`、退出 `abnormal` 清零速度环积分、非位姿宽线/多区域按 `AMBIGUOUS_SPEED_CM_S(80)` 限速。
  2. 提速至 `160 / 190 cm/s` 后，原速度环在弯前减速段仍持续叠加稳态巡航前馈 `target * SPEED_FEEDFORWARD` 与加速段积累的正向积分，抵消了标定 `BRAKING_SAFE_DECEL_CM_S2(115)` 所依赖的无驱动滑行减速度，导致到角点实测轮速高出 `turn_speed` 数十 cm/s。
- 改动：
  - [`include/motion_config.h`](include/motion_config.h)：新增 `ROUTE_FAST_STRAIGHT_MIN_JUNCTIONS(3U)` 及弯前撤前馈参数 `BRAKING_DECEL_ENGAGE_LEAD_CM_S(4.0f)`、`BRAKING_DECEL_FF_SCALE(0.22f)`、`BRAKING_DECEL_STEER_MIN_CM_S(1.2f)`。
  - [`include/route.h`](include/route.h) 与 [`src/route.c`](src/route.c)：新增 `route_bar_hold_caps_speed()` 区分角点横杠与 `>=3` 口中段非角点保持；修复 `enter_clear` 在 `passing_junction && junction_count >= 3` 时不再置 `post_turn_slow`。
  - [`include/speed_control.h`](include/speed_control.h) 与 [`src/speed_control.c`](src/speed_control.c)：新增 `speed_control_update_decel(..., decel_engaged, ...)`，弯前减速激活时清正向积分并撤共模巡航前馈（贴近目标保留 `0.22` 平滑前馈及 `diff > 1.2 cm/s` 转向外轮差速前馈，避免微小偏航噪声触发 TB6612 单轮短刹）。
  - [`src/line_follow.c`](src/line_follow.c)：对 `junction_count >= 3` 行跳过中间过口 `60` 限速与中段 `bar_hold` `turn_speed` 限速、保留滚动过元件的速度环积分及非位姿歧义段 `base_speed`、在弯前包络生效且实测轮速接近/高于包络时置 `decel_engaged`，并让 `bar_hold` 在非位姿编译下共用有界失线窗口。
  - [`src/route_table.c`](src/route_table.c)：仅将方案 1/4/8/9 中 `junction_count >= 3` 的长直行 `cruise_speed` 升至 `160`；所有 `junction_count < 3` 行与全部 `turn_speed` 原样保留。
- 验证与边界：新增 [`test/test_fast_straight_no_slowdown.c`](test/test_fast_straight_no_slowdown.c) 与 [`test/run_fast_straight_tests.sh`](test/run_fast_straight_tests.sh)（接入 `test/run_host_tests.sh`），`invert=0/1 × imu=0/1 × pose=1/0` 共 8 组 ASan/UBSan 全 PASS（覆盖 `160` 与 `190 cm/s` 过元件/路口零降速、`<3` 口原样保留、全几何弯前刹停）；更新 [`test/test_transverse_bar_hold.c`](test/test_transverse_bar_hold.c) `side_pass` 断言（42/44 PASS，仅既有 `loss_guard` 红测未变）；19 个定向套件全 PASS；`sh test/run_host_tests.sh` 跑通前 6 组（含 `run_fast_straight_tests.sh`）后停在既有红测 `run_turn_speed_unlock_tests.sh:143`；`pio run` SUCCESS（Flash 58892 B / RAM 11288 B）。未烧录、未实车验证。

---

## 2026-11-15

### INS `R = 32.5 cm` 匀速圆弧重构 `HEXAGON` 环岛通行（`feat/INS-hexagon`）
- 目标与几何：将 `HEXAGON` 由六边形多边折线+沿环灰度巡线重构为基于惯导（里程计 + IMU 航向，兼容编码器降级）的
  `HEXAGON_ARC_RADIUS_CM = 32.5f` 匀速圆弧方案；从北向南（方案 1/5/10，`Q13(345,110) -> V0(345,165)`）
  及逆时针镜像（方案 2/6，`+360°` CW / `-360°` CCW）入环切点起绕圆一周回到 `x = 345` 出环切线。
- 固件改动：
  - [`include/motion_config.h`](include/motion_config.h)：新增 `HEXAGON_ARC_RADIUS_CM (32.5f)`、`HEXAGON_ARC_APPROACH_CM (30.0f)`、
    `HEXAGON_ARC_HEADING_KP (24.0f)`、`HEXAGON_ARC_RADIAL_KP (0.04f)`、`HEXAGON_ARC_RADIAL_MAX_RAD (0.25f)`、
    `HEXAGON_ARC_YAW_DAMPING (1.5f)`、`HEXAGON_ARC_EXIT_TOL_RAD (0.05f)`、`HEXAGON_ARC_MIN_PROGRESS_RATIO (0.75f)`。
  - [`include/route.h`](include/route.h) 与 [`src/route.c`](src/route.c)：扩展 `HexagonNavigation` 圆心与圆心角跟踪字段；
    `hexagon_update()` 在 `ENTERING` 直行 `turn_approach_cm` 到 `V0` 后，以实测轮轴位姿及相对 `entry_heading` 解缠绕的
    计划切线 `hbase` 动态锚定圆心，执行径向闭环修正直至转角/弧长/圆心角全部达标后进入 `ROUTE_CLEARING`
    （保留 `!pose_mode` `HEXAGON_EXITING` 兼容）；前段枢轴交接补充 `adjacent_close_or_hexagon()`，
    出环后一行在达段距门禁后放行 `>=4` 路目标历史并清除横移锁存。
  - [`src/line_follow.c`](src/line_follow.c)：`HEXAGON` 与 `pose_mode` 离口期间复位/暂停灰度位置 PID 并通过
    `route_owns_gray_loss()` 免疫无线（`0x00`）/多区全杠（`0xFF`/`0x66`/`0x99`）/分支伪交叉（`R14`、`~287°`）；
    对称混合 `left/right = axle ± diff`（`axle` 跟踪 `turn_speed`），`HEADING_ENCODER` 降级按 `ODOMETRY_HEADING_SCALE`
    缩放前馈与纠偏增益以匹配 [`src/odometry.c`](src/odometry.c)；紧跟 `HEXAGON` 的下一行扩展 `after_hexagon` 有界失线窗口。
  - [`src/route_table.c`](src/route_table.c)：更新方案 1/2/5/6/10 的 `HEXAGON` 行第 9 列 `turn_approach_cm = HEXAGON_ARC_APPROACH_CM` 与注释，未改其它行、其它方案或生成脚本。
- 文档与验证：重写 [`docs/hexagon.md`](docs/hexagon.md) 并同步 `README.md` / `AGENTS.md`；
  新增 [`test/test_hexagon.c`](test/test_hexagon.c)、[`test/test_ins_hexagon_schemes.c`](test/test_ins_hexagon_schemes.c)
  与 [`test/run_ins_hexagon_tests.sh`](test/run_ins_hexagon_tests.sh)（已接入 `test/run_host_tests.sh`）。
  `sh test/run_ins_hexagon_tests.sh` 12 组 ASan/UBSan 全 PASS，`pio run` SUCCESS（Flash 58000 B / RAM 11288 B）；
  `sh test/run_host_tests.sh` 跑过前 5 项（含 `run_ins_hexagon_tests.sh`）后停在既有红测 `run_turn_speed_unlock_tests.sh:143`；
  无任何硬件烧录、DAP 操作或电机实车测试。

---

## 2026-11-14

### 解锁转弯轮速限制：路径表 `turn_speed` 与滚动转弯速度直接生效（Issue #20）
- 根因：原固件在入口速度门禁（`entry_speed_limit_at`）、全排横线保持（`route_bar_hold_active`）、`ROUTE_EXECUTING` 单轮枢轴外轮目标、环岛（`hexagon_update`）及已证明出口的新图形确认段中均套用了 `fminf(..., JUNCTION_SETTLE_SPEED_CM_S=28)`，滚动圆弧又写死为 `CORNER_ARC_SPEED_CM_S=45`，导致修改 `src/route_table.c` 中的 `turn_speed`（如快速方案 5/7 的 `64.0f` 或上调任意行转弯速度）被 28/45 cm/s 钳死而无效。
- 改动：移除上述转弯执行、入口门禁、弯前包络、横线保持、转前直走、滚动圆弧与环岛枢轴路径中的 `JUNCTION_SETTLE_SPEED_CM_S` / `CORNER_ARC_SPEED_CM_S` / `HEXAGON_SPEED_CM_S` 封顶，统一按本行 `fminf(step.turn_speed, WHEEL_TARGET_MAX_CM_S)` 执行；`include/motion_config.h` 中 `JUNCTION_SETTLE_SPEED_CM_S` 保留同名兼容并升至 `WHEEL_TARGET_MAX_CM_S(500)`。
- 边界：未改动 `src/route_table.c` 现有表值与 `corner_arc_enabled`（仍全部 `false`，方案 1/2/4/6/8/9/10 的 `28`、方案 3 的 `18`、方案 0 的 `20` 行为完全不变，方案 5/7 的 `64` 及后续手工修改立即生效）；非圆弧枢轴出弯 `ROUTE_CLEARING` / `post_turn_slow` 仍保留 `min(turn_speed, JUNCTION_EXIT_SPEED_CM_S=20)`，出口搜索仍保留 `min(turn_speed, JUNCTION_EXIT_SEARCH_SPEED_CM_S=16)`。
- 验证：新增 `test/run_turn_speed_unlock_tests.sh`（接入 `test/run_host_tests.sh`）覆盖 `invert=0/1 × imu=0/1 × pose=0/1` 共 8 组 ASan/UBSan 配置（34,016 项断言全 PASS）；定向跑 `run_transverse_bar_hold_tests.sh`（44/44）、`run_dashed_hold_tests.sh`（10/10）、`run_short_link_exit_capture_tests.sh`（12/12）、`run_r25_wide_exit_tests.sh`、`run_pose_turn_distance_tests.sh`、`run_pose_exit_search_tests.sh`（16/16）、`run_encoder_heading_scale_tests.sh`、`test_hexagon.c` 全 PASS；`sh test/run_host_tests.sh` 跑完前序套件后按既有状态停在 `run_scheme9_q4_approach_tests.sh`（方案 9 首行注释导致 `route_count==16`）；`pio run` SUCCESS（Flash 58152 B / RAM 11268 B）。未烧录、未实车验证。

---

## 2026-11-13

### 方案 1 起跑锚点误用环岛测试锚点：第 10 行 HEXAGON `EXIT_LOST`
- 现场：方案 1（`ROUTE_SCHEME_SELECT 1`）跑到第 10 行（`HEXAGON`）停车。只读 DAP（halt→读→resume→detach）：
  `route_index=10/30`、`ROUTE_FAILED/ROUTE_FAILURE_EXIT_LOST`、`distance≈1196.4 cm`、
  `entry_cm=1149.2`、`origin=1118.76`、段进度 77.6 cm、`junctions_seen=2`；
  最后 640 ms 轨迹全为 `RECOVERING`、`line_mask=0`、`raw_mask=0xFF`。
  链式反推：`entry_cm + HEXAGON_ENTRY_APPROACH_MAX_CM(35) + 恢复 12 cm = 1196.2 cm`，
  与停车里程 1196.4 吻合——入环阶段没看见位姿到达 V0，`ENTRY_SPEED` 后恢复超限转 `EXIT_LOST`。
- 根因：`src/route_table.c` 的环岛测试锚点分支把**方案 1**也写进去了（`bbc125f` 起，
  `04e93b2` 又加入方案 10），方案 1 因此从生产起点 `P(0,110)` 朝北变成 `(345,110)` 朝南，
  位姿与真实赛道整体旋转 180°。前 10 行靠灰度照走，到第 10 行 `HEXAGON` 时位姿距固定环岛几何
  （右顶点 `(345,165)`、中心 `(310,165)`）数百 cm。方案 1 = 方案 4 表 + 第 10 行 `HEXAGON`，
  方案 4 已从 P 完赛，方案 1 必须同样锚在 P。
- 改动：锚点分支只保留方案 8/10；方案 1/2/3/4/5/6/7/0 走 `ROUTE_START_*`
  （`P(0,110)` 朝北）。未改环岛几何/门限/速度。
- 验证：`test_ring_test_start_pose.c` 以 `-DROUTE_SCHEME_SELECT=1` 单独编译运行 PASS（8 checks，
  `start_x/y/heading` 恢复为 `0/110/-π/2`）；`pio run` SUCCESS（方案 1：Flash 57744 B / RAM 11260 B）。
  `run_ring_test_start_pose_tests.sh` 仍在**方案 8 分支**失败：方案 8 当前提交表把 `HEXAGON` 行注释掉，
  夹具仍断言 `route[0].action==HEXAGON`/`route_count==2`——既有过期夹具，本轮未改。
- 边界：只读现场的解释依赖读取时 ELF；本轮读完后本地已用修复版重建，故未保留“片上与本地一致”的
  sha256 结论。片上 `start_x/y/heading=(345,110,π/2)` 与 `steps[9..12]`（含 `HEXAGON`）解码与方案 1 源码一致，
  结构体布局未因本次常量改动变化，现场结论按读取时布局解释。未烧录、未实车复测。

### Q4 起转再延后 3 cm（方案 1/4/8/9）
- 现场：方案 4 运行到 Q4（x95 南下、右转）时起转偏早，转完丢线（用户描述 + 轨迹图，本节未读 DAP）。
- 改动：`src/route_table.c` 的 `TURN_Q4_STRAIGHT_CM` 由 `TURN_TRANSISTOR_STRAIGHT_CM + 1`（15 cm）改为 `+ 4`（18 cm）；
  方案 1 的 Q4 行从裸 `TURN_TRANSISTOR_STRAIGHT_CM` 改为引用该宏，方案 4/8/9 原本已引用。
  **只动这一行**：段距、其它行第九列、三极管角点枢轴规则、阈值全部未改。
- 边界：15→18 使 Q4 枢轴（轮目标切换点）后移 3 cm；方案 9 的同一行同宏。方案 5/6 不动。
- 验证：`run_scheme9_q4_approach_tests.sh` 两极性 `checks=13292` PASS（含 15→18 前后差 3 cm 的对照），
  `run_scheme9_start_tests.sh` 需 scheme 9 首行有效（当前工作树把该行注释掉，故 18/20），
  `run_dashed_hold_tests.sh`、`short_link_edge/exit_capture/two_turn`、`passing_corner_handoff`、
  `transverse_bar_hold`、`bottom_right_turn`、`pose_*` 全 PASS；`pio run` SUCCESS（Flash 57616 B / RAM 11260 B）。
  未烧录、未实车复测。

---

## 2026-11-12

### 虚线整行固定航向 + Q4 起转参数共用
- 结论：进入虚线的转弯确认出口后即保持出口轴；虚线行的 FOLLOW/CANDIDATE/非目标 CLEARING 全部沿本行固定方向，冻结灰度 PID，短划、空白与位姿横偏不改变航向。末端横杠要求至少 6 路且仍须连续帧、位移与段距门禁。
- 参数：方案 4/9 的 Q4 共用 `TURN_Q4_STRAIGHT_CM = TURN_TRANSISTOR_STRAIGHT_CM + 1`（15 cm，比用户给定 17 cm 提前 2 cm）。
- 证据：[dashed-axis-q4-approach](docs/evidence/2026-11-12-dashed-axis-q4-approach/README.md)。未烧录、未实车复测。

### R25 空心电阻压在出口杆下：宽线不算歧义
- 现场：y40 行左转后立即停车，`EXIT_RECAPTURE`、`line_mask=0x7F`、`region_count=1`。
- 结论：只放宽**上限**（`COMPONENT_CROSS_MS/CM` 一次性延长），不动 `capture_line_ms` 基准（旧写法无符号相减溢出，导致“一看到电阻就超时”）。宽线 + 航向与出口轴对齐按“出口已过”交棒。短连接再提前 `SHORT_LINK_TURN_EARLY_CM=1.0`。
- 证据：[r25-wide-exit](docs/evidence/2026-11-12-r25-wide-exit/README.md)。仅覆盖该行，未烧录。

### 虚线行短划空白不按丢线停车
- 结论：`DASHED_HOLD_LOSS_MS/CM = 3200 ms / 50 cm`、`DASHED_NODE_MIN_WHITE=6`；虚线行短划不驱动位置 PID，用位姿航向保持；持续空白仍在放宽窗口内停车。
- 边界：放宽只覆盖虚线行与其入口弯；上一弯的横向残差不主动消除。
- 证据：[dashed-gap](docs/evidence/2026-11-12-dashed-gap/README.md)、[dashed-resistor](docs/evidence/2026-11-12-dashed-resistor/)。未烧录。

### 三极管角点（Q16/Q18/Q22）枢轴按“确认点”定位
- 现场：确认点→起转走了 23.35 cm（几何应为 16.85 cm），Q16 晚 5.6 cm。
- 结论：三极管角点行枢轴改 `min(corner − track/2, d_confirm + TRANSISTOR_NODE_APPROACH_MAX_CM − TRANSISTOR_PIVOT_LEAD_CM)`，累积里程只作上限；不动段距门禁与原点语义（否则 Q18 提前转、R19 被拉进窗口）。可调旋钮 `TRANSISTOR_PIVOT_LEAD_CM`（正=更早）。
- 未全绿：`run_q22_turn_origin_tests` 4/6，属夹具按旧枢轴点标定。
- 证据：[q16-pivot-center](docs/evidence/2026-11-12-q16-pivot-center/README.md)、[transistor-pivot-center](docs/evidence/2026-11-12-transistor-pivot-center/)、[q16-fail](docs/evidence/2026-11-12-q16-fail/)、[q22-pivot-late](docs/evidence/2026-11-12-q22-pivot-late/)、[q22-extra-junction](docs/evidence/2026-11-12-q22-extra-junction/)。

### PC13 蓝灯运行期每秒复查陀螺仪
- 结论：初始化前熄灭，成功常亮、失败立即闪烁；运行期每秒复查，`imu.ready && heading_source==HEADING_IMU` 常亮，否则 250 ms 亮/灭闪烁。SysTick 只计数置标志，判定与闪烁相位在控制循环 `status_led_update()` 非阻塞推进（中断里不读 I²C）。
- 边界：不报告单帧抖动/`STALE`；未烧录，核心板极性未实测（`STATUS_LED_ACTIVE_LOW` 可覆盖）。
- 证据：[status-led-runtime](docs/evidence/2026-11-12-status-led-runtime/README.md)。

### R17 后 95 cm 行晚一口：保留前一弯出口方向位移
- 结论：仅该特例，从前一弯开始枢轴时启用 close-corner tracking，出口确认用 `d − 出口轴位移` 建立下段原点；门禁与 `原点 + 95 + 5` 同基准。同时取消“直走距离必须恰好 9 cm”的匹配条件。
- 验证：`run_r17_turn_origin_tests.sh` 48 组轨迹 PASS（旧源码 4 构建均失败）。
- 边界：合成连续轨迹，非现场重放；不能补偿打滑/尺度/真实横偏。证据：[r17-corner-match](docs/evidence/2026-11-12-r17-corner-match/README.md)、[r17-live-exit](docs/evidence/2026-11-12-r17-live-exit/)、[r17-pivot-footprint](docs/evidence/2026-11-12-r17-pivot-footprint/)。

### issue #10：运行期 MPU6050 改成一次 15 字节连读
- 结论：`0x3A` 起一次 15 字节 burst（`burst[0]`=状态位），同一 5 ms 周期不再做两次阻塞事务；最坏阻塞 4 ms → 2 ms。2 ms 超时、重试、有效性检查全部保留。
- 证据：[imu-single-burst](docs/evidence/2026-11-12-imu-single-burst/README.md)。

### issue #9：无新样本不再永久降级编码器
- 结论：采样分 `OK/STALE/FAULT_I2C/FAULT_DATA`；`STALE` 保持上一帧航向不降级；I²C 连续 3 帧才降级（`HEADING_FALLBACK_I2C`），数据非法仍立即降级；连续 100 ms 无新样本升级为停摆。降级后不自动恢复。
- 证据：[imu-sample-stability](docs/evidence/2026-11-12-imu-sample-stability/README.md)、[imu-midrun-live.txt](docs/evidence/2026-11-12-imu-midrun-live.txt)。

---

## 2026-11-11

### 右上三极管后电阻紧接转角（用户授权特例）
- 结论：`route_scenario_close_corner()` 按表内容（95 cm、−90°、非圆弧、配置正直走、前一行 215/220 cm 北上）把枢轴放到几何角点；不改段距门禁、计数与第 9 列数值，方案 2/6 的 95 cm 行不受影响。
- 同轮：普通（非短连接）出口搜索的同侧偏边确认从 250 ms/6 cm 收到 100 ms/0.5 cm（仍要求单区 ≤3 路、逐帧航向差 ≤0.30 rad）。
- 验证：`run_close_resistor_corner_tests` 64/64 PASS（`--before` 36 PASS/28 FAIL）；`run_ordinary_exit_edge_tests` 46/46。
- 证据：[upper-right-transistor](docs/evidence/2026-11-11-upper-right-transistor/)。

### 元件保持 / 相邻角点 / 30 cm 短连接三处修复
- 结论：①门禁前 ≥4 路分支首帧锁入口航向、按本行 `turn_approach_cm` 有界直走；②位姿 passing CLEARING 满 2 cm 后保留真实中心走廊（3 帧/20 ms/0.3 cm）并把当帧交回候选；③显式短连接出口接受同侧 ≤3 路偏边，但须 3 帧、50 ms、0.5 cm 且逐帧航向合格；位姿近角点退出也必须先拿到真实出口。
- 证据：[two-left-turns](docs/evidence/2026-11-11-two-left-turns/)。

### 方案 8 环岛测试起跑锚点
- 结论：环岛几何是绝对坐标，方案 8 起跑锚点改到 `(345,110)` 朝南；`route_update_pose()` 的前伸杆/期望航向按 `start_heading_rad` 换算（P 朝北时与原值逐位等价）。
- 边界：烧方案 8 后必须把车摆在该点朝南；未烧录。
- 证据：[ring-scheme8-entry](docs/evidence/2026-11-11-ring-scheme8-entry/README.md)。

### PC13 蓝灯上电常亮（后被运行期复查取代）
- 结论：`status_led_init()` 先写灭灯电平再切输出；初始化成功常亮。现行为见 2026-11-12 条目。证据：[status-led](docs/evidence/2026-11-11-status-led/)。

---

## 2026-11-10

### Q13 前 30 cm 短连接停车
- 结论：仅显式短连接出口把位置门限放到 ±3（观测中心约 ±1.65 cm），每帧仍须 ≤3 路、单区、邻接采样、航向差 ≤0.30 rad、连续 3 帧；普通搜索仍 ±2。期限 1200 ms/12 cm 与空间检查优先。
- 证据：[q13-short-link-stop](docs/evidence/2026-11-10-q13-short-link-stop/)。

### 方案 1 索引 7 右下角：段距 275 → 265 cm
- 结论：旧门禁晚 7.5 cm，角点被计成通过。仅该行改 265（新门禁比角点提前 2.46 cm）。表值参与 waypoint 累加，后续角点沿本段移动 10 cm；生成器仍会写回 275，不要直接重跑覆盖手工表。
- 证据：[bottom-right-left-turn](docs/evidence/2026-11-10-bottom-right-left-turn/)。

### 段距门禁补上“杆半跨”（`ROUTE_GATE_LOOKAHEAD_CM = 24 + 3.85 = 27.85 cm`）
- 现场：第 2 行角点节点在 `d=620.28` 确认，旧门禁 621.65，差 1.37 cm 被判“通过型”丢弃，随后 30 cm 无线停车。
- 结论：门禁改按探头最外通道计；语义不变（仍是“正段距先达标 + 之后确认节点授权”），枢轴位置不动。
- 证据：[row2-turn-gate](docs/evidence/2026-11-10-row2-turn-gate/README.md)、[route-row1-no-turn](docs/evidence/2026-11-10-route-row1-no-turn/)、[row5-turn-failure](docs/evidence/2026-11-10-row5-turn-failure/)、[row6-no-turn](docs/evidence/2026-11-10-row6-no-turn/)、[row3-transistor-turn](docs/evidence/2026-11-10-row3-transistor-turn/)、[positive90-left](docs/evidence/2026-11-10-positive90-left/)。

### 三极管正面横线首帧锁航向
- 结论：滤波后全排 `0xFF` 即锁航向+里程、暂停灰度 PID（`bar_hold`），跨候选取消/非目标过口/2 cm 后 FOLLOW 都不恢复；只有原候选连续确认且距离门禁已满足才把首帧基准交给动作。EXECUTING 内不能新建保持。
- 证据：[transistor-bar-hold](docs/evidence/2026-11-10-transistor-bar-hold/README.md)（`--before` 16 PASS/18 FAIL）。

### 索引 3 距离优先 + 到角后有界出口搜索
- 结论：185 cm 行必须距离先达标、再由确认节点授权，计数 3 不提前放行。位姿普通枢轴满角仍无出口时进入 `turn_exit_search`：冻结灰度 PID、按出口航向直行、双轮 ≤`min(turn_speed,16)`，3 帧合格出口才交接，1200 ms/12 cm 到限停车。
- 证据：[count3-no-right](docs/evidence/2026-11-10-count3-no-right/)。

### `RouteStep` 第 9 列 = 转弯前直走总距离
- 结论：`turn_approach_cm` 从全排横线首帧（无横线则由节点确认）起算，包含候选确认与入口减速行程；正值直接使用，不叠加全局接近距离；0 保留旧行为。普通直角/三极管角点分别用 `TURN_RIGHT_ANGLE_STRAIGHT_CM` / `TURN_TRANSISTOR_STRAIGHT_CM`。

### 方案 A：段距门禁按探头里程 + 枢轴接近 17 cm
- 结论：`ROUTE_GATE_LOOKAHEAD_CM` 默认 = 前伸 24 cm；`TURN_PIVOT_APPROACH_CM` 恢复几何值 `24 − track/2 = 17 cm`（旧记录“用户要求 10 cm”被用户否认，已作废）。三极管行第 9 列由生成器标注 `+4 cm`（V 形斜臂提前量）。
- 验证：方案 1 从“卡在 index 0”变为 index 0→2 都转过，仍在 index 2 失败（仿真）。未烧录。

### 位姿不再否决可见窄线（换赛道第 1 条）
- 结论：`gray_plausible()` 去掉“与位姿期望位置的权重差”否决，单区域窄线一律可信；位姿只否决宽线/多区域/图形/无线。旧规则把表内无动作的折线按住直行，导致 35.1 cm 后丢线。
- 代价：印刷笔画、环岛斜边这类 2~3 路单区域可能被短暂跟随（已明确接受）；缓解应做“按行标记”，不要恢复全局否决。

### 换赛道硬编码审查 + 表行数上限
- 结论：`ROUTE_MAX_STEPS` 32 → 64，且超限在 `route_init` 直接判非法（旧实现只是静默关闭位姿导航）。其余硬编码清单见 README「更换赛道移植清单」。

### 普通转弯必须距离达标且确认灰度路口
- 结论：删除 FOLLOW 中前杆到 waypoint / 距离 fallback 的独立授权；距离 0 的行保留计数授权。位姿不再能单独授权普通动作。

### 位姿模式全黑不再豁免丢线停车
- 结论：`line_mask==0` 无条件 arm 有界丢线窗口（2000 ms/30 cm），不再以 `pose_cross` 超限为前提。旧实现可让车在 8 路全黑下按巡航速度盲行。

### 转弯点改由表内段距决定 + 非 90° 自定义角必须转到设定角
- 结论：仅非 90° `CUSTOM_TURN` 增加“必须先走满段距”的交棒门禁；90° 枢轴/圆弧保留前杆提前量。位姿提前退出不再给非 90° 自定义角 0.12 rad 余量（改为 0.02 rad 且不要求灰度出口线）。新增 `JUNCTION_SETTLE_MAX_ERR_RAD=0.06` / `SETTLE_MIN_DIFF_CM_S=6.0`，避免尾段两轮同速。
- 证据：[turn-before-distance](docs/evidence/2026-11-09-turn-before-distance/)（该轮 11-09 深夜延续到 11-10 凌晨）。

### 方案 0 第一步转弯晚 4 cm
- 结论：滚动转弯起转早 δ 会让出弯线与真实线平行偏移 δ，只调触发阈值无效；把该行 `segment_length_cm` 由 230 改为 **234**（表约定几何−5，物理 239）。

### 编码器降级估角系数 0.641 → 0.748
- 结论：同一条 90° 行“有时正好、有时 105°”只能解释为估角偏小；`ODOMETRY_HEADING_SCALE = 0.641 × 105/90 ≈ 0.748`。只改轮差→航向换算，不动轮距/距离系数/控制律。标定步骤：读 `handoff_turn_rad` + 量实际角度反算。
- 证据：[encoder-heading-scale](docs/evidence/2026-11-10-encoder-heading-scale/README.md)。

### DAP 无法烧录：探针字符串描述符 stall
- 结论：不是端口占用；`ioreg` 能枚举但 EP0 字符串请求 Pipe error。判为探针固件/USB 链路（供电、线材、hub、目标板过流）。`tools/free_dap.sh --check` 新增该分支。证据：[dap-upload](docs/evidence/2026-11-10-dap-upload/README.md)。

---

## 2026-11-09

### 提速 A1–A3
- 结论：弯前减速改连续包络 `base ≤ sqrt(vt² + 2·a_safe·d)`（末 4 cm 仍硬压到 vt）；`TARGET_RISE_CM_S2` 160→400、`BRAKING_TARGET_JERK_CM_S3` 800→2000；通过型节点 `COMPONENT_RECOVERY_SPEED_CM_S` 16→60（出弯低速速度钳加 `&&!passing_junction`，两者必须同时改）。仿真七组完赛时间 −6 s 左右。
- 边界：400/2000 无实车依据；台架若实测驱动加速度只有 ~250，把 rise 回调 300。
- 证据：[speed-without-stability](docs/evidence/2026-11-09-speed-without-stability/)。

### 环岛提速（24→28 / 直边 45）
- 结论：`HEXAGON_SPEED_CM_S` 是枢轴速度，被当全程速度用；新增 `HEXAGON_LEG_SPEED_CM_S=45`（按 `a_safe` 向下一顶点做包络）、`HEXAGON_PIVOT_LEAD_CM=4`、`HEXAGON_TURN_KP/DAMPING=40/2.0`。环岛 13.35→10.28 s。停在 28/45 是因为 r14 元件通过距离余量只剩 ~1 cm。

### 路径表扩到 8 组
- 结论：新增方案 4（走虚线不进环岛）与 5/6/7（1/2/3 的快速版）；生成器支持每方案 `cruise/turn` 与显式 `STRAIGHT`。方案 5 cruise 被 Q18 覆盖锁在 ≤220，方案 6 在 ≥180 时环岛入口失稳，反向减速默认保持关闭。
- 证据：[four-new-routes](docs/evidence/2026-11-09-four-new-routes/)、[fast-reverse](docs/evidence/2026-11-09-fast-reverse/)。

### 手推 60 cm 里程标定（DAP 只读）
- 结论：用只读 DAP 记录手推直线里程，复核距离尺度。证据：[push-calib](docs/evidence/2026-11-09-push-calib/)。

---

## 2026-11-08

### 实测标定写回：满速 190 / a_safe 115 / 弧速 45
- 结论：9 组滑行标定 `a≈119+0.34v`；断驱点 `pwm/v≈1.33` → 满 PWM≈190 cm/s。写回 `VEHICLE_MAX_SPEED_CM_S=190`（前馈随之 1.34）、`BRAKING_SAFE_DECEL_CM_S2=115`（0.8×min）、`CORNER_ARC_SPEED_CM_S=45`（滚弯物理上限 `sqrt(14.9·a)`）；删除死常量 `CORNER_ENTRY_DECEL_CM_S2`。
- 边界：新前馈下能到 160，需满电复测 120/160 档再定 cruise。

### 黑线晃动：混速器修复
- 结论：正常 `LINE_TRACKING` 不再按“实测外轮/目标外轮”压内轮（原逻辑把共同欠速放大成 141 cm/s 差速）；改由 `TRACKING_SPEED_LEAD_CM_S=10` 限制共同外轮目标。中间版本（只删补偿不加约束）会让方案 1 idx4 丢线。

### 直行不纠偏：灰度 PID 被位姿航向顶替
- 结论：位姿直行分支不再用“位姿线段 + 航向误差”产生转向；单条窄线走位置 PID，IMU 只做 `STRAIGHT_YAW_DAMPING` 阻尼。`gray_plausible()` 在位姿横偏 >`ROUTE_WAYPOINT_GATE_CM` 时不再否决可见窄线。

### 在线上启动就左转
- 结论：①表内第 0 行段长被误改成 0 → waypoint 退化到起点前 5 cm；②START 时相对航向非 0，位姿写死“朝北”把角点算到车后。修复：START 重锚航向零点+里程（`imu_heading_offset_rad`）、段长 0 行禁止位姿交棒、加 30 cm 滞后上限。

### 黑线无法启动：控制周期计时误锁
- 结论：旧实现用 1 ms 分辨率判“达到 5 ms”，START 那周期跨 tick 被读成超预算并永久锁故障。改为 DWT 精确测量，单周期 ≥5 ms 只记录，连续 2 周期或单次 ≥10 ms 才锁存；只在受控行驶 arm。

### DAP 被残留 openocd 占用
- 结论：CMSIS-DAP 是 USB 设备，`lsof` 看不到占用；占用者一定是持有 3333/4444/6666 的 openocd。统一用 `sh tools/free_dap.sh`（列表→kill→adapter-only 验证）。不要 `nohup openocd &` 后不管。

### 制动标定准备（P0-3）
- 结论：只加 `braking_accel_min_cm_s2` 诊断与操作手册，未改 `a_safe`。关键约束：`a_safe` 同时是滚弯上限 `v_arc ≤ sqrt(14.9·a)`。

### 新建标定工程 car_stm32_calib
- 结论：独立工程复制速度环与机械常量，跑 80/120/160 加速→断驱→`a=v0²/(2d)`。是拷贝不是引用，主工程改速度环后要同步。

### 滚动转弯（rolling corner）
- 结论：90° 普通转角改与两段相切的圆弧（R=13），差速 `v·track/(2R)`，单动作 1445→470 ms；出弯 0.05 s 提前交棒。证据：[rolling-turn](docs/evidence/2026-11-08-rolling-turn/)。

### 第一次左转起转里程只读
- 结论：现场只读确认起转里程与表值关系。证据：[left-turn-distance](docs/evidence/2026-11-08-left-turn-distance/)。

---

## 2026-11-07

### 位姿导航（编码器+IMU）：两条参考路线整圈完成
- 结论：waypoint 链由起点 + 表内累积推导；FOLLOW 灰度优先、位姿有界兜底；环岛用 30°+5×60°+30° 姿态多边形；`pose_enabled=false` 可退回旧灰度-only 夹具。
- 当时的仿真整圈：方案 1 29/29 段（155.5 s，27/27 元件）、方案 2 27/27 段（148.7 s，26/27）；后续提速轮次再降到 −26%（具体数字见证据文件，不要引用本条）。
- 证据：[pose-navigation](docs/evidence/2026-11-07-pose-navigation/README.md)、[course-verify](docs/evidence/2026-11-07-course-verify/)。

### 换电机 MG310（1:10、12 V）
- 结论：空载轮速 ≈5.5 m/s、扭矩减半；`COUNTS_PER_WHEEL_REV` 1560→780、`ODOMETRY_DISTANCE_SCALE` 3.05→1.525（乘积不变，纯记账）。赛道段长 190 cm 内 5 m/s 不可达，瓶颈是转弯。后期实测又改为 1064 计数/1.0，见 11-08 条目。

### 距离 −5 cm + 节点触发规则
- 结论：表内段距 = 几何 −5 cm，让距离提前达标、由随后确认的路口授权；计数是动作唯一授权，距离只做速度/包络与搜口。表改为由 `test/new_track_routes.json` 生成。
- 边界：整圈仍未完成（虚线方案卡 Q6 后 `EXIT_LOST`，不走虚线卡第 18 步 `EXIT_RECAPTURE`）；关键教训是 8 路杆半跨 3.85 cm 会让樞軸早于真实转角约 4.7 cm，且“改一个弯会连带影响别的行”。

### 新版赛道（375×220）与首个完整闭合圈
- 结论：中线左半 y=140、右半 y=110；x=95 为 0..140/170..220；x=245 止于 170；x=275 止于 110；环岛中心 (310,165)、右顶点 (345,165)。元件 footprint 遮线、只保留白色符号笔画。仿真首个整圈 51.97 s。元件尺寸按图样 55% 缩放属**仿真标定假设**。

### 三张正式赛道路径表
- 结论：方案 1（全元件 30 步/2710 cm，HEXAGON −300°）、方案 2（不走虚线 30 步/2680 cm，+300°）、方案 3（去环岛 25 步/2550 cm）。全部为图纸推算初值。

### 方案 1 Q4 漏计与非目标过口航向
- 结论：①平滑同侧抑制对 CENTER_BRANCH 加宽度资格（≤3 路），四路以上恢复强候选；②普通 ±90° 捕线后相邻非目标候选使用临时“几何出口轴” `entry_heading+turn_target`（误差 ≤0.6 rad 才引用，回正 0.10 rad 或低 yaw 0.15 释放，24 cm/新目标/START/RECOVERING 清空）。
- 证据：[q6-stop](docs/evidence/2026-11-06-q6-stop/)、[pass_heading 回归](test/test_pass_heading.c)。

### 第 7 步右下角 + 减速惯性
- 结论：`JUNCTION_TARGET_FALLBACK_CM=15` 只允许“计数仍不足 + 前探头进入本段最后 15 cm + 轴未越段长 + 非 STRAIGHT”的最终动作；距离耗尽的搜索节点仍不授权。仿真恢复滑行式减速（保零目标、按 tau 衰减），删除“≤0.5 cm/s 才放行”实验。
- 未修：入环前 30 cm 短段（轴在 361.8、探头已在 345 线后方）。证据：[step7](docs/evidence/2026-11-07-step7/)。

### 电阻首节点误转
- 结论：授权回到“计数 OR 距离任一达到 + 随后确认的真实灰度节点”，距离不合成节点；转弯必须达到设定净角度，提前看见电阻上端不得捕线/退出；达成后无线沿目标航向有界直行（1200 ms/12 cm）。同时确认编码器估角系数应下调（0.77→0.641，后被 0.748 取代）。
- 证据：[resistor-node](docs/evidence/2026-11-07-resistor-node/)、[turn-early-recheck](docs/evidence/2026-11-07-turn-early-recheck/)。

### 实车首跑：位姿抢主控 / 首弯过转
- 结论：位姿模式 FOLLOW 改灰度优先；弯前减速用段内剩余距离；出弯横向容差 3→8 cm 并取消“航向过 90°”兜底。
- 证据：[oversteer](docs/evidence/2026-11-07-oversteer/)。

### 顶部/右上角现场（计数与距离授权）
- 证据：[top-left-stop](docs/evidence/2026-11-07-top-left-stop/)、[top-right-count](docs/evidence/2026-11-07-top-right-count/)。

### 方案 1/1+2 起跑现场
- 证据：[scheme1-start](docs/evidence/2026-11-07-scheme1-start/)、[scheme12-start](docs/evidence/2026-11-07-scheme12-start/)、[start-on-black](docs/evidence/2026-11-07-start-on-black/)。

### 提速参数扫描
- 结论：234 组仿真实验，两条路线都能完赛的最快配置；到边界后需滚动转弯 + 按速度缩放的前视/增益。证据：[speed-sweep](docs/evidence/2026-11-07-speed-sweep/README.md)、[speed](docs/evidence/2026-11-07-speed/)。

---

## 2026-11-06

### 总段距离语义与生成式路径表
- 结论：`segment_length_cm` = START/上次动作完成点到目标灰度触发点的总长，中间节点不重建；≤100 cm 默认 60 cm/s，>100 用表速与包络。生成器 `test/sync_new_track_routes.py` 支持 `--check`。

### 首弯出口横移被误计数
- 结论：`0x38→0x30→0x70` 是同一段单线横移；同侧平滑抑制从 EDGE 扩到宽度 ≤3 的 CENTER_BRANCH，连续 3 帧中心恢复才解除；反侧/分离分支仍走原规则。C/TS 共有缺口，分别修复。
- 证据：[simulator-repair](docs/evidence/2026-11-06-simulator-repair/)。

### 仿真器移植差异（独立问题）
- 结论：捕线强制原转向最小差速、普通丢线截止缺失、`LINE_STOPPED` 显示成暂停、HUD 世界/相对角混排——都属于 TS 移植问题，不得据此认定实车根因。仍保留“减速扣 24 cm”和“元件只绘制不采样”两处模型差异。

### 全程重标定与 30 cm 短段
- 证据：[full-course](docs/evidence/2026-11-06-full-course/)、[short-link](docs/evidence/2026-11-06-short-link/)、[official-route](docs/evidence/2026-11-06-official-route/)、[new-track](docs/evidence/2026-11-06-new-track/README.md)、[distance-margin](docs/evidence/2026-11-06-distance-margin/)。

---

## 2026-11-05 及更早

- **2026-11-05 路口计数与“见口就转”**：只读 DAP 现场 `junctions_seen=4`、三次 `ACTION_TIMEOUT`。结论：`junction_count>0` 时计数是唯一授权；±90° `CUSTOM_TURN` 与 LEFT/RIGHT 同几何，捕到连续居中窄出口即交回位置 PID。
- **2026-11-05 首段冲出/普通动作失线/首弯失败**：BRAKING 零目标后无线转 RECOVERING 的源码缺口；普通 EXECUTING/CLEARING 不因失线直接停车；短段转弯全段限 16 cm/s。
- **2026-11-04 总段距离 + 最多节点导航 / 独立审查三项修正**：目标动作完成点锁存下段原点；非目标 CLEARING 继续本段包络；RECOVERING 只在进入或失线时复位 PID。
- **2026-11-03 HEXAGON 显式六边形动作**：有符号净累计航向、独立入环/沿环/出口 FSM、必须 `corner_arc_enabled=false`。
- **2026-11-02 机械参数更新与提前入弯**：轮径 6.5 cm、轮距 14 cm、前伸 24 cm；转弯外轮目标从动作开始即限 `min(turn_speed,16)`；同侧强中心分支允许 2 帧提前确认。
- **2026-10-31 元件处停车分型与有界直行**：弱候选 4 帧/0.15 cm；一次 12 cm/1200 ms 低速保持航向穿越图形。
- **2026-10-30 路口计数/速度重构、IMU 降级授权、计时保护、启动故障系列**：`junction_count` 取代距离窗口；IMU 失败降级编码器而不阻塞 START；反向反馈左右独立确认；速度斜坡被位置曲线钳死（`braking_slew` 钳位删除）；编码器 3.3 V 线脱落是“转一下就停”的实车根因。
- **2026-10-23 至 10-19**：距离比例 1.53（后被 1.0+轮径标定取代）、离口去重、转弯出口有界角度、路径循环次数、双环/PWM 开关、巡检极性与引脚分配。

> 以上老条目对应的 `docs/evidence/2026-10-*`、`2026-11-0{0..4}-*` 目录已按归档规则删除；需要原始日志时用 `git log -- docs/evidence/<date>-<slug>` 取回。

---

## 归档规则（2026-11-13 起）

1. `docs/evidence/` 只保留 2026-11-05 及以后的现场/回归证据，且必须有 `README.md` 或在本索引登记。
2. `docs/evidence/README.md` 是索引；`docs/evidence/SHA256SUMS` 是校验和（`sh tools/evidence_checksums.sh` 重新生成）。
3. 二进制（`*.elf/*.bin/*.core/*.png/*.jpg/*.csv`）按 LFS 或附件管理：运行 `sh tools/evidence_lfs_migrate.sh` 前请先安装 `git-lfs`。
4. 新规则写进 `AGENTS.md`；旧规则移入本文件，只保留结论与证据链接。
