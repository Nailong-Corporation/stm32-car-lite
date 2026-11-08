# 2026-11-08 黑线晃动：正常巡线混速器修复

## 结论与边界

用户报告本次黑线实测晃动严重。检查发现正常巡线混速器能把两轮共同欠速变成巨大的左右轮目标差；数字灰度在中心两路之间切换会交换被压低的轮子。该机制已在主机C回归复现并修复。没有读取本次板上RAM、没有验证板上固件版本、没有烧录、没有操作电机，不能把软件复现等同于本次实车根因已确认或实车晃动已经消失。

## 代码机制

原 `outer_targets()` 先按位置PID请求混速，再在 `|correction| >= 0.1` 且外轮实测低于目标时执行：

```
inner_target = min(inner_target, outer_measured * inner_target / outer_target)
```

这会把共同的速度跟随误差转换成额外差速。最简单的算术例子：外轮目标50、两轮实测20、半差请求+0.099时，目标50/49.802；半差请求+0.100时，目标突然成为50/19.92。过零时突变会切换到另一轮。

本轮临时C基线仅恢复修复前的该条件，保留其它工作树改动，新增回归第一个慢反馈场景即失败：

```
pose=0 frame=0 diff=141.071014 position=1.000000 speed=19.615532 targets=160.000000/18.928988
Assertion failed: (fabsf(diff) < 6.1f)
Original mixer regression return code: -6
```

已有灰度纠偏回归把反馈轮速提高到目标以上，恰好绕开了这层补偿，因此之前通过不能排除此问题。

## 最终改动

- `src/line_follow.c`：正常 `LINE_TRACKING` 不再执行内轮二次压速，保持位置PID与角速度阻尼请求的半差（仍受非负轮速和外轮上限约束）。非TRACKING动作/保持保留原逻辑。
- `include/motion_config.h`：新增 `TRACKING_SPEED_LEAD_CM_S=10`。两轮欠速时，正常巡线的共同外轮目标限制为 `min(原目标, max(0,left_measured,right_measured)+10)`；双轮速度PID仍负责输出PWM。该领先量为待实车标定初值。
- `test/test_straight_gray_steer.c`：保留原有±3纠偏、位姿漂移与丢线断言；扩展长直线夹具，新增位姿开/关、反馈共同偏慢、±1灰度交替、回中与共同速度上限断言，共381项。
- 仿真器的控制器和配置同步，重建浏览器dist。未修改路径表、PID增益、传感器极性或物理模型。
- README更新行为说明和Mermaid数据流；AGENTS追加本轮记录。

仅删去二次补偿的中间版本使方案1在idx4/29发生EXIT_LOST。保留非TRACKING补偿仍未解决，因此不能把这一版本作为交付。加入共同速度上限后，最终版本恢复完整回放；没有放宽完赛断言，也没有改动赛道或转弯门限。

## 验证结果

| 检查 | 最终结果 |
| --- | --- |
| `sh test/run_straight_gray_steer_tests.sh` | ASan/UBSan，381项通过；位姿开/关的±1交替目标轮差峰值均6.000 cm/s；回中后差值<0.1 |
| `sh test/run_host_tests.sh` | 定向回归、parallel、HEXAGON、component recovery、START、IMU、里程、pitch、灰度/PID等通过；既有 `test_motor_hal.c:85` 极性断言退出134，后续未运行，不宣称全绿 |
| `pio run` | SUCCESS；Flash 51420 B / 65536，RAM 10888 B / 20480 |
| 仿真 `node tests/run.mjs` | 退出0；包括三方案整圈和HEXAGON；方案1约74.0 s、27/27元件，方案2为26元件，方案3为14元件 |
| 仿真 `node tests/firmware_parity.mjs` | 七组均通过原完赛合同，所有方案到FINISHED；包含之前失败的5/6 |
| 仿真 `npm run build` | TypeScript + Vite成功，dist已更新 |
| 两项目 `git diff --check` | 通过 |

最终parity输出：

```
PASS: scheme 1, 14800 identical-input C/TS frames, max target error 0.0018 cm/s (0 threshold frames), mean 0.0000; final index 29
PASS: scheme 2, 12682 identical-input C/TS frames, max target error 20.1051 cm/s (1 threshold frames), mean 0.0022; final index 27
PASS: scheme 3, 5672 identical-input C/TS frames, max target error 0.0291 cm/s (0 threshold frames), mean 0.0001; final index 4
PASS: scheme 4, 11491 identical-input C/TS frames, max target error 0.0124 cm/s (0 threshold frames), mean 0.0001; final index 29
PASS: scheme 5, 13925 identical-input C/TS frames, max target error 2.5452 cm/s (0 threshold frames), mean 0.0002; final index 29
PASS: scheme 6, 12939 identical-input C/TS frames, max target error 0.0018 cm/s (0 threshold frames), mean 0.0001; final index 27
PASS: scheme 7, 3239 identical-input C/TS frames, max target error 2.4256 cm/s (0 threshold frames), mean 0.0004; final index 4
```

parity沿用既有容差，并非逐帧逐位完全一致；方案2有一帧目标差20.1 cm/s，落在既有阈值帧容差内。没有修改或放宽测试。

## 实车复测关注点

确认运行新固件后，在同一黑线、相同起点重复测试。正常TRACKING时，位置±1应只产生小幅目标差；共同欠速时目标外轮应随较快实测速度限制到+10 cm/s以内，不再因轻微误差把某一轮目标突然砍到很低。记录灰度位置/掩码、左右目标与反馈、横摆角速度和控制周期，才能区分剩余PID摆振、机械打滑、灰度阈值噪声与其它控制分支。10 cm/s领先量尚未由实车辨识。

## 另记未混入本轮的审查发现

位姿FOLLOW灰度不可用分支仅在位姿横偏>12 cm时arm abnormal，且恢复可能接受单帧窄线；这可能绕过原有丢线期限、限速和稳定恢复合同。该问题与本次晃动的直接因果未确认，未在本轮修改，需独立补充长直线丢线和单帧恢复测试。正常TRACKING之外仍保留原单轮补偿，动作/保持阶段的摆动需按该阶段实测证据继续排查。
