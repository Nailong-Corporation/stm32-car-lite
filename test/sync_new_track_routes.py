#!/usr/bin/env python3
"""Generate C and bundled TS tables from geometric lengths, subtracting 5 cm once."""
import json
import math
import os
import re
from pathlib import Path
import sys

root = Path(__file__).resolve().parent.parent
# The checkout may live in a git worktree outside Documents/PlatformIO, so the
# old relative parents[2] lookup is not reliable. Prefer an explicit override,
# then the documented sibling location, then the historical path.
_candidates = [
    os.environ.get('STM32_SIM_DIR'),
    str(root.parents[1] / 'Documents' / 'stm32car_simulator'),
    str(root.parents[2] / 'stm32car_simulator'),
    str(Path.home() / 'Documents' / 'stm32car_simulator'),
]
simulator = next((Path(p) for p in _candidates if p and (Path(p) / 'src/sim/route_parser.ts').exists()), None)
if simulator is None:
    raise SystemExit('simulator checkout not found; set STM32_SIM_DIR')

manifest = json.loads((root / 'test/new_track_routes.json').read_text())
margin = manifest['distance_margin_cm']
cruise_default = int(manifest.get('cruise_speed_cm_s', 60))
turn_default = float(manifest.get('turn_speed_cm_s', 16.0))
assert margin == 5
header = '''#include "route.h"

/* 灰度确认路口后，转弯前继续直走的总距离（cm）。 */
#define TURN_RIGHT_ANGLE_STRAIGHT_CM  4.0f
#define TURN_TRANSISTOR_STRAIGHT_CM   6.0f
#define TURN_Q4_STRAIGHT_CM (TURN_TRANSISTOR_STRAIGHT_CM + 4.0f)

/* 字段：最多路口数、转弯速度、动作、巡航速度、右正左负角度、圆弧开关、总段距离、短段几何长度、
 *       转弯前直走总距离（turn_approach_cm，非追加量）。
 * 普通行：正段距必须达到后再确认灰度节点；距离为0才按计数授权，位姿不独立触发。
 * short_link_cm>0：明确标注的短连接，使用前一路口确认后的有界编码器/航向投影；长度不减5。
 * turn_approach_cm>0：确认灰度路口后保持入口航向直走的总距离，含入口减速行程及非90°自定义角。
 * 显式短连接仍按短段几何定位；STOP/STRAIGHT/HEXAGON 不使用此直走距离。
 * 电阻及其他印刷图形参与节点计数，使用连续证据及离口去重。
 * 所有行距离 = 图纸几何长度 - 5 cm；原始长度见 test/new_track_routes.json。
 * 传感器前伸 24 cm，短段节点可能在上一动作内通过，计数需逐段回放校准。
 * 方案 0：保留四步调试路线；1：走虚线全元件；2：不走虚线；3：外框测试圈。
 * 正式方案仍在仿真调试中，不能据表名宣称已经完赛或实车验证。
 * 地图：375x220，Q6(245,140)，右中线 y110，环岛中心(310,165)，P(0,110)。
 * 本文件由 test/sync_new_track_routes.py 生成。
 */
#ifndef ROUTE_SCHEME_SELECT
#define ROUTE_SCHEME_SELECT 9
#endif

/* 起跑位姿锚点：方案 8 的环岛测试必须锚在环岛北侧入口 (345,110) 朝南，
 * 否则 HEXAGON 的固定环岛中心 (310,165) 离车约 380 cm，入环阶段 35 cm 后
 * 必然 ENTRY_SPEED。其它方案仍用生产的 P(0,110) 朝北。 */
#if (ROUTE_SCHEME_SELECT == 9)
static const RouteStartPose route_scenario_pose={375.0f,220.0f,-1.570796327f};
#elif (ROUTE_SCHEME_SELECT == 8)
static const RouteStartPose route_scenario_pose={345.0f,110.0f,1.570796327f};
#else
static const RouteStartPose route_scenario_pose={ROUTE_START_X_CM,ROUTE_START_Y_CM,
    ROUTE_START_HEADING_RAD};
#endif
const RouteStartPose *route_scenario_start_pose(void) { return &route_scenario_pose; }

const RouteStep route[] = {
'''

# Printed-元件紧接转角特例（用户 2026-11-11 明确授权）：顶边西行 95 cm 行，
# R17 电阻与 (275,0) 角点间距小于 8 路杆前伸量，旧规则会把两者合成一个路口。
# 按段长/角度/前一长段定位，不绑定行号或直走距离的具体数值。
CLOSE_CORNER_FOOTER = '''
/* 几何枢轴特例：R17 后的 95 cm、紧接的 Q18 45 cm、随后的 Q16 45 cm 与 Q22 245 cm。
 * 按相邻段内容识别，不绑定索引或正直走距离的具体值。保留前一弯的出口轴位移，
 * 段距门禁与角点前半轮距的枢轴使用同一原点，避免目标图形在门禁前被当作过口。
 * 三极管 L 形角点（Q16/Q22 所在顶边）只在车轴快到角点时才能给出中心+分支证据，
 * 若按“确认点 + 配置直走距离（14 cm）”起转，枢轴中心就落过角点，出弯与目标线
 * 平行偏开，探头再也压不到线。因此同一链上的角点必须共用“角点前半个轮距”的
 * 几何规则，与确认时刻无关。方案 1/4/5/8/9 的这四行内容相同，规则一并生效。 */
/* 虚线行：进入虚线的那一行是 35 cm + 40 cm 短连接，虚线行紧随其后（75 cm）。 */
bool route_scenario_dashed_row(const RouteStep *step)
{
#if (ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 4 || \\
     ROUTE_SCHEME_SELECT == 5 || ROUTE_SCHEME_SELECT == 8 || ROUTE_SCHEME_SELECT == 9)
    for(size_t i=1;i<route_count;++i) {
        const RouteStep *r=&route[i];
        if(step!=r) continue;
        if(r->segment_length_cm!=75.0f || r->angle_deg!=90.0f) return false;
        const RouteStep *prev=&route[i-1];
        return prev->segment_length_cm==35.0f && prev->short_link_cm>0.0f;
    }
#endif
    (void)step;return false;
}

bool route_scenario_close_corner(const RouteStep *step)
{
#if (ROUTE_SCHEME_SELECT == 1 || ROUTE_SCHEME_SELECT == 4 || \\
     ROUTE_SCHEME_SELECT == 5 || ROUTE_SCHEME_SELECT == 8 || ROUTE_SCHEME_SELECT == 9)
    for(size_t i=1;i<route_count;++i) {
        const RouteStep *r=&route[i];
        if(step!=r || r->action!=CUSTOM_TURN || r->corner_arc_enabled ||
           r->short_link_cm!=0.0f || r->angle_deg!=-90.0f ||
           !(r->turn_approach_cm>0.0f)) continue;
        float prev=route[i-1].segment_length_cm;
        if(r->segment_length_cm==95.0f && (prev==215.0f || prev==220.0f))
            return true;
        if(i>=2 && r->segment_length_cm==45.0f && prev==95.0f) {
            const RouteStep *prior=&route[i-1];
            float long_leg=route[i-2].segment_length_cm;
            if(prior->action==CUSTOM_TURN && prior->angle_deg==-90.0f &&
               !prior->corner_arc_enabled && prior->short_link_cm==0.0f &&
               prior->turn_approach_cm>0.0f &&
               (long_leg==215.0f || long_leg==220.0f)) return true;
        }
        if(i>=2 && r->segment_length_cm==245.0f && prev==45.0f) {
            const RouteStep *prior=&route[i-1];
            if(prior->action==CUSTOM_TURN && prior->angle_deg==-90.0f &&
               !prior->corner_arc_enabled && prior->short_link_cm==0.0f &&
               prior->turn_approach_cm>0.0f && route[i-2].segment_length_cm==65.0f)
                return true;
        }
        /* Q16：紧接 Q18(45) 与 65 cm 横段的 45 cm 三极管角点。它若在自己的角点上
         * 起转，出口就晚半个轮距，245 cm 段的原点整体后移，Q22 枢轴便落到自己
         * 的角点上而不是角点前半个轮距。 */
        if(i>=2 && r->segment_length_cm==45.0f && prev==65.0f &&
           route[i-2].segment_length_cm==45.0f) return true;
    }
#endif
    (void)step;return false;
}
'''

# Rolling corner (2026-11-08) is disabled as of 2026-11-10: the user asked for
# corner_arc_enabled=false on every row, i.e. every 90 degree turn is a stopped
# pivot again.  The C/TS arc code stays compiled but no table row enables it.
CORNER_ARC_RADIUS_CM = 15.0
CORNER_ARC_MIN_LEG_MARGIN_CM = 4.0

# Printed transistors (simulator src/track/map_data.ts q4/q6/q11/q13/q16/q18/q22).
# Select the total straight approach by corner type. A transistor passed on a
# straight leg does not change the approach at the leg endpoint.
TRANSISTOR_CORNERS_CM = [(95.0, 0.0), (345.0, 0.0), (275.0, 50.0),
                         (95.0, 140.0), (345.0, 110.0), (245.0, 140.0), (150.0, 170.0)]
TRANSISTOR_CORNER_TOL_CM = 1.0


def arc_flag(angle, length, next_length, short_link, next_short_link):
    """2026-11-10：所有行关闭滚动圆弧，一律走枢轴（参数保留以稳调用点）。"""
    return False


def at_transistor(x, y):
    return any(abs(x - qx) < TRANSISTOR_CORNER_TOL_CM and abs(y - qy) < TRANSISTOR_CORNER_TOL_CM
               for qx, qy in TRANSISTOR_CORNERS_CM)


def corner_approach(wx, wy):
    return 'TURN_TRANSISTOR_STRAIGHT_CM' if at_transistor(wx, wy) else 'TURN_RIGHT_ANGLE_STRAIGHT_CM'


def advance(wx, wy, wh, angle, geometric):
    """Mirror of route_start(): waypoint = previous corner + geometric * heading."""
    wx += geometric * math.cos(wh)
    wy += geometric * math.sin(wh)
    wh += math.radians(angle)
    return wx, wy, wh


def row(count, angle, geometric, note, turn=None, cruise=60, short_link=0, arc=False,
        action=None, turn_approach='TURN_RIGHT_ANGLE_STRAIGHT_CM'):
    if turn is None:
        turn = globals().get('turn_speed_default', 16)
    if action is None:
        action = 'STOP' if angle == 0 else 'HEXAGON' if abs(angle) > 180 else 'CUSTOM_TURN'
    length = geometric - margin
    assert length > 0
    arc_text = 'true ' if arc else 'false'
    if action not in ('LEFT', 'RIGHT', 'CUSTOM_TURN'):
        turn_approach = '0.0f'
    return (f'    {{ {count}, {turn:.1f}f, {action:11s}, {cruise:3}, {angle:7.1f}f,{arc_text}, {length:6.1f}f, {short_link:.1f}f, {turn_approach}}},'
            f' /* {note}；几何 {geometric:g} - 5 = {length:g} cm */\n')

body = '#if (ROUTE_SCHEME_SELECT == 0)\n'
debug_rows = [(1,50,-90,60),(4,200,-90,180),(2,200,-90,60),(3,200,0,200)]
_wx, _wy, _wh = 0.0, 110.0, -math.pi / 2
for n, (count, cruise, angle, length) in enumerate(debug_rows):
    nxt = debug_rows[n+1][3] - margin if n+1 < len(debug_rows) else None
    _wx, _wy, _wh = advance(_wx, _wy, _wh, angle, length)
    body += row(count, angle, length, f'调试 {n}', turn=50, cruise=cruise,
                arc=arc_flag(angle, length, nxt, 0, 0), turn_approach=corner_approach(_wx, _wy))
for key, scheme in manifest['schemes'].items():
    if key == '9':
        raise SystemExit('scheme 9 is maintained in src/route_table.c; do not regenerate it from geometry')
    body += f'\n#elif (ROUTE_SCHEME_SELECT == {key})\n    /* {scheme["name"]} */\n'
    scheme_cruise = int(scheme.get('cruise_speed_cm_s', cruise_default))
    scheme_turn = float(scheme.get('turn_speed_cm_s', turn_default))
    steps = scheme['steps']
    short_steps = scheme.get('short_link_steps', [])
    wx, wy, wh = 0.0, 110.0, -math.pi / 2
    for n, step in enumerate(steps):
        count, angle, geometric, note = step[0], step[1], step[2], step[3]
        action = step[4] if len(step) > 4 else None
        short_link = geometric if n in short_steps else 0
        if short_link:
            assert n > 0 and 20 <= geometric <= 40 and abs(angle) == 90
            assert abs(steps[n-1][1]) == 90
        nxt = (steps[n+1][2] - margin) if n+1 < len(steps) else None
        next_short = (steps[n+1][2] if (n+1) in short_steps else 0) if n+1 < len(steps) else 0
        wx, wy, wh = advance(wx, wy, wh, angle, geometric)
        approach = corner_approach(wx, wy)
        if key in ('1', '4', '8') and abs(wx-95) < .01 and abs(wy-140) < .01 and angle == 90:
            approach = 'TURN_Q4_STRAIGHT_CM'
        body += row(count, angle, geometric, f'{n}: {note}', turn=scheme_turn, cruise=scheme_cruise,
                    short_link=short_link, arc=arc_flag(angle, geometric-margin, nxt, short_link, next_short),
                    action=action, turn_approach=approach)
# Scheme 9 preserves the calibrated, handwritten suffix verbatim. This does not
# make regeneration safe for the OTHER handwritten schemes: review those first.
current_table = (root / 'src/route_table.c').read_text()
scheme9 = re.search(r'^#elif \(ROUTE_SCHEME_SELECT == 9\)\n.*?(?=^#elif|^#endif)',
                    current_table, flags=re.MULTILINE | re.DOTALL)
if scheme9 is None:
    raise SystemExit('missing handwritten scheme 9 in src/route_table.c')
body += '\n' + scheme9.group(0)
c_source = header + body + '\n#endif\n};\n\nconst size_t route_count = sizeof(route) / sizeof(route[0]);\n' + CLOSE_CORNER_FOOTER
parser_path = simulator / 'src/sim/route_parser.ts'
parser = parser_path.read_text()
marker = 'export const DEFAULT_ROUTE_TABLE_C = `'
start = parser.index(marker)
end = parser.index('`;', start) + 2
# The browser bundle keeps the debug scheme 0 as its default (firmware_sync.test.ts
# pins this, and the firmware default may point at any competition scheme).
bundled = re.sub(r'(#define ROUTE_SCHEME_SELECT )\d+', r'\g<1>0', c_source)
parser = parser[:start] + marker + bundled + '`;' + parser[end:]
outputs = {root / 'src/route_table.c': c_source, parser_path: parser}
checking = '--check' in sys.argv
for path, expected in outputs.items():
    if checking:
        assert path.read_text() == expected, f'out of sync: {path}'
    else:
        path.write_text(expected)
print('PASS: C/TS route tables match geometric lengths minus 5 cm' if checking else 'Generated C and TS route tables')
