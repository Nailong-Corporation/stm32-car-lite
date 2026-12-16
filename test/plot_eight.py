"""EIGHT_TRACE=1 sh test/run_finals_lap_tests.sh field | python3 test/plot_eight.py >docs/eight-ins.svg"""
import math
import sys

# 首条均匀地面、居中、2.5 cm 线宽轨迹。坐标单位 cm，原点在 X 正上方的入口轴上。
samples = []
done = False
for line in sys.stdin:
    if done or not line.startswith("T 3 0 "):
        continue
    _, _, _, time, index, state, *values = line.split()
    if index == "28" and state in ("0", "1"):
        continue
    samples.append((int(index), int(state), *map(float, values)))
    done = index == "32"
if not done:
    sys.exit("未找到完整 FIELD 八字轨迹")
cy = 76.94208842938134
fy = 2 * cy + 15
trigger = next(r for r in samples if r[0] == 31 and r[6] > 0)
end = samples[-1]
cross = min(math.hypot(r[2], r[3] - cy) for r in samples)
path = " ".join(f"{r[2]:.2f},{r[3]:.2f}" for r in samples[::5] + [end])
# 参考切线按图示的两环最外点 -33 / +34 和穿 X 的 30° 方向构造。
r = 40 * math.sqrt(3) - 33
x = -40 * math.sqrt(3) + 1.5 * r
y = cy + 18 / math.sqrt(3)
print(f"""<svg xmlns="http://www.w3.org/2000/svg" width="928" height="928" viewBox="-54 0 928 928">
<title>八字全段惯导 · A138 关扇仿真</title>
<rect x="-54" width="928" height="928" fill="#0b1e3a"/>
<g font-family="PingFang SC,Microsoft YaHei,sans-serif" fill="#f6faff">
<text x="36" y="49" font-size="27" font-weight="bold">八字入口到回程长直线</text>
<text x="36" y="81" font-size="16" fill="#a6c4e4">A138　关扇　线宽 2.5 cm　居中起跑　均匀地面</text>
<g transform="translate(240 144) scale(4)" fill="none" stroke-linecap="round" stroke-linejoin="round">
<path stroke="#f5f8ff" stroke-width="2.5" opacity=".86"
 d="M-51 0H25L40.451 47.553 0 {cy} -34.641 96.942V136.942L-5.296 153.884H25V{fy}H-51
 M-5.296 0L-34.641 16.942V56.942L0 {cy} 40.451 106.331 25 153.884"/>
<path stroke="#27d8e7" stroke-width=".82" stroke-dasharray="1.4 1.6"
 d="M-5.296 0L{x} {cy+x/math.sqrt(3)-math.sqrt(3)*r}A{r} {r} 0 0 0 {x} {cy+x/math.sqrt(3)}
 L18 {y}A32 32 0 0 1 29.713 131.047L16.528 153.884A30 30 0 0 1 -9.453 {fy}H-38"/>
<polyline stroke="#ff704e" stroke-width="1.25" points="{path}"/>
<path stroke="#ff704e" stroke-width="1.2" d="M{end[2]+3} {end[3]-2}l-3 2 3 2"/>
<g fill="#ffc45a" stroke="#0b1e3a" stroke-width=".45">
<circle cx="{samples[0][2]}" cy="{samples[0][3]}" r="1.55"/>
<circle cx="{trigger[2]}" cy="{trigger[3]}" r="1.55"/>
</g></g>
<g stroke-width="4"><path d="M462 147h46" stroke="#ff704e"/>
<path d="M462 188h46" stroke="#27d8e7" stroke-dasharray="6 5"/>
<path d="M462 229h46" stroke="#f5f8ff" stroke-width="8"/></g>
<g font-size="17">
<text x="526" y="153">现场模型仿真轮轴</text><text x="526" y="194">按红线拟合的参考切线</text>
<text x="526" y="235">赛道白线</text>
<text x="460" y="326" fill="#a6c4e4">距交叉点最近</text><text x="460" y="367" font-size="30">{cross:.2f} cm</text>
<text x="460" y="437" fill="#a6c4e4">末弧起转时的法向投影</text><text x="460" y="478" font-size="30">{trigger[5]:.2f} cm</text>
<text x="460" y="548" fill="#a6c4e4">交给长直线巡线时</text>
<text x="460" y="589" font-size="26">横偏 {abs(end[3]-fy):.2f} cm</text>
<text x="460" y="630" font-size="26">航向误差 {abs(end[4]):.2f}°</text>
<text x="460" y="742" fill="#ffc45a">黄色点标记入口授权和末弧触发</text>
<text x="460" y="782">穿过短横线时保持惯导</text>
<text x="460" y="815">到角后再直行至少 12 cm</text>
</g>
<text x="36" y="893" font-size="15" fill="#a6c4e4">单圈仿真示例　·　轮差偏航响应来自历史 DAP，平移假设无侧滑。图中未使用实车位置测量。</text>
</g></svg>""")
