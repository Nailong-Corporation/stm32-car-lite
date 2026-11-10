import re, sys

path = sys.argv[1] if len(sys.argv) > 1 else 'docs/evidence/2026-11-10-row3-transistor-turn/state-supplement.txt'
text = open(path, errors='replace').read()
line = [l for l in text.splitlines() if 'samples = {{' in l][-1]
samples = re.findall(r'\{ms = (\d+),.*?heading_rad = ([-\de.]+), distance_cm = ([-\de.]+), '
                     r'left_speed_cm_s = ([-\de.]+), right_speed_cm_s = ([-\de.]+), '
                     r'route_index = (\d+), junctions_seen = (\d+), counts = \{left = (\d+), right = (\d+)\}, '
                     r'raw_mask = (\d+).*?line_mask = (\d+).*?prefilter_mask = (\d+).*?observation = (\d+).*?'
                     r'route_before = (\d+).*?route_after = (\d+).*?evidence = (\d+).*?sides = (\d+).*?'
                     r'rejection = (\d+).*?heading_source = (\d+).*?candidate_samples = (\d+).*?'
                     r'stop_reason = (\d+)', line)
print(f'{len(samples)} samples')
print('ms  dist   hdg    vL    vR   idx jct  raw  line pre obs rb ra ev sd rj hs cs stop')
for s in samples:
    ms, hdg, d, vl, vr, idx, jct, cl, cr, raw, line_m, pre, obs, rb, ra, ev, sd, rj, hs, cs, sr = s
    print(f'{ms} {float(d):7.2f} {float(hdg):6.3f} {float(vl):5.1f} {float(vr):5.1f} '
          f'{idx:>3} {jct:>3} {int(raw):3d} {int(line_m):3d} {int(pre):3d} {int(obs):3d} '
          f'{int(rb):2d} {int(ra):2d} {int(ev):2d} {int(sd):2d} {int(rj):2d} {int(hs):2d} {int(cs):2d} {int(sr):2d}')
