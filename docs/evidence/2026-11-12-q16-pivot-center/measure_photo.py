"""Minimal PNG reader + measurement of the 2026-11-12 field photo.

Question: after the failed Q22 pivot, how far is the 8-channel bar from the
white line, and how is the car oriented?  Pure stdlib (zlib) because numpy/PIL
are not installed on this machine.
"""
import struct
import sys
import zlib


def read_png(path):
    data = open(path, 'rb').read()
    assert data[:8] == b'\x89PNG\r\n\x1a\n'
    pos = 8
    idat = bytearray()
    width = height = depth = colour = None
    while pos < len(data):
        (length,) = struct.unpack('>I', data[pos:pos + 4])
        kind = data[pos + 4:pos + 8]
        chunk = data[pos + 8:pos + 8 + length]
        pos += 12 + length
        if kind == b'IHDR':
            width, height, depth, colour = struct.unpack('>IIBB', chunk[:10])
            if depth != 8 or colour not in (2, 6):
                raise SystemExit('unsupported PNG: depth=%d colour=%d' % (depth, colour))
        elif kind == b'IDAT':
            idat += chunk
        elif kind == b'IEND':
            break
    raw = zlib.decompress(bytes(idat))
    channels = 3 if colour == 2 else 4
    stride = width * channels
    out = bytearray(height * stride)
    prev = bytearray(stride)
    src = 0
    for y in range(height):
        f = raw[src]
        src += 1
        line = bytearray(raw[src:src + stride])
        src += stride
        if f == 1:
            for i in range(channels, stride):
                line[i] = (line[i] + line[i - channels]) & 0xFF
        elif f == 2:
            for i in range(stride):
                line[i] = (line[i] + prev[i]) & 0xFF
        elif f == 3:
            for i in range(stride):
                left = line[i - channels] if i >= channels else 0
                line[i] = (line[i] + ((left + prev[i]) >> 1)) & 0xFF
        elif f == 4:
            for i in range(stride):
                a = line[i - channels] if i >= channels else 0
                b = prev[i]
                c = prev[i - channels] if i >= channels else 0
                p = a + b - c
                pa, pb, pc = abs(p - a), abs(p - b), abs(p - c)
                pr = a if (pa <= pb and pa <= pc) else (b if pb <= pc else c)
                line[i] = (line[i] + pr) & 0xFF
        elif f != 0:
            raise SystemExit('bad filter %d' % f)
        out[y * stride:(y + 1) * stride] = line
        prev = line
    return width, height, channels, out


def sample(img, width, channels, x, y):
    i = (y * width + x) * channels
    return img[i], img[i + 1], img[i + 2]


def main():
    path = sys.argv[1]
    width, height, channels, img = read_png(path)
    print('image %dx%d' % (width, height))

    # Blue trimmer pots of the 8-channel bar: strong blue, low red.
    blue = []
    for y in range(0, height, 2):
        row = y * width * channels
        for x in range(0, width, 2):
            i = row + x * channels
            r, g, b = img[i], img[i + 1], img[i + 2]
            if b > 110 and b > r + 45 and b > g + 20 and g > 40:
                blue.append((x, y))
    if not blue:
        raise SystemExit('no bar pixels found')
    xs = [p[0] for p in blue]
    ys = [p[1] for p in blue]
    print('bar blue pixels=%d bbox=(%d..%d, %d..%d)' % (len(blue), min(xs), max(xs), min(ys), max(ys)))

    # Principal axis of the trimmer row: the bar is a straight line of pots.
    n = float(len(blue))
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((p[0] - mx) ** 2 for p in blue) / n
    syy = sum((p[1] - my) ** 2 for p in blue) / n
    sxy = sum((p[0] - mx) * (p[1] - my) for p in blue) / n
    ang = 0.5 * __import__('math').atan2(2 * sxy, sxx - syy)
    import math
    # bar axis angle; the bar's 8 pots span 7.7 cm
    ext = max(abs((p[0] - mx) * math.cos(ang) + (p[1] - my) * math.sin(ang)) for p in blue) * 2
    print('bar centre=(%.1f, %.1f) axis_deg=%.2f span_px=%.1f -> %.2f px/cm (7.7 cm)'
          % (mx, my, math.degrees(ang), ext, ext / 7.7))

    # White line pixels: near-neutral and bright.
    line = []
    for y in range(0, height, 2):
        row = y * width * channels
        for x in range(0, width, 2):
            i = row + x * channels
            r, g, b = img[i], img[i + 1], img[i + 2]
            if r > 150 and g > 150 and b > 150 and abs(r - b) < 40 and abs(r - g) < 40:
                line.append((x, y))
    print('white pixels=%d' % len(line))

    # Distance from the bar centre to the closest white-line pixel (search the
    # 600 px neighbourhood, excluding the car body by keeping the closest).
    best = None
    px_cm = ext / 7.7
    for (x, y) in line:
        d = math.hypot(x - mx, y - my)
        if best is None or d < best[0]:
            best = (d, x, y)
    print('nearest white pixel=%.1f px = %.2f cm (at %d,%d)' % (best[0], best[0] / px_cm, best[1], best[2]))

    # Perpendicular distance: project the displacement onto the bar normal
    # (the heading).  The bar axis is perpendicular to the car axis.
    nx, ny = -math.sin(ang), math.cos(ang)
    dx, dy = best[1] - mx, best[2] - my
    perp = dx * nx + dy * ny
    print('offset along car axis=%.2f cm (positive = bar is behind the line)'
          % (perp / px_cm))

    # Row profile: for a horizontal-ish strip around the bar, print where the
    # white line crosses the bar's x range.
    print('car axis direction deg=%.2f' % (math.degrees(ang) + 90))


if __name__ == '__main__':
    main()
