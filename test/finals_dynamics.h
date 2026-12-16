/* 主机轮地模型。移植同一工作区 stm32car_simulator 的
 * src/sim/vehicle_dynamics.ts (14b280f)，供离线回归。
 * 速度为 cm/s，车身角速度为 rad/s，力为 N，力矩为 N·m。
 * seed=0 用均匀路面，固定质量与下压力。其余种子改变路面、
 * 质量与风扇波动。模型与固件的里程、航向估计完全独立。 */
typedef struct {
    double x, y, h, omega;   /* 轮轴中心真值与偏航 */
    double u, v, ax, ay, df; /* 质心纵横速度、加速度、负压 */
    int slide, sl, sr;
} Body;
static uint32_t random_state;
static double global_mu, mass, ou;
static double rnd(void)
{
    uint32_t t = (random_state += 0x6d2b79f5u);
    t = (t ^ (t >> 15)) * (t | 1u);
    t ^= t + (t ^ (t >> 7)) * (t | 61u);
    return (t ^ (t >> 14)) / 4294967296.0;
}
static double gaussian(void)
{
    double u = rnd(), v = rnd();
    return sqrt(-2 * log(fmax(u, 1e-12))) * cos(2 * PI * v);
}
static double hash2(int ix, int iy, int seed)
{
    uint32_t h = ix * 374761393u + iy * 668265263u + seed * 2246822519u;
    h = (h ^ (h >> 13)) * 1274126177u;
    return (h ^ (h >> 16)) / 4294967295. * 2 - 1;
}
/* 在 35 cm 网格上平滑插值。B 赛道摩擦按实地坐标取样。 */
static double muscale(double x, double y, int seed)
{
    if (!seed)
        return 1;
    x /= 35;
    y /= 35;
    int i = floor(x), j = floor(y);
    x -= i;
    y -= j;
    x *= x * (3 - 2 * x);
    y *= y * (3 - 2 * y);
    double a = hash2(i, j, seed), c = hash2(i, j + 1, seed);
    a += x * (hash2(i + 1, j, seed) - a);
    c += x * (hash2(i + 1, j + 1, seed) - c);
    return 1 + .06 * (global_mu + a + y * (c - a));
}
static double pressure(Body *b, double throttle, int seed)
{
    double v = throttle <= .005 ? 0 : 1 + 4 * throttle;
    b->df += (v - b->df) * (1 - exp(-DT / .06));
    if (!seed)
        return b->df;
    ou += (-ou / .12) * DT + sqrt(2 * DT / .12) * gaussian();
    return clamp(b->df * (1 + .2 * clamp(ou, -2.5, 2.5)), 0, 5);
}
static void prepare(Body *b, double cruise, int seed)
{
    random_state = (uint32_t)seed ^ 0x9e3779b9u;
    global_mu = rnd() * 2 - 1;
    mass = .2 * (1 + (seed ? .05 * (rnd() * 2 - 1) : 0));
    ou = gaussian();
    for (int i = 0; i < 300; i++)
        pressure(b, cruise, seed);
}
static void loads(double df, double ax, double ay, double *nl, double *nr, double *nc)
{
    double total = mass * 9.81 + df;
    double rear = clamp(total * 8.5 / 11 + mass * ax * .015 / 11, total * .05, total * .98);
    *nc = total - rear;
    double dlat = mass * ay * .015 / 12;
    double l = fmax(.02 * rear, .5 * rear + dlat), r = fmax(.02 * rear, .5 * rear - dlat);
    *nl = l * rear / (l + r);
    *nr = r * rear / (l + r);
}
static double mag(double x, double y) { return sqrt(x * x + y * y); }
static double contact(double n, double ms, double mk, double slip, int *sliding)
{
    *sliding = slip > n * (*sliding ? mk : ms);
    return *sliding ? -mk * n / slip : -1;
}
/* 先检验两后轮的静摩擦圆。滑移时将 2 ms 分成 8 步，按接地点
 * 速度差计算动摩擦、纵横向载荷转移、车身侧滑和偏航力矩。 */
static double advance(Body *b, double l0, double l1, double r0, double r1, double throttle, int seed)
{
    double scale = muscale(b->x, M > 0 ? b->y : 280 - b->y, seed), ms = .75 * scale, mk = .55 * scale;
    double df = pressure(b, throttle, seed), iz = mass * .055 * .055;
    double nl, nr, nc;
    if (!b->slide) {
        double u0 = .5 * (l0 + r0), u1 = .5 * (l1 + r1), w0 = (l0 - r0) / 12, w1 = (l1 - r1) / 12;
        double dw = (w1 - w0) / DT, u = .5 * (u0 + u1), w = .5 * (w0 + w1);
        double ax = (u1 - u0) / DT - w * w * 2.5, ay = 2.5 * dw + w * u;
        loads(df, ax, ay, &nl, &nr, &nc);
        double v = mag(u, w * 11), k = v > .05 ? -.03 * nc / v : 0;
        double fx = mass * ax * .01 - k * u, fy = mass * ay * .01 - k * w * 11;
        double dwf = 2 / .12 * (iz * dw + .025 * fy - .085 * k * w * 11);
        b->sl = mag(.5 * (fx + dwf), fy * nl / (nl + nr)) > ms * nl;
        b->sr = mag(.5 * (fx - dwf), fy * nr / (nl + nr)) > ms * nr;
        if (!b->sl && !b->sr) {
            double half = w * DT * .5, length = u * DT * (fabs(half) < 1e-8 ? 1 : sin(half) / half);
            b->x += length * cos(b->h + half);
            b->y += length * sin(b->h + half);
            b->h += w * DT;
            b->ax = ax;
            b->ay = ay;
            return w;
        }
        b->slide = 1;
        b->u = u0;
        b->v = 2.5 * w0;
        b->omega = w0;
    }
    double wsum = 0, sl = 0, sr = 0;
    for (int i = 0; i < 8; i++) {
        double t = (i + .5) / 8, dt = DT / 8;
        loads(df, b->ax, b->ay, &nl, &nr, &nc);
        double u = b->u, v = b->v, w = b->omega;
        double sx = u + w * 6 - (l0 + (l1 - l0) * t), rx = u - w * 6 - (r0 + (r1 - r0) * t), sy = v - w * 2.5;
        sl = mag(sx, sy);
        sr = mag(rx, sy);
        double kl = contact(nl, ms, mk, sl, &b->sl), kr = contact(nr, ms, mk, sr, &b->sr);
        double vy = v + w * 8.5, s = mag(u, vy), k = s > .05 ? -.03 * nc / s : 0;
        b->ax = (sx * kl + rx * kr + k * u) * 100 / mass;
        b->ay = (sy * (kl + kr) + k * vy) * 100 / mass;
        double tau = -.025 * sy * (kl + kr) + .06 * (sx * kl - rx * kr) + .085 * k * vy;
        b->u += (b->ax + w * v) * dt;
        b->v += (b->ay - w * u) * dt;
        b->omega += tau * dt / iz;
        double mid = .5 * (w + b->omega), angle = b->h + .5 * mid * dt;
        double lateral = b->v - b->omega * 2.5;
        b->x += (b->u * cos(angle) - lateral * sin(angle)) * dt;
        b->y += (b->u * sin(angle) + lateral * cos(angle)) * dt;
        b->h += mid * dt;
        wsum += mid;
    }
    if (!b->sl && !b->sr && sl < 1 && sr < 1)
        b->slide = 0;
    return wsum / 8;
}

/* 关扇现场辨识，复算见 calibrate_finals_field.py。只替换实测内轮
 * 零目标且外轮仍驱动时的动态，其余仍沿用原模型。 */
static double wheel(double v, double pwm, bool drive, double throttle, double gain);
static inline double field_wheel(double v, double pwm, bool drive, double throttle, double gain)
{
    if (drive && pwm == 0)
        return fmax(0, v - fmin(1550 * DT, v * (1 - exp(-DT / .026))));
    return wheel(v, pwm, drive, throttle, gain);
}

/* 轮速差到陀螺偏航的一阶等效响应，已包含传感器与轮速滤波的相对滞后。
 * 在两种工况的名义轴速之间插值，两侧钳位。车身平移仍假设无侧滑。 */
static inline double field_advance(Body *b, double l0, double l1, double r0, double r1)
{
    double u = (l0 + l1 + r0 + r1) * .25;
    double gain = .68 - .08 * clamp((fabs(u) - 42.5) / (106 - 42.5), 0, 1);
    double target = gain * (l0 + l1 - r0 - r1) / (2 * WHEEL_TRACK_CM);
    double dw = (target - b->omega) * (1 - exp(-DT / .035));
    double dh = target * DT - .035 * dw;
    /* 切回轮地模型时保留当前速度，不继承入口的滑动状态。 */
    b->u = u;
    b->v = 2.5 * (b->omega + dw);
    b->ax = b->ay = 0;
    b->sl = b->sr = b->slide = 0;
    b->omega += dw;
    b->x += u * DT * cos(b->h + .5 * dh);
    b->y += u * DT * sin(b->h + .5 * dh);
    b->h += dh;
    return dh / DT;
}
