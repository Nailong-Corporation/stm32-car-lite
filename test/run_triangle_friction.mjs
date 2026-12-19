// 可选闭环联仿。直接编译本分支的 C 控制器，仅加载外部仿真器的底盘与环境。
import { execFileSync, spawn } from 'node:child_process';
import { once } from 'node:events';
import { mkdtempSync, rmSync } from 'node:fs';
import { tmpdir } from 'node:os';
import { resolve } from 'node:path';
import { createInterface } from 'node:readline';
import { fileURLToPath, pathToFileURL } from 'node:url';

const root = fileURLToPath(new URL('..', import.meta.url));
const sim = resolve(process.argv[2] || resolve(root, '../../../stm32car_simulator'));
const dir = mkdtempSync(resolve(tmpdir(), 'triangle-'));
const binary = resolve(dir, 'controller');
const sources = ['esc', 'gray_sensor', 'pid', 'steer_control', 'odometry', 'braking_planner',
                 'route', 'route_table', 'speed_control', 'line_follow', 'fast_math'];
const dt = 0.002;
try {
    const modulePath = resolve(dir, 'chassis.mjs');
    execFileSync(resolve(sim, 'node_modules/.bin/esbuild'), ['src/sim/vehicle_dynamics.ts',
        '--platform=node', '--bundle', '--format=esm', '--log-level=error', '--outfile=' + modulePath],
        { cwd: sim });
    const { ChassisDynamics, PhysicsEnvironment, normalizePhysicsParams } =
        await import(pathToFileURL(modulePath));
    for (let scheme = 1; scheme <= 8; ++scheme) {
        execFileSync(process.env.CC || 'cc', ['-O2', '-std=c11', '-Iinclude', '-DTRIANGLE_FRICTION', '-DHOST_UNIT_TEST',
            ...(process.env.TRIANGLE_FIRMWARE === '1' ? ['-DAUTO_STOP_ENABLED=0', '-DLOST_LINE_STOP_ENABLED=0',
                '-DGRAY_IGNORE_S9=1', '-DROUTE_FORK_ENABLED=0'] : []),
            ...(['0', '1'].includes(process.env.TRIANGLE_ESC) ? ['-DESC_ENABLED=' + process.env.TRIANGLE_ESC] : []),
            '-DROUTE_SCHEME_SELECT=' + scheme, 'test/test_triangle_sim.c',
            ...sources.map(name => 'src/' + name + '.c'), '-lm', '-o', binary], { cwd: root });
        const car = spawn(binary, [], { stdio: ['pipe', 'pipe', 'inherit'] });
        const finished = once(car, 'close');
        let params, env, chassis, pose, run = 0;
        for await (const line of createInterface({ input: car.stdout })) {
            const [type, ...fields] = line.split(' ');
            if (type === 'start') {
                const [x, y, seed, cruise, heading] = fields.map(Number);
                params = normalizePhysicsParams({ fluctuation_enabled: seed !== 0, fluct_seed: seed || 1 });
                env = new PhysicsEnvironment(params);
                chassis = new ChassisDynamics();
                pose = { x, y, heading };
                for (let i = 0; i < 300; i++) env.step(dt, cruise);
                ++run;
            } else if (type === 'step') {
                const [left, nextLeft, right, nextRight, throttle, ms, row, state] = fields.map(Number);
                // 每个方案第 7 组为无扰动、零初始偏移、2.5 cm 线宽。
                if (process.env.TRIANGLE_TRACE && run === 7)
                    console.log([scheme, ms, row, state, pose.x, pose.y, pose.heading].join(','));
                const yaw = chassis.advance(pose, params, env, left, nextLeft, right, nextRight,
                                            dt, env.step(dt, throttle), 0);
                car.stdin.write([pose.x, pose.y, pose.heading, yaw].join(' ') + '\n');
            } else {
                console.error(line);
            }
        }
        const [status] = await finished;
        if (status !== 0 || run !== 132 + 198) throw new Error('Triangle or start corner simulation failed for scheme ' + scheme);
    }
} finally {
    rmSync(dir, { recursive: true, force: true });
}
