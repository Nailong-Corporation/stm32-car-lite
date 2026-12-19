#!/bin/sh
# 16 路实车固件闭环，A/B × 4 张路径表 × 开关扇。可同一次运行多套用例。
set -eu
cd "$(dirname "$0")/.."
tmp=$(mktemp -d "${TMPDIR:-/tmp}/car-finals-lap.XXXXXX")
trap 'rm -rf "$tmp"' EXIT HUP INT TERM
if [ "$#" -eq 0 ]; then set -- smoke; fi
for suite do
    case "$suite" in
        smoke|full|blind|early|shifted|field|last_arm|last_gap|glare|drift|stress|triangle|eight_exit) ;;
        *) echo "用法 $0 [smoke] [full] [blind] [early] [shifted] [field] [last_arm] [last_gap] [glare] [drift] [stress] [triangle] [eight_exit]" >&2; exit 2 ;;
    esac
done
# -DSTM32F1 使用固件同款近似三角函数，物理真值仍用 double 和宿主机 libm。
run_config() {
    scheme=$1
    fan=$2
    shift 2
    bin="$tmp/lap-$scheme-$fan"
    "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -O2 \
        ${lap_flags:-} -Iinclude -DHOST_UNIT_TEST -DSTM32F1 -DROUTE_SCHEME_SELECT="$scheme" -DESC_ENABLED="$fan" \
        test/test_finals_lap.c test/test_triangle_sim.c src/esc.c src/gray_sensor.c src/pid.c src/steer_control.c \
        src/odometry.c src/braking_planner.c src/route.c src/route_table.c src/speed_control.c \
        src/line_follow.c src/fast_math.c -lm -o "$bin" || return 1
    failed=0
    for mode do
        if [ "$mode" = field ] && [ "$fan" = 1 ]; then continue; fi
        "$bin" "$mode" || failed=1
    done
    return "$failed"
}
run_matrix() {
    for esc in 0 1; do
        for block in "1 2 3 7" "4 5 6 8"; do
            pids=""
            for config in $block; do
                run_config "$config" "$esc" "$@" >"$tmp/log$config" 2>&1 &
                pids="$pids $!"
            done
            for pid in $pids; do wait "$pid" || status=1; done
            for config in $block; do cat "$tmp/log$config"; done
        done
    done
}
status=0
firmware_flags="-DGRAY_IGNORE_S9=1 -DAUTO_STOP_ENABLED=0 -DLOST_LINE_STOP_ENABLED=0 -DROUTE_FORK_ENABLED=0"
if [ "${LAP_FIRMWARE:-0}" = 1 ]; then
    lap_flags="$firmware_flags"
    run_matrix "$@"
    exit "$status"
fi
lap_flags=""
run_matrix "$@"
# S9 屏蔽在车体系固定，镜像后对回程航向的影响不同。保留主机诊断用于断言。
for suite do
    if [ "$suite" = eight_exit ] || [ "$suite" = triangle ]; then
        lap_flags="$firmware_flags"
        echo "All 8 routes, both fan modes, S9 masked and automatic stops off"
        run_matrix "$suite"
    fi
done
exit "$status"
