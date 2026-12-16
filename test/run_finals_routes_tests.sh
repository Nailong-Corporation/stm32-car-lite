#!/bin/sh
set -eu
project_dir=$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)
test_binary=$(mktemp "${TMPDIR:-/tmp}/car_finals_routes.XXXXXX")
trap 'rm -f "$test_binary"' EXIT HUP INT TERM

common_sources="
$project_dir/src/gray_sensor.c
$project_dir/src/pid.c
$project_dir/src/steer_control.c
$project_dir/src/odometry.c
$project_dir/src/braking_planner.c
$project_dir/src/route.c
$project_dir/src/route_table.c
$project_dir/src/speed_control.c
$project_dir/src/line_follow.c
$project_dir/src/fast_math.c
"

# 1. Verify all 8 (ROUTE_TRACK_SIDE, ROUTE_GRID_MODE) combinations map cleanly & validate
for side in 0 1; do
    for grid in 138 349 248 468; do
        "${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
            -fsanitize=address,undefined -fno-omit-frame-pointer \
            -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
            -DGRAY_CHANNEL_COUNT=16U -DROUTE_TRACK_SIDE="$side" -DROUTE_GRID_MODE="$grid" \
            -I"$project_dir/include" -DHOST_UNIT_TEST "$project_dir/src/esc.c" \
            "$project_dir/test/test_finals_routes.c" "$project_dir/test/test_triangle_sim.c" $common_sources \
            -lm -o "$test_binary"
        ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
        UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
            "$test_binary"
    done
done

# 2. Verify explicit ROUTE_SCHEME_SELECT=0 placeholder table compiles & validates
"${CC:-cc}" -std=c11 -Wall -Wextra -Wno-missing-field-initializers -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DPRESET_ROUTE_ENABLED=1 -DMPU6050_ENABLED=1 -DPOSE_NAV_ENABLED=1 \
    -DGRAY_CHANNEL_COUNT=16U -DROUTE_SCHEME_SELECT=0 \
    -I"$project_dir/include" \
    "$project_dir/test/test_finals_routes.c" $common_sources \
    -lm -o "$test_binary"
ASAN_OPTIONS=halt_on_error=1:detect_leaks=0 \
UBSAN_OPTIONS=halt_on_error=1:print_stacktrace=1 \
    "$test_binary"

# 3. Verify the four A/B pairs are exact geometric mirrors
python3 - "$project_dir/src/route_table.c" <<'EOF'
import re, sys

text = open(sys.argv[1], encoding="utf-8").read()
blocks = {}
cur = None
for line in text.splitlines():
    m = re.match(r"^\s*#(?:el)?if\s*\(\s*ROUTE_SCHEME_SELECT\s*==\s*(\d+)\s*\)", line)
    if m:
        cur = int(m.group(1))
        blocks[cur] = []
        continue
    if re.match(r"^\s*#(?:else|endif)\b", line):
        cur = None
        continue
    if cur is not None:
        m2 = re.search(r"\b(ROUTE_[A-Z_]+)\s*\(([^)]*)\)", line)
        if m2:
            blocks[cur].append((m2.group(1), [x.strip() for x in m2.group(2).split(",")]))

flip_macro = {
    "ROUTE_ARC_LEFT": "ROUTE_ARC_RIGHT",
    "ROUTE_ARC_RIGHT": "ROUTE_ARC_LEFT",
    "ROUTE_ARC_LEFT_R": "ROUTE_ARC_RIGHT_R",
    "ROUTE_ARC_RIGHT_R": "ROUTE_ARC_LEFT_R",
    "ROUTE_ARC_LEFT_KEEP": "ROUTE_ARC_RIGHT_KEEP",
    "ROUTE_ARC_RIGHT_KEEP": "ROUTE_ARC_LEFT_KEEP",
    "ROUTE_INS_LEFT_KEEP_R": "ROUTE_INS_RIGHT_KEEP_R",
    "ROUTE_INS_RIGHT_KEEP_R": "ROUTE_INS_LEFT_KEEP_R",
    "ROUTE_ARC_LEFT_KEEP_R": "ROUTE_ARC_RIGHT_KEEP_R",
    "ROUTE_ARC_RIGHT_KEEP_R": "ROUTE_ARC_LEFT_KEEP_R",
    "ROUTE_PIVOT_LEFT": "ROUTE_PIVOT_RIGHT",
    "ROUTE_PIVOT_RIGHT": "ROUTE_PIVOT_LEFT",
    "ROUTE_FORK_LEFT": "ROUTE_FORK_RIGHT",
    "ROUTE_FORK_RIGHT": "ROUTE_FORK_LEFT",
    "ROUTE_CUSTOM_TURN": "ROUTE_CUSTOM_TURN",
    "ROUTE_CUSTOM_TURN_R": "ROUTE_CUSTOM_TURN_R",
    "ROUTE_LINE_ARC": "ROUTE_LINE_ARC",
    "ROUTE_INS_EXIT": "ROUTE_INS_EXIT",
    "ROUTE_HEXAGON": "ROUTE_HEXAGON",
    "ROUTE_HEXAGON_R": "ROUTE_HEXAGON_R",
    "ROUTE_STRAIGHT": "ROUTE_STRAIGHT",
    "ROUTE_STRAIGHT_GAP": "ROUTE_STRAIGHT_GAP",
    "ROUTE_STOP": "ROUTE_STOP",
    "ROUTE_STOP_SPRINT": "ROUTE_STOP_SPRINT",
}

for a, b in [(1, 4), (2, 5), (3, 6), (7, 8)]:
    assert len(blocks[a]) == len(blocks[b]) == 33, f"Scheme {a}/{b} length mismatch"
    for idx, ((ma, aa), (mb, ab)) in enumerate(zip(blocks[a], blocks[b])):
        assert flip_macro[ma] == mb, f"Scheme {a}/{b} row {idx}: {ma} vs {mb}"
        assert len(aa) == len(ab), f"Scheme {a}/{b} row {idx}: arg count mismatch"
        for j, (va, vb) in enumerate(zip(aa, ab)):
            if ma in ("ROUTE_CUSTOM_TURN", "ROUTE_CUSTOM_TURN_R", "ROUTE_LINE_ARC", "ROUTE_HEXAGON", "ROUTE_HEXAGON_R", "ROUTE_ARC_LEFT_KEEP", "ROUTE_ARC_RIGHT_KEEP", "ROUTE_ARC_LEFT_KEEP_R", "ROUTE_ARC_RIGHT_KEEP_R", "ROUTE_INS_LEFT_KEEP_R", "ROUTE_INS_RIGHT_KEEP_R") and j == 3:
                assert abs(float(va.rstrip("f")) + float(vb.rstrip("f"))) < 1e-6, (
                    f"Scheme {a}/{b} row {idx} angle not negated: {va} vs {vb}"
                )
            else:
                assert va == vb, f"Scheme {a}/{b} row {idx} arg {j}: {va} vs {vb}"

print("PASS finals_routes mirror check (4 A/B pairs, 33 rows each)")
EOF
