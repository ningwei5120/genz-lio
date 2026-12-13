#!/usr/bin/env bash
# E2E 冒烟：MID360 30 s 片段（P3 验收）。外置盘未挂载时打印 BLOCKED。
set -u
PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
BAG="/media/hong/My Passport/data/2/bag"
OUT=${OUT:-/home/hong/agt_genz_smoke}

if [ ! -d "$BAG" ]; then
    echo "BLOCKED: DRIVE_NOT_MOUNTED ($BAG)"
    exit 3
fi

bash "$PROJECT_DIR/scripts/map_bag.sh" "$BAG" "$OUT" --duration 30 || exit $?

# P3 验收：frames≈300±2%、frames_stamps 10 Hz、位姿行数=云数、无 NaN
python3 - "$OUT" <<'PY'
import json, math, sys
from pathlib import Path
out = Path(sys.argv[1])
frames = len(list((out / 'frames').glob('*.pcd')))
stamps = [float(x) for x in (out / 'frames_stamps.txt').read_text().split()]
poses = [json.loads(l) for l in (out / 'pose.jsonl').read_text().splitlines() if l.strip()]
assert frames == len(poses) == len(stamps), f'行数等式破坏 {frames}/{len(poses)}/{len(stamps)}'
assert abs(frames - 300) / 300 <= 0.02, f'frames={frames} 超 ±2%'
dt = sorted(b - a for a, b in zip(stamps, stamps[1:]))[len(stamps) // 2]
assert abs(dt - 0.1) <= 0.01, f'中位帧间隔 {dt} 非 10 Hz'
for p in poses:
    for k in ('tx', 'ty', 'tz', 'qw', 'qx', 'qy', 'qz'):
        assert math.isfinite(p[k]), f'NaN/Inf @{p["idx"]}.{k}'
print(f'P3 PASS: frames={frames}, median_dt={dt:.4f}s, 无 NaN')
PY
