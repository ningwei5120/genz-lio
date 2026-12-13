#!/usr/bin/env bash
# End-to-end offline optimization on an export directory produced by
#   LIO-SAM   (kfExportDir param -> pcd/ + frames/ + pose.json* + loops.jsonl)
#   GenZ-LIO  (GENZ_EXPORT_DIR env -> frames/ + pose.jsonl, every frame)
#
# usage: run_pipeline.sh <export_dir> [out_dir] [map_voxel]
set -euo pipefail
DIR=${1:?usage: run_pipeline.sh <export_dir> [out_dir] [map_voxel]}
OUT=${2:-$DIR/hba}
MAP_VOXEL=${3:-0.1}
HBA_BIN=${HBA_BIN:-/home/hong/aicode/HBA/build/hba}
SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$OUT"

echo "== [1/2] global optimization (pgo + windowed point-to-plane BA)"
"$HBA_BIN" run --dir "$DIR" --out "$OUT/pose_final.json" \
    --voxel 0.3 --window 12 --stride 6 --levels 2 --points 1500 --outer 2

echo "== [2/2] dense map rebuild"
FRAME_COUNT=$(ls "$DIR/frames" 2>/dev/null | wc -l || true)
if [ "$FRAME_COUNT" -gt 0 ]; then
    python3 "$SCRIPT_DIR/rebuild_dense_map.py" \
        --pcd-dir "$DIR/frames" \
        --stamps "$DIR/frames_stamps.txt" \
        --kf-stamps "$DIR/stamps.txt" \
        --poses "$OUT/pose_final.json" \
        --voxel "$MAP_VOXEL" --out "$OUT/global_map_refined.pcd"
else
    python3 "$SCRIPT_DIR/rebuild_dense_map.py" \
        --pcd-dir "$DIR/pcd" \
        --poses "$OUT/pose_final.json" \
        --voxel "$MAP_VOXEL" --out "$OUT/global_map_refined.pcd"
fi

echo "== done -> $OUT/global_map_refined.pcd"
