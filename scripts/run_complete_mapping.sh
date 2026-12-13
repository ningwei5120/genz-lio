#!/usr/bin/env bash
# 全流程三段串联：建图导出 → 关键帧选择 → 离线优化（回环补检必须），规格第 7 节。
set -u
PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    cat <<'EOF'
用法: run_complete_mapping.sh <bag目录> <导出目录> [选项...]

一键串联:
  1) map_bag.sh            bag → GenZ 逐帧导出（frames/pose/stamps）
  2) select_keyframes.sh   全帧 → ks/（0.5 s 时间阈值 = 每 5 帧取 1）
  3) optimize_export.sh    loops（必须）→ PGO → BA → 重建 → 评估 → 证据包

选项透传给第 1 段 run_genz.sh（--duration/--rate/--config/--domain 等）与
第 3 段 optimize_export.sh（--voxel/--eval-voxel/--force 等）；两段共享参数：
  --skip-optimize       只做建图+ks（不跑离线优化）
EOF
    exit 0
fi
if [ $# -lt 2 ]; then
    echo "用法: run_complete_mapping.sh <bag目录> <导出目录> [选项...]（--help 查看）" >&2
    exit 2
fi

BAG=$1; OUT=$2; shift 2
MAP_OPTS=() OPT_OPTS=() SKIP_OPT=0
while [ $# -gt 0 ]; do
    case "$1" in
        --skip-optimize) SKIP_OPT=1; shift ;;
        --voxel|--eval-voxel|--skip-noloops|--force) OPT_OPTS+=("$1"); shift
            case "${OPT_OPTS[-1]}" in --voxel|--eval-voxel) OPT_OPTS+=("$1"); shift ;; esac ;;
        *) MAP_OPTS+=("$1"); shift ;;
    esac
done

stage() { echo; echo "===== $* =====" ; }

stage "[1/3] 建图导出"
bash "$PROJECT_DIR/scripts/map_bag.sh" "$BAG" "$OUT" "${MAP_OPTS[@]}" || exit $?

stage "[2/3] 关键帧选择"
bash "$PROJECT_DIR/scripts/select_keyframes.sh" "$OUT" || exit $?

if [ "$SKIP_OPT" -eq 1 ]; then
    stage "[3/3] 跳过离线优化（--skip-optimize）"
    exit 0
fi
stage "[3/3] 离线优化 + 证据包"
bash "$PROJECT_DIR/scripts/optimize_export.sh" "$OUT" "${OPT_OPTS[@]}" || exit $?

echo
echo "===== 全流程完成: $OUT/agt_opt ====="
