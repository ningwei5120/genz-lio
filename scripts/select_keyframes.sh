#!/usr/bin/env bash
# 全帧 → 关键帧子集（ks/，规格第 5.2 节；A4 固化策略：0.5 s 时间阈值 = 每 5 帧取 1）。
set -u
PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ] || [ $# -lt 1 ]; then
    cat <<'EOF'
用法: select_keyframes.sh <导出目录> [选项...]

输入 <导出目录>（GENZ_EXPORT_DIR 产物），输出 <导出目录>/ks/：
  pcd/%06d.pcd（关键帧云）、pose.jsonl（idx=全帧 idx）、stamps.txt

选项（透传 contracts/keyframe_select.py）:
  --time-threshold S   时间阈值（默认 0.5 s，A4 实测值）
  --stride N           固定步长模式（对照用）
  --expect N --tolerance F   帧数预期校验（基线 2589、±2%）
  --copy               复制而非硬链接
  --overwrite          覆盖已有 ks
EOF
    [ $# -ge 1 ] || exit 2
    exit 0
fi

export_dir=$1; shift
python3 "$PROJECT_DIR/contracts/keyframe_select.py" "$export_dir" \
    --expect 2589 --tolerance 0.02 "$@"
