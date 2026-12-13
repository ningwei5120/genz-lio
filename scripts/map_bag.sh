#!/usr/bin/env bash
# bag → GenZ 导出（包装 pipeline/mapping/run_genz.sh，规格第 7 节 P3）。
set -u
PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

if [ "${1:-}" = "-h" ] || [ "${1:-}" = "--help" ]; then
    cat <<'EOF'
用法: map_bag.sh <bag目录> <导出目录> [run_genz 选项...]

示例:
  bash scripts/map_bag.sh "/media/hong/My Passport/data/2/bag" /home/hong/data2/export_genz_3
  bash scripts/map_bag.sh <bag> <out> --duration 30   # 30 s 冒烟

其余选项透传给 pipeline/mapping/run_genz.sh（--help 查看）。
EOF
    exit 0
fi
if [ $# -lt 2 ]; then
    echo "用法: map_bag.sh <bag目录> <导出目录> [run_genz 选项...]（--help 查看）" >&2
    exit 2
fi

BAG=$1; OUT=$2; shift 2
exec bash "$PROJECT_DIR/pipeline/mapping/run_genz.sh" --bag "$BAG" --out "$OUT" "$@"
