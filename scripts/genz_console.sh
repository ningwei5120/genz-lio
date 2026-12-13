#!/usr/bin/env bash
# AGT GenZ Console 启动脚本（UI 交付入口）。
#   bash scripts/genz_console.sh --help   # 打印用法后退出（退出码 0）
#   bash scripts/genz_console.sh          # 打开窗口（需图形环境 DISPLAY）
set -u
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
if [ "${1:-}" = "--help" ] || [ "${1:-}" = "-h" ]; then
    echo "usage: genz_console.sh [-h|--help]"
    echo "GenZ-LIO 建图/优化控制台：在线传感器建图 / 数据集回放建图 / 离线优化证据包。"
    exit 0
fi
export AGT_GENZ_REPOSITORY="$ROOT"
export PYTHONPATH="$ROOT/apps/console:$ROOT${PYTHONPATH:+:$PYTHONPATH}"
# 直接按文件路径执行：不依赖包名解析（避免环境中同名顶层包冲突）。
exec python3 "$ROOT/apps/console/agt_genz_console/app.py" "$@"
