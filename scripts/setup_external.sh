#!/usr/bin/env bash
# 在目标机器上重建 external/ 内置的 ROS 工作区（换机部署用；本机已内置 install/，无需运行）。
# 用法: bash scripts/setup_external.sh [livox|genicp|all]（默认 all，按 livox → genicp 顺序）
set -eu
ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
TARGET="${1:-all}"

source_setup() {
    [ -f "$1" ] || { echo "缺少 $1（先安装 ROS 2 Humble 或调整路径）" >&2; exit 1; }
    set +u
    # shellcheck disable=SC1090
    . "$1"
    set -u
}
source_setup /opt/ros/humble/setup.bash

build_livox() {
    echo "== 重建 external/livox_ros_driver2（livox_ros_driver2 / livox_sdk2 / mid360_bringup）"
    ( cd "$ROOT/external/livox_ros_driver2" && colcon build )
    source_setup "$ROOT/external/livox_ros_driver2/install/setup.bash"
}

build_genicp() {
    echo "== 重建 external/genicp（genz_lio；MAKEFLAGS=-j2 限编译内存）"
    # source livox overlay 让 CMake 找到 livox_ros_driver2（启用 Livox CustomMsg 支持）；
    # --cmake-force-configure 确保切换 overlay 后重新探测。
    local livox_setup="$ROOT/external/livox_ros_driver2/install/setup.bash"
    if [ -f "$livox_setup" ]; then
        source_setup "$livox_setup"
    else
        echo "提示：未找到 $livox_setup；genz_lio 将不带 Livox CustomMsg 支持（仅 PointCloud2）" >&2
    fi
    ( cd "$ROOT/external/genicp" \
        && MAKEFLAGS="-j2" colcon build --packages-select genz_lio \
            --cmake-force-configure \
            --cmake-args -DCMAKE_BUILD_TYPE=Release )
    source_setup "$ROOT/external/genicp/install/setup.bash"
}

case "$TARGET" in
    livox) build_livox ;;
    genicp) build_genicp ;;
    all) build_livox; build_genicp ;;
    *) echo "用法: bash scripts/setup_external.sh [livox|genicp|all]" >&2; exit 2 ;;
esac

echo "== 完成。source \"$ROOT/external/genicp/install/setup.bash\" 后即可运行 pipeline / 控制台。"
