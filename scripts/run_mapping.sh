#!/usr/bin/env bash
# 会话化建图入口（UI 的 {{MAPPING_CLI}}）：参数原样透传给
# pipeline/mapping/session_cli.py（bag 回放 / 在线传感器 → export_genz + ks + session.json）。
#
# 用 exec 传递 PID：UI「停止」的终止信号直达会话进程（再由其清理子进程组）。
# 前置检查失败 → 退出码 2 且 stderr 说明原因；--dry-run 只打印 JSON 计划。
set -u
ROOT=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
export PYTHONPATH="$ROOT${PYTHONPATH:+:$PYTHONPATH}"
# 直接按文件路径执行：不依赖 `python3 -m pipeline...` 的包名解析
# （环境中若存在其它项目的同名顶层包，`-m` 可能解析到错误位置）。
exec python3 "$ROOT/pipeline/mapping/session_cli.py" "$@"
