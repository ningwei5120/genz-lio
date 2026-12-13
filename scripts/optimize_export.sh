#!/usr/bin/env bash
# ks/ → 离线优化（回环补检必须 → PGO → 点面 BA → 稠密重建 → 定量评估）+ 证据包。
# 编排逻辑复用 mapmake 重构项目的 agt_map_optimization（pipeline/optimization/，零修改）。
#
# 两种调用形式（等价）：
#   optimize_export.sh <导出目录> [选项]            （命令行/回归用）
#   optimize_export.sh run --package <导出目录> [选项]  （UI 控制台 {{OPTIMIZE_CLI}}）
#
# 证据包 <导出目录>/agt_opt 顶层约定（供 UI 读取/校验）：
#   eval/metrics.json      三图同口径指标（角色化）+ loops/pgo 摘要（{{METRICS_FILE}}）
#   manifest.json          证据包摘要（输入/参数/工具版本）
#   checksums.sha256       覆盖 agt_opt 内全部文件（不含自身），sha256sum -c 可校验
set -u
PROJECT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)

usage() {
    cat <<'EOF'
用法: optimize_export.sh [run] <导出目录>|--package <导出目录> [选项]

要求 <导出目录>/ks/ 已由 select_keyframes.sh 生成。
产物: <导出目录>/agt_opt/（证据包，eval/metrics.json + manifest.json + checksums.sha256）

选项:
  --package DIR       导出目录（与位置参数二选一；UI 控制台形式）
  --voxel F           精化稠密图体素（默认 0.1）
  --eval-voxel F      评估重采样体素（默认 0.2，三图同口径）
  --cores LIST        taskset CPU 列表（默认 0-5）
  --nice N            nice 值（默认 10）
  --skip-loops        跳过回环补检（零回环边 PGO+BA；仅限回归对照，不得作为默认）
  --skip-noloops      跳过无回环对照组（默认跑两遍：loops 必需 + 无 loops 对照）
  --ascii             额外导出 *_ascii.ply（CloudCompare 兼容）
  --force             覆盖已有 agt_opt 产物（用户显式选择）
  --tail-only         仅重跑尾段 [5/6][6/6]（全帧重建 + 三图评估 + 封包），
                      要求 agt_opt/bundle_* 已存在
  -h, --help          显示本帮助
EOF
}

die() { echo "[optimize_export] FAILED: $*" >&2; exit 2; }

[ $# -ge 1 ] || { usage; exit 2; }
case "$1" in -h|--help) usage; exit 0 ;; esac
[ "$1" = "run" ] && shift

EXPORT_DIR=""
VOXEL=0.1 EVAL_VOXEL=0.2 CORES=${CORES:-0-5} NICE=${NICE:-10}
RUN_NOLOOPS=1 SKIP_LOOPS=0 FORCE=0 TAIL_ONLY=0 ASCII=0
while [ $# -gt 0 ]; do
    case "$1" in
        --package)
            [ -n "${2:-}" ] || die "--package 缺参数"
            EXPORT_DIR=$2; shift 2 ;;
        --voxel) VOXEL=$2; shift 2 ;;
        --eval-voxel) EVAL_VOXEL=$2; shift 2 ;;
        --cores) CORES=$2; shift 2 ;;
        --nice) NICE=$2; shift 2 ;;
        --skip-loops) SKIP_LOOPS=1; RUN_NOLOOPS=0; shift ;;
        --skip-noloops) RUN_NOLOOPS=0; shift ;;
        --ascii) ASCII=1; shift ;;
        --force) FORCE=1; shift ;;
        --tail-only) TAIL_ONLY=1; shift ;;
        -h|--help) usage; exit 0 ;;
        *)
            if [ -z "$EXPORT_DIR" ] && [ "${1#-}" = "$1" ]; then
                EXPORT_DIR=$1; shift
            else
                die "未知参数: $1（--help 查看用法）"
            fi ;;
    esac
done
[ -n "$EXPORT_DIR" ] || die "缺导出目录（位置参数或 --package）"
[ -d "$EXPORT_DIR" ] || die "导出目录不存在: $EXPORT_DIR"
EXPORT_DIR=$(cd "$EXPORT_DIR" && pwd)
[ -d "$EXPORT_DIR/ks/pcd" ] || die "缺 $EXPORT_DIR/ks/（先跑 select_keyframes.sh）"
[ -d "$EXPORT_DIR/frames" ] || die "缺 $EXPORT_DIR/frames/（不是 export_genz 布局）"

TOOLKIT="$PROJECT_DIR/external/hba_toolkit"
HBA="$TOOLKIT/build/hba"
REBUILD="$TOOLKIT/scripts/rebuild_dense_map.py"
EVAL="$TOOLKIT/scripts/eval_map.py"
MAKE_CC="$TOOLKIT/scripts/make_cc_ascii.py"
[ -x "$HBA" ] || die "HBA 二进制缺失: $HBA"
[ -f "$REBUILD" ] && [ -f "$EVAL" ] || die "HBA 脚本缺失（$TOOLKIT/scripts）"

# 会话状态（若存在）必须是 completed 才允许优化：不把取消/失败会话的产物声明为已验证。
# （无 session.json 的旧 CLI 导出目录仍允许：契约校验在 [0/6] 兜底。）
if [ -f "$EXPORT_DIR/session.json" ]; then
    SESSION_STATUS=$(python3 - "$EXPORT_DIR/session.json" <<'PY'
import json, sys
try:
    print(json.load(open(sys.argv[1]).get('status', ''))
)
except Exception:
    print('')
PY
)
    if [ -n "$SESSION_STATUS" ] && [ "$SESSION_STATUS" != "completed" ]; then
        die "会话状态为 $SESSION_STATUS（非 completed），拒绝优化未验证产物"
    fi
fi

WORK="$EXPORT_DIR/agt_opt"
PYTHONPATH="$PROJECT_DIR/pipeline/optimization/agt_map_optimization${PYTHONPATH:+:$PYTHONPATH}"
export PYTHONPATH
T() { taskset -c "$CORES" nice -n "$NICE" "$@"; }

# ---- 封包：eval/metrics.json + manifest.json + 顶层 checksums.sha256 + 自校验 ----
seal_bundle() {
    echo "== [6/6b] 证据包顶层封包（metrics.json / manifest.json / checksums.sha256）"
    python3 - "$WORK" "$VOXEL" "$EVAL_VOXEL" "$SKIP_LOOPS" "$ASCII" "$PROJECT_DIR" <<'PY'
import hashlib, json, re, sys, yaml
from pathlib import Path
from datetime import datetime, timezone

work = Path(sys.argv[1])
voxel, eval_voxel = float(sys.argv[2]), float(sys.argv[3])
skip_loops = sys.argv[4] == '1'
ascii_export = sys.argv[5] == '1'
project_dir = sys.argv[6]

def pcd_points(path):
    with open(path, 'rb') as fh:
        for line in fh:
            if line.startswith(b'POINTS '):
                return int(line.split()[1])
            if line.startswith(b'DATA'):
                break
    return None

def load_yaml(path):
    if not path.is_file():
        return {}
    try:
        return yaml.safe_load(path.read_text()) or {}
    except Exception:
        return {}

three = (work / 'eval/three_maps.txt').read_text(errors='replace')
rows = [line.split() for line in three.splitlines()
        if line.strip() and not line.startswith('map') and len(line.split()) == 5]
labels = ['raw']
if (work / 'bundle_noloops').is_dir():
    labels.append('refined_noloops')
labels.append('refined_loops')
files = {'raw': 'maps/global_map_odom_raw.pcd',
         'refined_noloops': 'bundle_noloops/maps/global_map_refined_allframes.pcd',
         'refined_loops': 'bundle_loops/maps/global_map_refined_allframes.pcd'}
evaluated = dict(zip(labels, rows))
maps = {}
for label in labels:
    row = evaluated.get(label)
    rel = files[label]
    entry = {'file': rel, 'map_points': pcd_points(work / rel)}
    if row:
        entry.update(samples=int(row[1]), mme=float(row[2]),
                     thickness_cm=float(row[3]), planar=float(row[4]))
    maps[label] = entry

primary = 'bundle_loops' if (work / 'bundle_loops').is_dir() else 'bundle_noloops'
manifest = load_yaml(work / primary / 'manifest.yaml') or load_yaml(work / 'bundle_loops/manifest.yaml')
loops = manifest.get('loops') or {}
metrics = {
    'voxel': voxel, 'eval_voxel': eval_voxel, 'skip_loops': skip_loops,
    'ascii': ascii_export, 'primary_bundle': primary,
    'maps': maps,
    'loops': {'accepted': loops.get('accepted'), 'verified': loops.get('verified')},
    'pgo': manifest.get('pgo'),
    'stage_seconds': manifest.get('stage_seconds'),
    'total_seconds': manifest.get('total_seconds'),
    'bundles': [name for name in ('bundle_loops', 'bundle_noloops')
                if (work / name).is_dir()],
}
(work / 'eval/metrics.json').write_text(json.dumps(metrics, ensure_ascii=False, indent=2) + '\n')
(work / 'eval/summary.json').write_text(json.dumps(metrics, ensure_ascii=False, indent=2) + '\n')

payload = {
    'artifact_kind': 'genz_lio_optimization',
    'package': str(work.parent),
    'voxel': voxel, 'eval_voxel': eval_voxel,
    'skip_loops': skip_loops, 'ascii': ascii_export,
    'loops': metrics['loops'], 'pgo': metrics['pgo'],
    'metrics': str(work / 'eval/metrics.json'),
    'total_seconds': metrics['total_seconds'],
}
sys.path.insert(0, str(Path(project_dir) / 'contracts'))
from evidence import write_manifest  # noqa: E402
write_manifest(work, payload, kind='genz_lio_optimization')

# 顶层 checksums：覆盖 agt_opt 内全部文件（含子包 checksums 自身），不含顶层自身。
listing = []
for path in sorted(work.rglob('*')):
    if not path.is_file() or path.name == 'checksums.sha256' and path.parent == work:
        continue
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    listing.append(f'{digest}  {path.relative_to(work).as_posix()}')
(work / 'checksums.sha256').write_text('\n'.join(listing) + '\n')
print(json.dumps({'files': len(listing), 'metrics': str(work / 'eval/metrics.json')},
                 ensure_ascii=False))
PY
    ( cd "$WORK" && sha256sum -c checksums.sha256 --quiet ) \
        || die "证据包写入后自校验失败"
    echo "   证据包: $WORK（checksums.sha256 覆盖 $(wc -l < "$WORK/checksums.sha256") 个文件）"
    python3 - "$WORK" <<'PY'
import json, sys
print((__import__('pathlib').Path(sys.argv[1]) / 'eval/metrics.json').read_text())
PY
}

# ---- 阶段 [5/6][6/6] ----
run_tail() {
    echo "== [5/6] 全帧插值稠密重建（规格 8.3 口径：frames + 精化关键帧位姿，SE(3) 插值）"
    REBUILD_ALL() {
        local bundle=$1 tag=$2
        T python3 "$REBUILD" --pcd-dir "$EXPORT_DIR/frames" \
            --stamps "$EXPORT_DIR/frames_stamps.txt" \
            --poses "$bundle/hba_export/pose_final.json" \
            --kf-stamps "$EXPORT_DIR/ks/stamps.txt" --voxel "$VOXEL" \
            --out "$bundle/maps/global_map_refined_allframes.pcd" \
            > "$WORK/logs/rebuild_allframes_$tag.log" 2>&1 \
            || { tail -5 "$WORK/logs/rebuild_allframes_$tag.log"; die "全帧重建失败（$tag）"; }
    }
    [ -d "$WORK/bundle_loops" ] && REBUILD_ALL "$WORK/bundle_loops" loops
    [ -d "$WORK/bundle_noloops" ] && REBUILD_ALL "$WORK/bundle_noloops" noloops

    if [ "$ASCII" -eq 1 ]; then
        echo "== [5/6b] ASCII PLY 导出（--ascii：CloudCompare 兼容）"
        MAPS_ASCII=("$WORK/maps/global_map_odom_raw.pcd")
        [ -d "$WORK/bundle_noloops" ] && MAPS_ASCII+=("$WORK/bundle_noloops/maps/global_map_refined_allframes.pcd")
        [ -d "$WORK/bundle_loops" ] && MAPS_ASCII+=("$WORK/bundle_loops/maps/global_map_refined_allframes.pcd")
        [ -f "$MAKE_CC" ] || die "make_cc_ascii.py 缺失"
        T python3 "$MAKE_CC" --ply-only "${MAPS_ASCII[@]}" \
            > "$WORK/logs/make_cc_ascii.log" 2>&1 \
            || { tail -20 "$WORK/logs/make_cc_ascii.log"; die "ASCII PLY 导出失败"; }
    fi

    echo "== [6/6] 三图同口径评估（voxel $EVAL_VOXEL）+ 封包"
    MAPS=("$WORK/maps/global_map_odom_raw.pcd")
    [ -d "$WORK/bundle_noloops" ] && \
        MAPS+=("$WORK/bundle_noloops/maps/global_map_refined_allframes.pcd")
    [ -d "$WORK/bundle_loops" ] && \
        MAPS+=("$WORK/bundle_loops/maps/global_map_refined_allframes.pcd")
    T python3 "$EVAL" --voxel "$EVAL_VOXEL" "${MAPS[@]}" > "$WORK/eval/three_maps.txt" 2>&1 \
        || { tail -10 "$WORK/eval/three_maps.txt"; die "三图评估失败"; }
    cat "$WORK/eval/three_maps.txt"

    # 编排器在写 checksums 之后才写 README，导致自校验报"未被清单覆盖"，在此重新封包子包。
    for b in bundle_loops bundle_noloops; do
        [ -d "$WORK/$b" ] && python3 "$PROJECT_DIR/contracts/evidence.py" write "$WORK/$b" >/dev/null \
            && python3 "$PROJECT_DIR/contracts/evidence.py" verify "$WORK/$b" | sed "s/^/   /"
    done
    seal_bundle
}

# ---- 阶段 [0/6]..[4/6] + 尾段（非 --tail-only 时）----
run_main() {
    echo "== [0/6] 契约校验"
    python3 "$PROJECT_DIR/contracts/export_contract.py" "$EXPORT_DIR"

    echo "== [1/6] 全帧 raw 基线重建（voxel $VOXEL）"
    T python3 "$REBUILD" --pcd-dir "$EXPORT_DIR/frames" --stamps "$EXPORT_DIR/frames_stamps.txt" \
        --poses "$EXPORT_DIR/pose.jsonl" --voxel "$VOXEL" \
        --out "$WORK/maps/global_map_odom_raw.pcd" > "$WORK/logs/rebuild_raw.log" 2>&1 \
        || { tail -5 "$WORK/logs/rebuild_raw.log"; die "raw 重建失败"; }

    echo "== [2/6] ks → map_package 适配"
    T python3 "$PROJECT_DIR/pipeline/optimization/ks_to_package.py" \
        --ks "$EXPORT_DIR/ks" --out "$WORK/package" \
        --map "$WORK/maps/global_map_odom_raw.pcd" > "$WORK/logs/ks_to_package.log" 2>&1 \
        || { cat "$WORK/logs/ks_to_package.log"; die "ks→package 失败"; }

    if [ "$SKIP_LOOPS" -eq 1 ]; then
        echo "== [3/6] 主流程：--skip-loops（零回环边 PGO+BA；仅限回归对照）"
        T python3 -m agt_map_optimization.cli run --package "$WORK/package" \
            --out "$WORK/bundle_loops" --toolkit "$TOOLKIT" \
            --voxel "$VOXEL" --eval-voxel "$EVAL_VOXEL" --skip-loops --force \
            > "$WORK/logs/orchestrator_loops.log" 2>&1 \
            || { tail -20 "$WORK/logs/orchestrator_loops.log"; die "主流程编排失败（--skip-loops）"; }
        echo "== [4/6] 跳过无回环对照组（与主流程等价）"
    else
        echo "== [3/6] 主流程：loops（必须）→ PGO → BA → 重建 → 评估"
        T python3 -m agt_map_optimization.cli run --package "$WORK/package" \
            --out "$WORK/bundle_loops" --toolkit "$TOOLKIT" \
            --voxel "$VOXEL" --eval-voxel "$EVAL_VOXEL" --force \
            > "$WORK/logs/orchestrator_loops.log" 2>&1 \
            || { tail -20 "$WORK/logs/orchestrator_loops.log"; die "loops 编排失败"; }
        if [ "$RUN_NOLOOPS" -eq 1 ]; then
            echo "== [4/6] 对照组：--skip-loops（仅回归对照，非默认路径）"
            T python3 -m agt_map_optimization.cli run --package "$WORK/package" \
                --out "$WORK/bundle_noloops" --toolkit "$TOOLKIT" \
                --voxel "$VOXEL" --eval-voxel "$EVAL_VOXEL" --skip-loops --force \
                > "$WORK/logs/orchestrator_noloops.log" 2>&1 \
                || { tail -20 "$WORK/logs/orchestrator_noloops.log"; die "无回环对照编排失败"; }
        else
            echo "== [4/6] 跳过无回环对照组"
        fi
    fi
    run_tail
}

# 后台作业 + 进程组终止：停止信号能到达真正的算法进程（python → hba）。
supervise() {
    set -m
    "$@" &
    local job=$!
    trap 'kill -TERM -- -"$job" 2>/dev/null || kill -TERM "$job" 2>/dev/null' TERM INT
    local rc=0
    wait "$job" || rc=$?
    trap - TERM INT
    if [ "$rc" -gt 128 ]; then
        wait "$job" 2>/dev/null || true
        echo "[optimize_export] FAILED: 收到终止信号，已中止（未封包，不声明验证）" >&2
        exit 143
    fi
    exit "$rc"
}

if [ "$TAIL_ONLY" -eq 1 ]; then
    if [ ! -d "$WORK/bundle_loops" ] && [ ! -d "$WORK/bundle_noloops" ]; then
        die "--tail-only 要求 $WORK/bundle_loops 或 bundle_noloops 已存在"
    fi
    mkdir -p "$WORK/maps" "$WORK/eval" "$WORK/logs"
else
    if [ -d "$WORK" ] && [ -n "$(ls -A "$WORK" 2>/dev/null)" ] && [ "$FORCE" -eq 0 ]; then
        die "$WORK 非空（--force 覆盖）"
    fi
    rm -rf "$WORK"
    mkdir -p "$WORK/maps" "$WORK/eval" "$WORK/logs"
fi

if [ "$TAIL_ONLY" -eq 1 ]; then
    supervise run_tail
else
    supervise run_main
fi
