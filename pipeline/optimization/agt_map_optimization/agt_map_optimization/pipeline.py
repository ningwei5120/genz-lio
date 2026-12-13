"""End-to-end offline map optimization pipeline.

Stages: export -> loop re-detection -> PGO -> point-to-plane BA -> dense
rebuild -> quantitative evaluation. The heavy algorithms stay in the external
HBA toolkit (loops/pgo/ba binaries + rebuild/eval scripts); this package only
orchestrates, logs and packages the evidence bundle.
"""
from __future__ import annotations

import hashlib
import json
import os
import re
import subprocess
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

import yaml

from .pose_io import PackageError, build_hba_export, load_package_poses

DEFAULT_TOOLKIT = Path(os.environ.get('AGT_HBA_TOOLKIT', str(Path.home() / 'aicode' / 'HBA')))


class StageError(RuntimeError):
    """A pipeline stage failed; the message contains the log location."""


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def _git_head(path: Path) -> str:
    try:
        return subprocess.run(['git', '-C', str(path), 'rev-parse', 'HEAD'],
                              check=True, capture_output=True, text=True).stdout.strip()
    except (OSError, subprocess.CalledProcessError):
        return 'unversioned'


def _write_checksums(root: Path) -> dict[str, str]:
    checksums = {}
    for path in sorted(root.rglob('*')):
        if path.is_file() and path.name != 'checksums.sha256':
            checksums[path.relative_to(root).as_posix()] = _sha256(path)
    (root / 'checksums.sha256').write_text(
        ''.join(f'{digest}  {name}\n' for name, digest in checksums.items()), encoding='utf-8')
    return checksums


def _run(cmd: list[str], log_path: Path) -> str:
    log_path.parent.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    result = subprocess.run(cmd, capture_output=True, text=True)
    elapsed = time.monotonic() - started
    log_path.write_text(
        f'$ {" ".join(cmd)}\nexit={result.returncode} elapsed={elapsed:.1f}s\n\n'
        f'--- stdout ---\n{result.stdout}\n--- stderr ---\n{result.stderr}',
        encoding='utf-8')
    if result.returncode != 0:
        tail = (result.stderr or result.stdout).strip().splitlines()[-5:]
        raise StageError(f'stage failed (exit {result.returncode}): {cmd[0]} '
                         f'{cmd[1] if len(cmd) > 1 else ""} | log: {log_path} | '
                         + ' | '.join(tail))
    return result.stdout


def _require_toolkit(toolkit: Path) -> dict:
    hba = toolkit / 'build' / 'hba'
    rebuild = toolkit / 'scripts' / 'rebuild_dense_map.py'
    evaluate = toolkit / 'scripts' / 'eval_map.py'
    make_ascii = toolkit / 'scripts' / 'make_cc_ascii.py'
    missing = [str(path) for path in (hba, rebuild, evaluate)
               if not (path.is_file() and os.access(path, os.X_OK)) and not path.is_file()]
    if missing:
        raise StageError('HBA toolkit incomplete, missing: ' + ', '.join(missing)
                         + f' (set AGT_HBA_TOOLKIT or --toolkit; toolkit={toolkit})')
    return {'hba': hba, 'rebuild': rebuild, 'eval': evaluate,
            'make_ascii': make_ascii, 'head': _git_head(toolkit)}


def _parse_loops(stdout: str) -> dict:
    match = re.search(r'loops: (\d+) accepted \((\d+) verified\)', stdout)
    if not match:
        return {'accepted': None, 'verified': None}
    return {'accepted': int(match.group(1)), 'verified': int(match.group(2))}


def _parse_pgo(stdout: str) -> dict:
    match = re.search(r'error ([\d.eE+-]+) -> ([\d.eE+-]+)', stdout)
    if not match:
        return {'error_before': None, 'error_after': None}
    return {'error_before': float(match.group(1)), 'error_after': float(match.group(2))}


def _parse_eval(stdout: str) -> dict:
    metrics = {}
    for line in stdout.splitlines():
        parts = line.split()
        if len(parts) != 5 or not parts[0].endswith(('.pcd', '.ply')):
            continue
        try:
            metrics[parts[0]] = {'points': int(parts[1]), 'mme': float(parts[2]),
                                 'thickness_cm': float(parts[3]), 'planar': float(parts[4])}
        except ValueError:
            continue
    return metrics


def optimize(package: str | Path, out: str | Path | None = None,
             toolkit: str | Path = DEFAULT_TOOLKIT, voxel: float = 0.1,
             eval_voxel: float = 0.2, ascii_export: bool = False,
             skip_loops: bool = False, force: bool = False) -> dict:
    package = Path(package).expanduser().resolve()
    toolkit = Path(toolkit).expanduser().resolve()
    if not (package / 'patches').is_dir():
        raise PackageError(f'{package}: patches/ directory missing (not a source map package)')
    bundle = Path(out).expanduser().resolve() if out else package / 'optimization'
    if bundle == package or package in bundle.parents and bundle.name == 'patches':
        raise PackageError('refusing to write the optimization bundle into the package inputs')
    if bundle.exists() and any(bundle.iterdir()) and not force:
        raise StageError(f'optimization bundle already exists and is not empty: {bundle} (use --force)')
    tools = _require_toolkit(toolkit)
    poses, pose_source = load_package_poses(package)

    export_dir = bundle / 'hba_export'
    logs = bundle / 'logs'
    maps = bundle / 'maps'
    evald = bundle / 'eval'
    for directory in (export_dir, logs, maps, evald):
        directory.mkdir(parents=True, exist_ok=True)

    params = {
        'toolkit': str(toolkit), 'voxel': voxel, 'eval_voxel': eval_voxel,
        'skip_loops': skip_loops, 'pose_source': pose_source, 'package': str(package),
    }
    (bundle / 'config.yaml').write_text(yaml.safe_dump(
        {'format_version': 1, 'params': params}, sort_keys=True), encoding='utf-8')

    stages: dict[str, float] = {}
    results: dict[str, dict] = {}
    started = time.monotonic()

    def timed(name: str):
        mark = {'t': time.monotonic()}
        return lambda: stages.__setitem__(name, round(time.monotonic() - mark['t'], 1))

    done = timed('export')
    export_summary = build_hba_export(package, export_dir)
    done()
    results['export'] = export_summary

    if skip_loops:
        (export_dir / 'loops.jsonl').write_text('', encoding='utf-8')
        results['loops'] = {'accepted': 0, 'verified': 0, 'skipped': True}
    else:
        done = timed('loops')
        stdout = _run([str(tools['hba']), 'loops', '--dir', str(export_dir)],
                      logs / 'loops.log')
        done()
        results['loops'] = _parse_loops(stdout)

    done = timed('pgo')
    stdout = _run([str(tools['hba']), 'pgo', '--dir', str(export_dir)], logs / 'pgo.log')
    done()
    results['pgo'] = _parse_pgo(stdout)
    pose_pgo = export_dir / 'pose_pgo.json'
    if not pose_pgo.is_file():
        raise StageError(f'PGO did not produce {pose_pgo}')

    done = timed('ba')
    pose_ba = export_dir / 'pose_ba.json'
    stdout = _run([str(tools['hba']), 'ba', '--dir', str(export_dir),
                   '--poses', str(pose_pgo), '--out', str(pose_ba)], logs / 'ba.log')
    done()
    if not pose_ba.is_file():
        raise StageError(f'BA did not produce {pose_ba}')
    pose_final = export_dir / 'pose_final.json'
    pose_final.write_bytes(pose_ba.read_bytes())

    refined = maps / 'global_map_refined.ply'
    done = timed('rebuild')
    _run([sys.executable, str(tools['rebuild']), '--pcd-dir', str(export_dir / 'pcd'),
          '--poses', str(pose_final), '--voxel', str(voxel), '--out', str(refined)],
         logs / 'rebuild.log')
    done()

    package_map = package / 'map.pcd'
    if not package_map.is_file():
        raise StageError(f'{package}: map.pcd missing (baseline required for evaluation)')
    done = timed('eval')
    stdout = _run([sys.executable, str(tools['eval']), '--voxel', str(eval_voxel),
                   str(package_map), str(refined)], logs / 'eval.log')
    done()
    metrics = _parse_eval(stdout)
    (evald / 'metrics.txt').write_text(stdout, encoding='utf-8')
    (evald / 'metrics.json').write_text(json.dumps(metrics, indent=2), encoding='utf-8')
    results['metrics'] = metrics

    if ascii_export and tools['make_ascii'].is_file():
        done = timed('ascii')
        _run([sys.executable, str(tools['make_ascii']), '--ply-only', str(refined)],
             logs / 'ascii.log')
        done()

    total = round(time.monotonic() - started, 1)
    summary = {
        'bundle': str(bundle), 'package': str(package),
        'patches': export_summary['patches'],
        'loops': results['loops'], 'pgo': results['pgo'],
        'metrics': metrics, 'stage_seconds': stages, 'total_seconds': total,
        'refined_map': str(refined),
    }

    manifest = {
        'format_version': 1,
        'artifact_kind': 'map_optimization',
        'created_utc': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        'inputs': {
            'map_package': str(package),
            'package_manifest_sha256': _sha256(package / 'manifest.yaml')
            if (package / 'manifest.yaml').is_file() else None,
            'pose_source': pose_source, 'patches': export_summary['patches'],
        },
        'tool': {'name': 'hba', 'toolkit': str(toolkit),
                 'toolkit_head': tools['head'], 'hba_binary': str(tools['hba'])},
        'params': params,
        'results': {'loops': results['loops'], 'pgo': results['pgo'],
                    'stage_seconds': stages, 'total_seconds': total},
        'metrics': metrics,
        'files': _write_checksums(bundle),
    }
    (bundle / 'manifest.yaml').write_text(yaml.safe_dump(manifest, sort_keys=True), encoding='utf-8')
    _write_checksums(bundle)

    (bundle / 'README.md').write_text(
        '# 地图优化证据包（map optimization bundle）\n\n'
        f'- 输入包：`{package}`（{export_summary["patches"]} 个关键帧 patch，位姿来自 `{pose_source}`）\n'
        f'- 工具链：`{toolkit}`（外部锁定依赖，HEAD `{tools["head"]}`）\n'
        f'- 回环：{results["loops"]}\n'
        f'- PGO 误差：{results["pgo"]}\n'
        f'- 精化稠密图：`{refined}`\n'
        f'- 指标：`eval/metrics.json`（voxel {eval_voxel} 统一口径）\n\n'
        '## 目录\n\n'
        '- `hba_export/`：HBA 输入（`pcd/` 硬链接、`pose.jsonl`、`stamps.txt`）与全部中间位姿\n'
        '  （`loops.jsonl`、`pose_pgo.json`、`pose_ba.json`、`pose_final.json`）\n'
        '- `logs/`：每个阶段的原始命令、退出码、stdout/stderr\n'
        '- `maps/`：优化后稠密地图（PLY）；基线为输入包的 `map.pcd` 本身\n'
        '- `eval/`：量化评估（MME/平面厚度，含原始输出）\n'
        '- `manifest.yaml` + `checksums.sha256`：输入哈希、工具版本、参数与全部文件校验和\n\n'
        '## 复跑\n\n'
        f'```bash\npython3 -m agt_map_optimization.cli run --package "{package}" '
        f'--toolkit "{toolkit}" --voxel {voxel} --eval-voxel {eval_voxel} --force\n```\n',
        encoding='utf-8')
    return summary
