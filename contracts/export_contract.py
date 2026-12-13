#!/usr/bin/env python3
"""export_genz 布局契约：读写与校验（规格书第 5.1 节）。

布局（GENZ_EXPORT_DIR 导出模式产物）:
    <export_dir>/
      frames/000000.pcd …      全帧稠密去畸变云（PCD float32 x y z intensity）
      frames_stamps.txt        逐帧时间戳（与 frames 行序一致）
      pose.jsonl               逐帧位姿 {"idx","tx","ty","tz","qw","qx","qy","qz"}
      stamps.txt               逐帧时间戳（与 pose.jsonl 行序一致）
      ks/                      关键帧选择产物（可选，由 keyframe_select.py 生成）:
        pcd/%06d.pcd、pose.jsonl、stamps.txt（loops.jsonl / pose_final*.json 亦在此）

语义约束（校验器强制）:
    - pose.jsonl / stamps.txt / frames_stamps.txt 行数 == frames/ 云数；
    - idx 严格递增且等于 0..N-1；
    - 四元数接近单位模长；位姿数值有限；
    - frames_stamps 单调不减、无重复回退；
    - ks/ 若存在则同样成对（行数 == 云数），且 ks idx 为全帧 idx 的严格递增子集。

纯 Python（仅标准库），无 ROS 依赖。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

POSE_KEYS = ('idx', 'tx', 'ty', 'tz', 'qw', 'qx', 'qy', 'qz')


class ContractError(ValueError):
    """export_genz 布局或内容违反契约。"""


def _finite(value) -> bool:
    return isinstance(value, (int, float)) and math.isfinite(value)


def load_pose_jsonl(path: Path) -> list[dict]:
    """逐行解析 pose.jsonl；每行一个 JSON 对象，字段与数值做严格校验。"""
    path = Path(path)
    poses: list[dict] = []
    with open(path, encoding='utf-8') as fp:
        for lineno, line in enumerate(fp, 1):
            line = line.strip()
            if not line:
                raise ContractError(f'{path}:{lineno}: 空行（pose.jsonl 不得含空行）')
            try:
                record = json.loads(line)
            except json.JSONDecodeError as exc:
                raise ContractError(f'{path}:{lineno}: 坏 JSON: {exc}') from exc
            if not isinstance(record, dict):
                raise ContractError(f'{path}:{lineno}: 行内容不是 JSON 对象')
            missing = [key for key in POSE_KEYS if key not in record]
            if missing:
                raise ContractError(f'{path}:{lineno}: 缺字段 {missing}')
            for key in POSE_KEYS:
                if not _finite(record[key]):
                    raise ContractError(f'{path}:{lineno}: 字段 {key}={record[key]!r} 非有限数值')
            qnorm = math.sqrt(sum(record[k] ** 2 for k in ('qw', 'qx', 'qy', 'qz')))
            if abs(qnorm - 1.0) > 1e-3:
                raise ContractError(f'{path}:{lineno}: 四元数模长 {qnorm:.6f} 偏离 1 超过 1e-3')
            poses.append(record)
    return poses


def load_stamps(path: Path) -> list[float]:
    path = Path(path)
    stamps: list[float] = []
    with open(path, encoding='utf-8') as fp:
        for lineno, line in enumerate(fp, 1):
            line = line.strip()
            if not line:
                raise ContractError(f'{path}:{lineno}: 空行')
            try:
                value = float(line)
            except ValueError as exc:
                raise ContractError(f'{path}:{lineno}: 非数值时间戳 {line!r}') from exc
            if not math.isfinite(value):
                raise ContractError(f'{path}:{lineno}: 非有限时间戳')
            stamps.append(value)
    return stamps


def check_pcd(path: Path) -> int:
    """最小 PCD 头校验：字段含 x y z、点数 > 0、DATA 合法。返回点数。"""
    path = Path(path)
    header = {}
    with open(path, 'rb') as fp:
        for _ in range(64):
            raw = fp.readline()
            if not raw:
                raise ContractError(f'{path}: PCD 头不完整')
            parts = raw.decode('ascii', 'replace').split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == 'DATA':
                break
        else:
            raise ContractError(f'{path}: 未找到 DATA 行')
    fields = [name.lower() for name in header.get('FIELDS', [])]
    if not all(axis in fields for axis in ('x', 'y', 'z')):
        raise ContractError(f'{path}: PCD 字段缺少 x/y/z: {fields}')
    if 'POINTS' in header:
        points = int(header['POINTS'][0])
    elif 'WIDTH' in header and 'HEIGHT' in header:
        points = int(header['WIDTH'][0]) * int(header['HEIGHT'][0])
    else:
        raise ContractError(f'{path}: PCD 头缺少 POINTS/WIDTH')
    if points <= 0:
        raise ContractError(f'{path}: PCD 点数为 {points}')
    data = (header.get('DATA') or [''])[0].lower()
    if data not in ('ascii', 'binary', 'binary_compressed'):
        raise ContractError(f'{path}: 非法 DATA 模式 {data!r}')
    return points


def _list_pcd(dir_path: Path) -> list[Path]:
    if not dir_path.is_dir():
        raise ContractError(f'{dir_path}: 目录不存在')
    files = sorted(dir_path.glob('*.pcd'))
    if not files:
        raise ContractError(f'{dir_path}: 无 *.pcd 文件')
    return files


def validate_export(export_dir, *, check_ks: bool = True, sample_pcd: int = 3) -> dict:
    """校验 export_genz 布局，返回摘要；违反契约抛 ContractError。"""
    export_dir = Path(export_dir)
    if not export_dir.is_dir():
        raise ContractError(f'{export_dir}: 导出目录不存在')

    frames = _list_pcd(export_dir / 'frames')
    n = len(frames)
    # 命名连续性：000000.pcd … 无空洞
    for offset, frame in enumerate(frames):
        if frame.name != f'{offset:06d}.pcd':
            raise ContractError(f'{export_dir}/frames: 命名不连续（期望 {offset:06d}.pcd，实见 {frame.name}）')

    poses = load_pose_jsonl(export_dir / 'pose.jsonl')
    stamps = load_stamps(export_dir / 'stamps.txt')
    frame_stamps = load_stamps(export_dir / 'frames_stamps.txt')
    if len(poses) != n:
        raise ContractError(f'行数等式破坏：frames={n} != pose.jsonl={len(poses)}')
    if len(stamps) != n:
        raise ContractError(f'行数等式破坏：frames={n} != stamps.txt={len(stamps)}')
    if len(frame_stamps) != n:
        raise ContractError(f'行数等式破坏：frames={n} != frames_stamps.txt={len(frame_stamps)}')
    for offset, record in enumerate(poses):
        if record['idx'] != offset:
            raise ContractError(f'pose.jsonl 第 {offset + 1} 行 idx={record["idx"]}（应严格递增 0..N-1）')
    for offset in range(1, n):
        if frame_stamps[offset] <= frame_stamps[offset - 1]:
            raise ContractError(
                f'frames_stamps 非单调递增：行 {offset} {frame_stamps[offset - 1]!r} -> {frame_stamps[offset]!r}')

    intervals = [b - a for a, b in zip(frame_stamps, frame_stamps[1:])]
    summary = {
        'export_dir': str(export_dir.resolve()),
        'frames': n,
        'duration_s': round(frame_stamps[-1] - frame_stamps[0] + (intervals[-1] if intervals else 0.0), 4),
        'median_dt_s': round(sorted(intervals)[len(intervals) // 2], 6) if intervals else None,
        'frequency_hz': round(1.0 / (sorted(intervals)[len(intervals) // 2]), 3) if intervals else None,
    }
    for frame in (frames[0], frames[n // 2], frames[-1])[:sample_pcd]:
        summary.setdefault('pcd_points_sampled', []).append(check_pcd(frame))

    if check_ks and (export_dir / 'ks' / 'pcd').is_dir():
        ks_pcd = _list_pcd(export_dir / 'ks' / 'pcd')
        ks_poses = load_pose_jsonl(export_dir / 'ks' / 'pose.jsonl')
        ks_stamps = load_stamps(export_dir / 'ks' / 'stamps.txt')
        if not (len(ks_pcd) == len(ks_poses) == len(ks_stamps)):
            raise ContractError(
                f'ks 行数等式破坏：pcd={len(ks_pcd)} pose={len(ks_poses)} stamps={len(ks_stamps)}')
        previous = -1
        for record in ks_poses:
            if not (0 <= record['idx'] < n) or record['idx'] <= previous:
                raise ContractError(f'ks/pose.jsonl: idx={record["idx"]} 不是全帧范围的严格递增子集')
            previous = record['idx']
        if frame_stamps and ks_stamps:
            lo, hi = frame_stamps[0] - 1.0, frame_stamps[-1] + 1.0
            if not all(lo <= stamp <= hi for stamp in ks_stamps):
                raise ContractError('ks/stamps.txt 超出全帧时间戳范围')
        summary['ks'] = {'keyframes': len(ks_pcd),
                         'ratio': round(len(ks_pcd) / n, 4)}
    return summary


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='校验 export_genz 导出布局（第 5.1 节契约）')
    parser.add_argument('export_dir', help='GENZ_EXPORT_DIR 目录')
    parser.add_argument('--no-ks', action='store_true', help='跳过 ks/ 校验')
    parser.add_argument('--json', action='store_true', help='以 JSON 输出摘要')
    args = parser.parse_args(argv)
    try:
        summary = validate_export(args.export_dir, check_ks=not args.no_ks)
    except ContractError as exc:
        print(f'[export_contract] FAILED: {exc}', file=sys.stderr)
        return 2
    print(json.dumps(summary, ensure_ascii=False, indent=2) if args.json
          else f"[export_contract] OK: {summary['frames']} frames, "
               f"{summary['frequency_hz']} Hz, ks={summary.get('ks', 'absent')}")
    return 0


if __name__ == '__main__':
    sys.exit(main())
