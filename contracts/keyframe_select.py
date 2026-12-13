#!/usr/bin/env python3
"""关键帧选择（ks）契约：全帧 → 关键帧子集（规格书第 5.2 节，A4 结论）。

A4 实测结论（/media/hong/My Passport/data/2/export_genz，12945 全帧 → 2589 ks）:
    - ks/pose.jsonl 的 idx 相对全帧的差分恒为 5（最小=最大=平均=5）；
    - ks/stamps.txt 相邻间隔恒为 0.500 s（10 Hz 全帧的每 5 帧取 1）；
    - 位移差分中位 0.34 m、最大 0.486 m < 0.5 m，证明**位移阈值不是约束**；
    - 2589 = ceil(12945 / 5)，精确吻合固定时间间隔（0.5 s）采样。

因此固化策略（确定性，同输入同输出）:
    自上一关键帧的时间累计 >= time_threshold（默认 0.5 s，容差 1e-6）则选中；
    对 10 Hz 全帧恰为每 5 帧取 1，复现实测 2589 帧（±2%）。
    亦提供 --stride 固定步长模式（等价实现，用于对照）。

输出布局（HBA 输入，规格 5.1/5.2）:
    <ks_dir>/pcd/%06d.pcd   关键帧点云（默认硬链接，跨盘自动回退复制）
    <ks_dir>/pose.jsonl     一行 JSON，idx=**全帧 idx**，tx..qz=全帧位姿
    <ks_dir>/stamps.txt     关键帧时间戳（与 pose.jsonl 行序一致）

纯 Python（仅标准库），无 ROS 依赖。
"""
from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

from export_contract import (ContractError, load_pose_jsonl, load_stamps,  # noqa: E402
                             validate_export)

EPS = 1e-6


def select_indices(stamps: list[float], *, time_threshold: float = 0.5,
                   stride: int | None = None) -> list[int]:
    """确定性关键帧选择。返回全帧索引列表（升序，首帧恒入选）。

    stride 给定时为固定步长模式；否则按累计时间 >= time_threshold 选择。
    空输入抛 ContractError；单帧输入恒返回 [0]。
    """
    if not stamps:
        raise ContractError('关键帧选择：空输入（无帧时间戳）')
    if stride is not None:
        if stride < 1:
            raise ContractError(f'非法步长 stride={stride}（须 >= 1）')
        return list(range(0, len(stamps), stride))
    if time_threshold <= 0:
        raise ContractError(f'非法时间阈值 time_threshold={time_threshold}（须 > 0）')
    selected = [0]
    anchor = stamps[0]
    for index in range(1, len(stamps)):
        if stamps[index] - anchor >= time_threshold - EPS:
            selected.append(index)
            anchor = stamps[index]
    return selected


def materialize(export_dir, ks_dir, indices: list[int], *, copy: bool = False,
                overwrite: bool = False) -> dict:
    """按选中索引生成 ks 布局；行数等式与位姿来源在写入时再次强制。"""
    export_dir = Path(export_dir)
    ks_dir = Path(ks_dir)
    poses = load_pose_jsonl(export_dir / 'pose.jsonl')
    stamps = load_stamps(export_dir / 'stamps.txt')
    frames = sorted((export_dir / 'frames').glob('*.pcd'))
    if not (len(frames) == len(poses) == len(stamps)):
        raise ContractError('源导出布局行数等式破坏，拒绝做关键帧选择')

    pcd_dir = ks_dir / 'pcd'
    pcd_dir.mkdir(parents=True, exist_ok=True)
    existing = sorted(pcd_dir.glob('*.pcd'))
    if existing and not overwrite:
        raise ContractError(f'{ks_dir} 已含关键帧产物（{len(existing)} 个 pcd）；用 --overwrite 重建')
    for stale in existing:
        stale.unlink()
    for name in ('pose.jsonl', 'stamps.txt'):
        stale = ks_dir / name
        if stale.exists():
            stale.unlink()

    linked = copied = 0
    with open(ks_dir / 'pose.jsonl', 'w', encoding='utf-8') as fp, \
            open(ks_dir / 'stamps.txt', 'w', encoding='utf-8') as fs:
        for slot, index in enumerate(indices):
            source = frames[index]
            target = pcd_dir / f'{slot:06d}.pcd'
            if copy:
                target.write_bytes(source.read_bytes())
                copied += 1
            else:
                try:
                    os.link(source, target)
                    linked += 1
                except OSError:
                    target.write_bytes(source.read_bytes())
                    copied += 1
            record = poses[index]
            fp.write(json.dumps({key: record[key] for key in
                                 ('idx', 'tx', 'ty', 'tz', 'qw', 'qx', 'qy', 'qz')}) + '\n')
            fs.write(f'{stamps[index]:.2f}\n')
    return {'keyframes': len(indices), 'linked': linked, 'copied': copied}


def select_keyframes(export_dir, ks_dir=None, *, time_threshold: float = 0.5,
                     stride: int | None = None, copy: bool = False,
                     overwrite: bool = False) -> dict:
    export_dir = Path(export_dir)
    ks_dir = Path(ks_dir) if ks_dir else export_dir / 'ks'
    stamps = load_stamps(export_dir / 'stamps.txt')
    indices = select_indices(stamps, time_threshold=time_threshold, stride=stride)
    stats = materialize(export_dir, ks_dir, indices, copy=copy, overwrite=overwrite)
    stats.update({'export_dir': str(export_dir.resolve()), 'ks_dir': str(ks_dir.resolve()),
                  'time_threshold_s': None if stride else time_threshold, 'stride': stride,
                  'indices_sha256': _indices_digest(indices)})
    return stats


def _indices_digest(indices: list[int]) -> str:
    import hashlib
    return hashlib.sha256(','.join(map(str, indices)).encode('ascii')).hexdigest()


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='全帧 → 关键帧子集（ks 契约，A4 固化策略）')
    parser.add_argument('export_dir', help='GENZ_EXPORT_DIR 目录（须含 frames/pose/stamps）')
    parser.add_argument('--out', default=None, help='ks 输出目录（默认 <export>/ks）')
    parser.add_argument('--time-threshold', type=float, default=0.5,
                        help='时间间隔阈值 [s]（默认 0.5，A4 实测值）')
    parser.add_argument('--stride', type=int, default=None,
                        help='固定步长模式（如 5）；给出时覆盖 --time-threshold')
    parser.add_argument('--copy', action='store_true', help='复制而非硬链接点云')
    parser.add_argument('--overwrite', action='store_true', help='覆盖已有 ks 产物')
    parser.add_argument('--expect', type=int, default=None,
                        help='期望关键帧数（如基线 2589），配合 --tolerance 校验')
    parser.add_argument('--tolerance', type=float, default=0.02, help='期望帧数容差（默认 ±2%%）')
    args = parser.parse_args(argv)
    try:
        validate_export(args.export_dir, check_ks=False)
        stats = select_keyframes(args.export_dir, args.out,
                                 time_threshold=args.time_threshold, stride=args.stride,
                                 copy=args.copy, overwrite=args.overwrite)
    except ContractError as exc:
        print(f'[keyframe_select] FAILED: {exc}', file=sys.stderr)
        return 2
    print(json.dumps(stats, ensure_ascii=False, indent=2))
    if args.expect is not None:
        delta = abs(stats['keyframes'] - args.expect) / args.expect
        if delta > args.tolerance:
            print(f"[keyframe_select] 帧数 {stats['keyframes']} 偏离期望 {args.expect}"
                  f" 超过 ±{args.tolerance:.0%}", file=sys.stderr)
            return 3
        print(f"[keyframe_select] 帧数 {stats['keyframes']} 在期望 {args.expect}"
              f" ±{args.tolerance:.0%} 内")
    return 0


if __name__ == '__main__':
    sys.exit(main())
