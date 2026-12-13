#!/usr/bin/env python3
"""GenZ ks/ → map_package 适配器（供复用的 agt_map_optimization 编排器读取）。

规格第 5.2/5.3 节：ks/ 即 HBA 布局（pcd/ + pose.jsonl + stamps.txt），但复用的
编排器（零修改）输入是 map_package 布局：
    patches/*.pcd + poses_timed.txt + map.pcd（评估基线）
本适配器只做目录形态转换（硬链接回退复制），不改变任何位姿数值；loops.jsonl
与 pose_final*.json 由编排器重新生成（GenZ 无内建回环，必须重新做回环补检）。
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
from pathlib import Path


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='GenZ ks/ → map_package（编排器输入）')
    parser.add_argument('--ks', required=True, help='关键帧目录（pcd/ + pose.jsonl + stamps.txt）')
    parser.add_argument('--out', required=True, help='package 输出目录')
    parser.add_argument('--map', default=None, help='评估基线 map.pcd（如全帧 raw 重建图）')
    parser.add_argument('--copy', action='store_true', help='复制而非硬链接')
    args = parser.parse_args(argv)

    ks = Path(args.ks)
    out = Path(args.out)
    pcds = sorted((ks / 'pcd').glob('*.pcd'))
    poses = [json.loads(line) for line in
             (ks / 'pose.jsonl').read_text(encoding='utf-8').splitlines() if line.strip()]
    stamps = [float(line) for line in
              (ks / 'stamps.txt').read_text(encoding='utf-8').splitlines() if line.strip()]
    if not pcds:
        print(f'[ks_to_package] FAILED: {ks}/pcd 无点云', file=sys.stderr)
        return 2
    if not (len(pcds) == len(poses) == len(stamps)):
        print(f'[ks_to_package] FAILED: 行数等式破坏 pcd={len(pcds)} '
              f'pose={len(poses)} stamps={len(stamps)}', file=sys.stderr)
        return 2

    patches = out / 'patches'
    patches.mkdir(parents=True, exist_ok=True)
    for stale in patches.glob('*.pcd'):
        stale.unlink()
    lines: list[str] = []
    for slot, (pcd, pose, stamp) in enumerate(zip(pcds, poses, stamps)):
        name = f'{slot:06d}.pcd'
        target = patches / name
        if args.copy:
            shutil.copyfile(pcd, target)
        else:
            try:
                os.link(pcd, target)
            except OSError:
                shutil.copyfile(pcd, target)
        lines.append(f"{name} {stamp:.9f} {pose['tx']:.12g} {pose['ty']:.12g} "
                     f"{pose['tz']:.12g} {pose['qw']:.12g} {pose['qx']:.12g} "
                     f"{pose['qy']:.12g} {pose['qz']:.12g}")
    (out / 'poses_timed.txt').write_text('\n'.join(lines) + '\n', encoding='utf-8')

    if args.map:
        baseline = Path(args.map)
        if not baseline.is_file():
            print(f'[ks_to_package] FAILED: 基线 {baseline} 不存在', file=sys.stderr)
            return 2
        shutil.copyfile(baseline, out / 'map.pcd')

    print(json.dumps({'package': str(out.resolve()), 'patches': len(pcds),
                      'map': str(Path(args.map).resolve()) if args.map else None},
                     ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
