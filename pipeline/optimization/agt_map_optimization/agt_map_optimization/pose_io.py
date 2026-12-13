"""Pose parsing and HBA export layout building for map packages."""
from __future__ import annotations

import json
import os
import shutil
from pathlib import Path


class PackageError(ValueError):
    """Invalid map package or pose file content."""


def parse_pose_lines(path: Path, timed: bool) -> list[tuple[str, float | None, tuple[float, ...]]]:
    """Parse poses.txt (8 tokens) or poses_timed.txt (9 tokens) lines.

    Line grammar:
      <patch> tx ty tz qw qx qy qz
      <patch> <sec>.<nsec> tx ty tz qw qx qy qz
    """
    path = Path(path)
    poses: list[tuple[str, float | None, tuple[float, ...]]] = []
    for lineno, line in enumerate(path.read_text(encoding='utf-8').splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        name = parts[0]
        if not name.endswith('.pcd'):
            name += '.pcd'
        expected = 9 if timed else 8
        if len(parts) != expected:
            raise PackageError(f'{path}:{lineno}: expected {expected} tokens, got {len(parts)}: {line!r}')
        stamp = float(parts[1]) if timed else None
        values = tuple(float(value) for value in parts[2 if timed else 1:])
        if not all(value == value and abs(value) != float('inf') for value in values):
            raise PackageError(f'{path}:{lineno}: non-finite pose value')
        poses.append((name, stamp, values))
    if not poses:
        raise PackageError(f'no pose records in {path}')
    return poses


def load_package_poses(package: Path) -> tuple[list[tuple[str, float | None, tuple[float, ...]]], str]:
    package = Path(package)
    timed = package / 'poses_timed.txt'
    plain = package / 'poses.txt'
    if timed.is_file():
        return parse_pose_lines(timed, timed=True), 'poses_timed.txt'
    if plain.is_file():
        return parse_pose_lines(plain, timed=False), 'poses.txt'
    raise PackageError(f'{package}: neither poses_timed.txt nor poses.txt found')


def build_hba_export(package: Path, export_dir: Path, *, link: bool = True) -> dict:
    """Convert patches/ + poses into an HBA export layout (pcd/ + pose.jsonl + stamps.txt)."""
    package = Path(package)
    export_dir = Path(export_dir)
    patches = package / 'patches'
    if not patches.is_dir():
        raise PackageError(f'{package}: patches/ directory missing')
    poses, source = load_package_poses(package)
    pcd_dir = export_dir / 'pcd'
    pcd_dir.mkdir(parents=True, exist_ok=True)
    for stale in pcd_dir.glob('*.pcd'):
        stale.unlink()
    linked = copied = 0
    with open(export_dir / 'pose.jsonl', 'w', encoding='utf-8') as fp, \
            open(export_dir / 'stamps.txt', 'w', encoding='utf-8') as fs:
        for index, (name, stamp, values) in enumerate(poses):
            source_patch = patches / name
            if not source_patch.is_file():
                raise PackageError(f'missing patch {source_patch}')
            target = pcd_dir / f'{index:06d}.pcd'
            if link:
                try:
                    os.link(source_patch, target)
                    linked += 1
                except OSError:
                    shutil.copyfile(source_patch, target)
                    copied += 1
            else:
                shutil.copyfile(source_patch, target)
                copied += 1
            tx, ty, tz, qw, qx, qy, qz = values
            fp.write(json.dumps({'idx': index, 'tx': tx, 'ty': ty, 'tz': tz,
                                 'qw': qw, 'qx': qx, 'qy': qy, 'qz': qz}) + '\n')
            fs.write(f'{(stamp if stamp is not None else float(index)):.9f}\n')
    return {'patches': len(poses), 'pose_source': source, 'linked': linked, 'copied': copied}
