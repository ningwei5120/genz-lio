#!/usr/bin/env python3
"""全帧聚合 map.pcd（export_map）契约测试（纯 numpy，无 ROS 依赖）。"""

import json
import sys
from pathlib import Path

import numpy as np
import pytest

PROJECT_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_DIR / 'pipeline' / 'mapping'))
sys.path.insert(0, str(PROJECT_DIR / 'contracts'))


def write_pcd(path: Path, xyz, intensity=None) -> None:
    xyz = np.asarray(xyz, dtype=np.float64)
    n = len(xyz)
    header = (f'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n'
              f'COUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n'
              f'POINTS {n}\nDATA ascii\n')
    if intensity is None:
        intensity = np.zeros(n)
    rows = '\n'.join(f'{x:.6f} {y:.6f} {z:.6f} {i:.6f}'
                     for (x, y, z), i in zip(xyz, intensity))
    path.write_text(header + rows + '\n', encoding='utf-8')


def make_export(root: Path, frames=3) -> Path:
    root.mkdir(parents=True, exist_ok=True)
    (root / 'frames').mkdir(exist_ok=True)
    lines = []
    for i in range(frames):
        write_pcd(root / 'frames' / f'{i:06d}.pcd',
                  [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]])
        lines.append(json.dumps({'idx': i, 'tx': 0.01 * i, 'ty': 0.0, 'tz': 0.0,
                                 'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0}))
    (root / 'pose.jsonl').write_text('\n'.join(lines) + '\n', encoding='utf-8')
    return root


def test_aggregate_transforms_by_pose(tmp_path):
    import export_map
    root = make_export(tmp_path / 'export')
    calls = []
    stats = export_map.build_map(root / 'frames', root / 'pose.jsonl', root / 'map.pcd',
                                 progress=calls.append, progress_every=1)
    assert stats['frames'] == 3
    assert stats['points'] == 12
    assert calls and calls[-1]['done'] == 3
    xyz, intensity = export_map.read_pcd(root / 'map.pcd')
    assert len(xyz) == 12
    # 第一帧首点 x=0；第二帧首点 x=0.01；第三帧首点 x=0.02
    assert abs(xyz[0, 0] - 0.0) < 1e-6
    assert abs(xyz[4, 0] - 0.01) < 1e-6
    assert abs(xyz[8, 0] - 0.02) < 1e-6


def test_aggregate_rotation_applied(tmp_path):
    import export_map
    root = make_export(tmp_path / 'export', frames=1)
    pose = {'idx': 0, 'tx': 0.0, 'ty': 0.0, 'tz': 0.0,
            'qw': np.cos(np.pi / 4), 'qx': 0.0, 'qy': 0.0, 'qz': np.sin(np.pi / 4)}
    (root / 'pose.jsonl').write_text(json.dumps(pose) + '\n', encoding='utf-8')
    export_map.build_map(root / 'frames', root / 'pose.jsonl', root / 'map.pcd')
    xyz, _ = export_map.read_pcd(root / 'map.pcd')
    # 绕 z 轴 +90°：点 (1,0,0) 变为 (0,1,0)
    assert abs(xyz[1, 0] - 0.0) < 1e-6
    assert abs(xyz[1, 1] - 1.0) < 1e-6


def test_aggregate_voxel_downsample(tmp_path):
    import export_map
    root = make_export(tmp_path / 'export', frames=3)
    stats = export_map.build_map(root / 'frames', root / 'pose.jsonl', root / 'map.pcd',
                                 voxel=10.0)
    assert stats['points'] == 1
    xyz, _ = export_map.read_pcd(root / 'map.pcd')
    assert len(xyz) == 1


def test_aggregate_row_count_mismatch_raises(tmp_path):
    import export_map
    root = make_export(tmp_path / 'export', frames=2)
    (root / 'pose.jsonl').write_text(
        (root / 'pose.jsonl').read_text().splitlines()[0] + '\n', encoding='utf-8')
    with pytest.raises(export_map.MapError, match='行数不等'):
        export_map.build_map(root / 'frames', root / 'pose.jsonl', root / 'map.pcd')


def test_aggregate_empty_frames_raises(tmp_path):
    import export_map
    (tmp_path / 'frames').mkdir()
    (tmp_path / 'pose.jsonl').write_text('', encoding='utf-8')
    with pytest.raises(export_map.MapError, match='无'):
        export_map.build_map(tmp_path / 'frames', tmp_path / 'pose.jsonl',
                             tmp_path / 'map.pcd')
