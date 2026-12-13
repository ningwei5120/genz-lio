"""pytest 共享夹具：项目路径与合成 export_genz 小样本构建器。"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import pytest

PROJECT_DIR = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PROJECT_DIR / 'contracts'))
sys.path.insert(0, str(PROJECT_DIR / 'pipeline' / 'optimization'))
sys.path.insert(0, str(PROJECT_DIR / 'apps' / 'console'))
sys.path.insert(0, str(PROJECT_DIR / 'pipeline'))

PCD_HEADER = (
    '# .PCD v0.7 - Point Cloud Data file format\n'
    'VERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
    'WIDTH 4\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS 4\nDATA ascii\n'
)
PCD_ROWS = '0 0 0 0\n1 0 0 10\n0 1 0 20\n0 0 1 30\n'


def write_pcd(path: Path, rows: str = PCD_ROWS) -> None:
    path.write_text(PCD_HEADER + rows, encoding='utf-8')


def make_export(root: Path, frames: int = 11, *, dt: float = 0.1,
                with_ks: bool = False, ks_stride: int = 5) -> Path:
    """构建最小合法 export_genz 布局（帧数小、位姿缓慢平移）。"""
    (root / 'frames').mkdir(parents=True, exist_ok=True)
    stamps = [1791624273.0 + i * dt for i in range(frames)]
    pose_lines = []
    for i in range(frames):
        pose_lines.append(json.dumps({
            'idx': i, 'tx': 0.01 * i, 'ty': 0.0, 'tz': 0.0,
            'qw': 1.0, 'qx': 0.0, 'qy': 0.0, 'qz': 0.0}))
        write_pcd(root / 'frames' / f'{i:06d}.pcd')
    (root / 'pose.jsonl').write_text('\n'.join(pose_lines) + '\n', encoding='utf-8')
    (root / 'stamps.txt').write_text(''.join(f'{s:.2f}\n' for s in stamps), encoding='utf-8')
    (root / 'frames_stamps.txt').write_text(''.join(f'{s:.2f}\n' for s in stamps),
                                            encoding='utf-8')
    if with_ks:
        from keyframe_select import select_keyframes
        select_keyframes(root, stride=ks_stride)
    return root


@pytest.fixture()
def synthetic_export(tmp_path: Path) -> Path:
    return make_export(tmp_path / 'export', frames=11)
