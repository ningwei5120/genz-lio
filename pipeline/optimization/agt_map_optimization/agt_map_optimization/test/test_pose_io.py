"""Unit tests for pose parsing and HBA export layout (no ROS required)."""
import json
from pathlib import Path

import pytest

from agt_map_optimization.pose_io import (
    PackageError, build_hba_export, load_package_poses, parse_pose_lines,
)


def _write(path: Path, text: str) -> Path:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(text, encoding='utf-8')
    return path


def test_parse_plain_pose_line(tmp_path):
    path = _write(tmp_path / 'poses.txt', '12.pcd 1 2 3 0.5 0.5 0.5 0.5\n')
    poses = parse_pose_lines(path, timed=False)
    assert poses == [('12.pcd', None, (1.0, 2.0, 3.0, 0.5, 0.5, 0.5, 0.5))]


def test_parse_timed_pose_line(tmp_path):
    path = _write(tmp_path / 'poses_timed.txt', '0.pcd 1791624274.047 1 2 3 1 0 0 0\n')
    poses = parse_pose_lines(path, timed=True)
    assert poses[0][0] == '0.pcd'
    assert poses[0][1] == pytest.approx(1791624274.047)
    assert poses[0][2] == (1.0, 2.0, 3.0, 1.0, 0.0, 0.0, 0.0)


def test_parse_rejects_bad_token_count(tmp_path):
    path = _write(tmp_path / 'poses.txt', '0.pcd 1 2 3 1 0 0\n')
    with pytest.raises(PackageError):
        parse_pose_lines(path, timed=False)


def test_build_export_layout(tmp_path):
    package = tmp_path / 'pkg'
    _write(package / 'patches' / '0.pcd', 'x')
    _write(package / 'patches' / '1.pcd', 'y')
    _write(package / 'poses_timed.txt',
           '0.pcd 10.5 1 2 3 1 0 0 0\n1.pcd 11.5 4 5 6 1 0 0 0\n')
    summary = build_hba_export(package, tmp_path / 'export')
    assert summary['patches'] == 2
    assert summary['pose_source'] == 'poses_timed.txt'
    pcd = sorted((tmp_path / 'export' / 'pcd').glob('*.pcd'))
    assert [p.name for p in pcd] == ['000000.pcd', '000001.pcd']
    records = [json.loads(line) for line in
               (tmp_path / 'export' / 'pose.jsonl').read_text().splitlines()]
    assert records[1]['idx'] == 1 and records[1]['tx'] == 4.0
    stamps = (tmp_path / 'export' / 'stamps.txt').read_text().split()
    assert stamps == ['10.500000000', '11.500000000']


def test_load_package_prefers_timed(tmp_path):
    package = tmp_path / 'pkg'
    _write(package / 'poses.txt', '0.pcd 1 1 1 1 0 0 0\n')
    _write(package / 'poses_timed.txt', '0.pcd 5.0 2 2 2 1 0 0 0\n')
    poses, source = load_package_poses(package)
    assert source == 'poses_timed.txt' and poses[0][2][0] == 2.0
