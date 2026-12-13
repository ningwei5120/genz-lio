"""契约测试：export_genz 布局校验器（第 5.1 节，行数等式/坏输入拒绝）。"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from conftest import make_export
from export_contract import ContractError, load_pose_jsonl, validate_export


def test_valid_synthetic_export_passes(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=11)
    summary = validate_export(export)
    assert summary['frames'] == 11
    assert abs(summary['median_dt_s'] - 0.1) < 1e-9
    assert abs(summary['frequency_hz'] - 10.0) < 1e-6


def test_frames_pose_mismatch_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=11)
    (export / 'frames' / '000010.pcd').unlink()
    with pytest.raises(ContractError, match='行数等式'):
        validate_export(export)


def test_bad_json_line_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=5)
    with open(export / 'pose.jsonl', 'a') as fp:
        fp.write('{"idx":5,"tx":0, "broken\n')
    with pytest.raises(ContractError, match='坏 JSON'):
        load_pose_jsonl(export / 'pose.jsonl')


def test_non_finite_pose_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=5)
    lines = (export / 'pose.jsonl').read_text().splitlines()
    lines[2] = lines[2].replace('"tx": 0.02', '"tx": NaN')
    (export / 'pose.jsonl').write_text('\n'.join(lines) + '\n')
    with pytest.raises(ContractError, match='非有限'):
        validate_export(export)


def test_bad_quaternion_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=5)
    record = json.loads((export / 'pose.jsonl').read_text().splitlines()[3])
    record['qw'] = 2.0
    lines = (export / 'pose.jsonl').read_text().splitlines()
    lines[3] = json.dumps(record)
    (export / 'pose.jsonl').write_text('\n'.join(lines) + '\n')
    with pytest.raises(ContractError, match='四元数'):
        validate_export(export)


def test_duplicate_timestamp_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=5)
    stamps = (export / 'frames_stamps.txt').read_text().splitlines()
    stamps[3] = stamps[2]
    (export / 'frames_stamps.txt').write_text('\n'.join(stamps) + '\n')
    with pytest.raises(ContractError, match='单调'):
        validate_export(export)


def test_frame_gap_in_names_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=5)
    (export / 'frames' / '000000.pcd').rename(export / 'frames' / '000001.pcd')
    (export / 'frames' / '000003.pcd').rename(export / 'frames' / '000000.pcd')
    with pytest.raises(ContractError, match='命名不连续'):
        validate_export(export)


def test_bad_pcd_header_rejected(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=5)
    (export / 'frames' / '000002.pcd').write_bytes(b'NOT A PCD\n')
    with pytest.raises(ContractError):
        validate_export(export)


def test_ks_subset_enforced(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=11, with_ks=True)
    summary = validate_export(export)
    assert summary['ks']['keyframes'] == 3

    # 篡改 ks idx 为逆序 -> 必须拒绝
    ks_pose = export / 'ks' / 'pose.jsonl'
    records = [json.loads(line) for line in ks_pose.read_text().splitlines()]
    records[0]['idx'], records[1]['idx'] = records[1]['idx'], records[0]['idx']
    ks_pose.write_text('\n'.join(json.dumps(r) for r in records) + '\n')
    with pytest.raises(ContractError, match='严格递增子集'):
        validate_export(export)
