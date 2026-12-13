"""单元测试：ks 选择器（A4 固化策略）的确定性与边界行为。"""
from __future__ import annotations

import hashlib
import json
from pathlib import Path

import pytest

from conftest import make_export
from export_contract import ContractError
from keyframe_select import materialize, select_indices, select_keyframes


def test_time_threshold_matches_stride_at_10hz():
    stamps = [0.0 + 0.1 * i for i in range(101)]
    assert select_indices(stamps, time_threshold=0.5) == select_indices(stamps, stride=5)
    assert select_indices(stamps, time_threshold=0.5) == list(range(0, 101, 5))


def test_empty_input_rejected():
    with pytest.raises(ContractError):
        select_indices([])


def test_single_frame_always_selected():
    assert select_indices([123.456]) == [0]


def test_bad_parameters_rejected():
    stamps = [0.0, 0.1, 0.2]
    with pytest.raises(ContractError):
        select_indices(stamps, stride=0)
    with pytest.raises(ContractError):
        select_indices(stamps, time_threshold=0.0)


def test_irregular_cadence_follows_time_threshold():
    # 非 10 Hz：0.1 / 0.6 / 1.2 / 1.7 s —— 每个间隔 >= 0.5 s 都入选
    stamps = [0.0, 0.1, 0.7, 1.3, 1.8]
    assert select_indices(stamps, time_threshold=0.5) == [0, 2, 3, 4]


def _digest_selection(export: Path, ks: Path) -> str:
    stats = select_keyframes(export, ks, overwrite=True)
    payload = (ks / 'pose.jsonl').read_bytes() + (ks / 'stamps.txt').read_bytes()
    return stats['indices_sha256'] + ':' + hashlib.sha256(payload).hexdigest()


def test_determinism_two_runs_identical(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=23)
    first = _digest_selection(export, tmp_path / 'ks_a')
    second = _digest_selection(export, tmp_path / 'ks_b')
    assert first == second


def test_materialize_layout_contract(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=11)
    ks = tmp_path / 'ks'
    stats = select_keyframes(export, ks)
    assert stats['keyframes'] == 3  # 0.5 s 阈值 @10 Hz -> 0,5,10
    poses = [json.loads(line) for line in (ks / 'pose.jsonl').read_text().splitlines()]
    assert [p['idx'] for p in poses] == [0, 5, 10]
    assert sorted(p.name for p in (ks / 'pcd').glob('*.pcd')) == ['000000.pcd', '000001.pcd', '000002.pcd']
    assert len((ks / 'stamps.txt').read_text().splitlines()) == 3


def test_existing_ks_requires_overwrite(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=11)
    ks = tmp_path / 'ks'
    select_keyframes(export, ks)
    with pytest.raises(ContractError):
        select_keyframes(export, ks)
    select_keyframes(export, ks, overwrite=True)


def test_materialize_rejects_broken_export(tmp_path: Path):
    export = make_export(tmp_path / 'export', frames=11)
    with open(export / 'pose.jsonl', 'w') as fp:  # 行数等式破坏
        fp.write('{"idx":0,"tx":0,"ty":0,"tz":0,"qw":1,"qx":0,"qy":0,"qz":0}\n')
    with pytest.raises(ContractError):
        materialize(export, tmp_path / 'ks', [0])
