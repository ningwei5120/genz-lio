"""E2E：外置盘基线数据上的契约/A4 回归（盘未挂载时 skip -> 报告中记 BLOCKED）。"""
from __future__ import annotations

import json
from pathlib import Path

import pytest

from export_contract import load_pose_jsonl, load_stamps, validate_export
from keyframe_select import select_indices

DRIVE = Path('/media/hong/My Passport/data/2')
BASELINE = DRIVE / 'export_genz'

pytestmark = pytest.mark.skipif(not BASELINE.is_dir(),
                                reason='DRIVE_NOT_MOUNTED -> 8.3/8.4 E2E BLOCKED')


def test_baseline_export_contract():
    summary = validate_export(BASELINE)
    assert abs(summary['frames'] - 12945) / 12945 <= 0.02
    assert abs(summary['median_dt_s'] - 0.1) < 0.01
    assert abs(summary['frequency_hz'] - 10.0) <= 1.0


def test_a4_selection_reproduces_baseline_ks():
    """A4 确定性：0.5 s 时间阈值从全帧 stamps 复现基线 ks 的 idx 序列。"""
    stamps = load_stamps(BASELINE / 'stamps.txt')
    baseline_idx = [record['idx'] for record in
                    load_pose_jsonl(BASELINE / 'ks' / 'pose.jsonl')]
    selected = select_indices(stamps, time_threshold=0.5)
    assert abs(len(selected) - 2589) / 2589 <= 0.02
    assert selected == baseline_idx, 'ks 选择结果与基线逐帧不一致（策略参数需复核）'
