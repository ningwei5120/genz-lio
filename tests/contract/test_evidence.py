"""契约测试：证据包 checksums 自校验与篡改检测。"""
from __future__ import annotations

from pathlib import Path

from evidence import seal_bundle, verify_checksums, write_checksums


def _bundle(tmp_path: Path) -> Path:
    root = tmp_path / 'bundle'
    (root / 'logs').mkdir(parents=True)
    (root / 'logs' / 'loops.log').write_text('$ hba loops\nexit=0\n', encoding='utf-8')
    (root / 'eval').mkdir()
    (root / 'eval' / 'metrics.json').write_text('{"mme": -1.6}\n', encoding='utf-8')
    return root


def test_seal_and_verify_roundtrip(tmp_path: Path):
    root = _bundle(tmp_path)
    stats = seal_bundle(root, {'inputs': {'patches': 3}})
    assert stats['files'] == 3  # 2 文件 + manifest.json
    assert (root / 'manifest.json').is_file()
    ok, problems = verify_checksums(root)
    assert ok, problems


def test_tamper_detection(tmp_path: Path):
    root = _bundle(tmp_path)
    seal_bundle(root)
    (root / 'eval' / 'metrics.json').write_text('{"mme": 0}\n', encoding='utf-8')
    ok, problems = verify_checksums(root)
    assert not ok
    assert any('篡改' in item for item in problems)


def test_missing_file_detected(tmp_path: Path):
    root = _bundle(tmp_path)
    seal_bundle(root)
    (root / 'logs' / 'loops.log').unlink()
    ok, problems = verify_checksums(root)
    assert not ok
    assert any('缺失' in item for item in problems)


def test_unlisted_file_detected(tmp_path: Path):
    root = _bundle(tmp_path)
    write_checksums(root)
    (root / 'extra.txt').write_text('sneaky\n', encoding='utf-8')
    ok, problems = verify_checksums(root)
    assert not ok
    assert any('未被清单覆盖' in item for item in problems)
