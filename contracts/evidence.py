#!/usr/bin/env python3
"""证据包工具：manifest 与 checksums（自校验 + 篡改检测）。

与 mapmake 重构规格第 4.3 节证据包布局兼容：每个证据包（bundle）根下
`manifest.yaml` + `checksums.sha256`；checksums 覆盖包内全部常规文件
（不含 checksums.sha256 自身），用于离线自校验与篡改检测。

纯 Python（仅标准库；读 manifest 用 PyYAML 若可用）。
"""
from __future__ import annotations

import argparse
import hashlib
import json
import sys
from datetime import datetime, timezone
from pathlib import Path

CHECKSUMS_NAME = 'checksums.sha256'


def sha256_file(path: Path) -> str:
    digest = hashlib.sha256()
    with open(path, 'rb') as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b''):
            digest.update(chunk)
    return digest.hexdigest()


def write_checksums(root, *, exclude_dirs=(), follow_symlinks: bool = False) -> dict:
    """为 root 下全部常规文件写 checksums.sha256，返回 {相对路径: sha256}。"""
    root = Path(root)
    excluded = {Path(item) for item in exclude_dirs}
    checksums: dict[str, str] = {}
    for path in sorted(root.rglob('*')):
        if path.name == CHECKSUMS_NAME or not path.is_file():
            continue
        relative = path.relative_to(root)
        if any(part in excluded for part in relative.parts):
            continue
        if path.is_symlink() and not follow_symlinks:
            continue
        checksums[relative.as_posix()] = sha256_file(path)
    (root / CHECKSUMS_NAME).write_text(
        ''.join(f'{digest}  {name}\n' for name, digest in checksums.items()), encoding='utf-8')
    return checksums


def verify_checksums(root) -> tuple[bool, list[str]]:
    """校验 root 的 checksums.sha256；返回 (全部通过?, 问题清单)。"""
    root = Path(root)
    listing = root / CHECKSUMS_NAME
    if not listing.is_file():
        return False, [f'{listing}: 不存在']
    problems: list[str] = []
    recorded: set[str] = set()
    for lineno, line in enumerate(listing.read_text(encoding='utf-8').splitlines(), 1):
        if not line.strip():
            continue
        parts = line.split(None, 1)
        if len(parts) != 2:
            problems.append(f'{CHECKSUMS_NAME}:{lineno}: 格式非法: {line!r}')
            continue
        digest, name = parts[0], parts[1].strip()
        recorded.add(name)
        target = root / name
        if not target.is_file():
            problems.append(f'缺失: {name}')
            continue
        actual = sha256_file(target)
        if actual != digest:
            problems.append(f'篡改/损坏: {name}（记录 {digest[:12]}…，实际 {actual[:12]}…）')
    for path in sorted(root.rglob('*')):
        if path.name == CHECKSUMS_NAME or not path.is_file() or path.is_symlink():
            continue
        name = path.relative_to(root).as_posix()
        if name not in recorded:
            problems.append(f'未被清单覆盖的文件: {name}')
    return not problems, problems


def write_manifest(root, payload: dict, *, kind: str = 'agt_genz_evidence') -> Path:
    """在 root 写 manifest.json（JSON 为最大公约数；yaml 字段名保持一致）。"""
    root = Path(root)
    document = {
        'format_version': 1,
        'artifact_kind': kind,
        'created_utc': datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ'),
        **payload,
    }
    target = root / 'manifest.json'
    target.write_text(json.dumps(document, ensure_ascii=False, indent=2) + '\n',
                      encoding='utf-8')
    return target


def seal_bundle(root, payload: dict | None = None, *, kind: str = 'agt_genz_evidence') -> dict:
    """封包：写 manifest（可选）→ 写 checksums → 立即自校验。返回校验摘要。"""
    root = Path(root)
    if payload is not None:
        write_manifest(root, payload, kind=kind)
    checksums = write_checksums(root)
    ok, problems = verify_checksums(root)
    if not ok:
        raise RuntimeError('证据包写入后自校验失败: ' + '; '.join(problems[:5]))
    return {'files': len(checksums), 'manifest': (root / 'manifest.json').is_file()}


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description='证据包 checksums 工具（写入/校验/篡改检测）')
    sub = parser.add_subparsers(dest='command', required=True)
    write = sub.add_parser('write', help='为目录写 checksums.sha256')
    write.add_argument('root')
    verify = sub.add_parser('verify', help='校验目录的 checksums.sha256')
    verify.add_argument('root')
    args = parser.parse_args(argv)
    root = Path(args.root)
    if not root.is_dir():
        print(f'[evidence] FAILED: {root} 不是目录', file=sys.stderr)
        return 2
    if args.command == 'write':
        checksums = write_checksums(root)
        print(f'[evidence] 写入 {len(checksums)} 项校验和 -> {root / CHECKSUMS_NAME}')
        return 0
    ok, problems = verify_checksums(root)
    if ok:
        print(f'[evidence] OK: {root} 自校验通过')
        return 0
    for problem in problems:
        print(f'[evidence] {problem}', file=sys.stderr)
    return 1


if __name__ == '__main__':
    sys.exit(main())
