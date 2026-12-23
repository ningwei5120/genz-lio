#!/usr/bin/env python3
"""全帧点云聚合：frames/*.pcd + pose.jsonl → <output>/map.pcd（总量点云）。

- 位姿语义：pose.jsonl 的 tx/ty/tz/qw/qx/qy/qz 是 **LiDAR 在里程计系
  （camera_init）** 中的位姿；frames/*.pcd 的点在 LiDAR 系。聚合时逐点做
  T_odom_lidar：p_odom = R(q) * p_lidar + t。
- 输出 `<output>/map.pcd`（binary，FIELD x y z intensity），与
  optimization 的 global_map_odom_raw.pcd 同坐标系（camera_init）。
- 大图用流式两遍：先仅读 PCD 头求总点数，再逐帧变换写出，内存 ≈ 单帧。

纯 Python + numpy，无 ROS 依赖。
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

import numpy as np

PCD_DTYPES = {
    ('F', 4): '<f4', ('F', 8): '<f8',
    ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4', ('U', 8): 'u8',
    ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4', ('I', 8): 'i8',
}


class MapError(ValueError):
    """聚合失败（头损坏、行数不等、坐标非有限等）。"""


def _read_header(fp) -> dict[str, list[str]]:
    header: dict[str, list[str]] = {}
    for _ in range(64):
        raw = fp.readline()
        if not raw:
            raise MapError('PCD 头不完整')
        parts = raw.decode('ascii', 'replace').strip().split()
        if not parts or parts[0].startswith('#'):
            continue
        header[parts[0].upper()] = parts[1:]
        if parts[0].upper() == 'DATA':
            break
    else:
        raise MapError('PCD 头超过 64 行仍未找到 DATA')
    for key in ('FIELDS', 'SIZE', 'TYPE'):
        if key not in header:
            raise MapError(f'PCD 头缺少 {key}')
    return header


def pcd_point_count(path: str | Path) -> int:
    """只读 PCD 头，返回点数（用于两遍聚合的总数）。"""
    path = Path(path)
    with open(path, 'rb') as fp:
        header = _read_header(fp)
    if 'POINTS' in header:
        return int(header['POINTS'][0])
    if 'WIDTH' in header and 'HEIGHT' in header:
        return int(header['WIDTH'][0]) * int(header['HEIGHT'][0])
    raise MapError(f'{path}: PCD 头缺少 POINTS/WIDTH')


def read_pcd(path: str | Path) -> tuple[np.ndarray, np.ndarray]:
    """读 PCD（ascii/binary），返回 (xyz float64[N,3], intensity float32[N])。"""
    path = Path(path)
    with open(path, 'rb') as fp:
        header = _read_header(fp)
        fields = header['FIELDS']
        sizes = [int(v) for v in header['SIZE']]
        types = [v.upper() for v in header['TYPE']]
        counts = [int(v) for v in header['COUNT']] if 'COUNT' in header else [1] * len(fields)
        if 'POINTS' in header:
            n = int(header['POINTS'][0])
        else:
            n = int(header['WIDTH'][0]) * int(header['HEIGHT'][0])
        data_type = (header.get('DATA') or [''])[0].lower()
        dtype_list = []
        for name, size, typ, cnt in zip(fields, sizes, types, counts):
            try:
                base = np.dtype(PCD_DTYPES[(typ, size)])
            except KeyError as exc:
                raise MapError(f'{path}: 不支持的字段类型 {typ}/{size}') from exc
            dtype_list.append((name, base)) if cnt == 1 else dtype_list.append(
                (name, base, (cnt,)))
        dt = np.dtype(dtype_list)
        if data_type == 'ascii':
            raw = np.atleast_1d(np.loadtxt(fp, dtype=dt, max_rows=n))
        elif data_type == 'binary':
            raw = np.frombuffer(fp.read(dt.itemsize * n), dtype=dt)
            if len(raw) != n:
                raise MapError(f'{path}: binary 数据长度不足（{len(raw)}/{n}）')
        else:
            raise MapError(f'{path}: 仅支持 ascii/binary PCD，实际 {data_type!r}')
    try:
        xyz = np.stack([raw['x'], raw['y'], raw['z']], axis=1).astype(np.float64)
    except (KeyError, ValueError) as exc:
        raise MapError(f'{path}: PCD 缺少 x/y/z 字段') from exc
    names = raw.dtype.names or ()
    intensity = raw['intensity'].astype(np.float32) if 'intensity' in names \
        else np.zeros(len(raw), dtype=np.float32)
    ok = np.isfinite(xyz).all(axis=1) & np.isfinite(intensity)
    return xyz[ok], intensity[ok]


def write_pcd_binary(path: str | Path, xyz: np.ndarray, intensity: np.ndarray) -> None:
    """写 binary PCD（x y z intensity，float32）。"""
    path = Path(path)
    n = len(xyz)
    header = (
        '# .PCD v0.7 - Point Cloud Data file format\n'
        'VERSION 0.7\n'
        'FIELDS x y z intensity\n'
        'SIZE 4 4 4 4\n'
        'TYPE F F F F\n'
        'COUNT 1 1 1 1\n'
        f'WIDTH {n}\nHEIGHT 1\n'
        'VIEWPOINT 0 0 0 1 0 0 0\n'
        f'POINTS {n}\nDATA binary\n'
    )
    arr = np.empty(n, dtype=[('x', '<f4'), ('y', '<f4'), ('z', '<f4'), ('intensity', '<f4')])
    arr['x'] = xyz[:, 0]
    arr['y'] = xyz[:, 1]
    arr['z'] = xyz[:, 2]
    arr['intensity'] = intensity
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, 'wb') as fp:
        fp.write(header.encode('ascii'))
        fp.write(arr.tobytes())


def quaternion_to_matrix(qw: float, qx: float, qy: float, qz: float) -> np.ndarray:
    """单位四元数 → 3x3 旋转矩阵（float64）。"""
    w, x, y, z = (float(qw), float(qx), float(qy), float(qz))
    norm = np.sqrt(w * w + x * x + y * y + z * z)
    if not np.isfinite(norm) or norm <= 0.0:
        raise MapError(f'非法四元数 ({qw},{qx},{qy},{qz})')
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


def load_poses(path: str | Path) -> list[dict]:
    """逐行读取 pose.jsonl（字段与有限性由 export_contract 校验）。"""
    path = Path(path)
    poses: list[dict] = []
    with open(path, encoding='utf-8') as fp:
        for lineno, line in enumerate(fp, 1):
            line = line.strip()
            if not line:
                raise MapError(f'{path}:{lineno}: 空行')
            record = json.loads(line)
            poses.append(record)
    return poses


def _voxel_key(xyz: np.ndarray, voxel: float) -> np.ndarray:
    return np.floor(xyz / voxel).astype(np.int64)


def build_map(frames_dir: str | Path, pose_jsonl: str | Path, out_path: str | Path,
              *, voxel: float = 0.0, progress=None, progress_every: int = 500) -> dict:
    """聚合所有 frames/*.pcd 到 map.pcd（world/odom 系，camera_init）。

    voxel <= 0：输出全量点；voxel > 0：按边长（米）做体素均值降采样。
    progress：可选回调，每处理 progress_every 帧调用一次（便于 UI 显示进度）。
    """
    frames_dir = Path(frames_dir)
    out_path = Path(out_path)
    frames = sorted(frames_dir.glob('*.pcd'))
    if not frames:
        raise MapError(f'{frames_dir}: 无 *.pcd 帧')
    poses = load_poses(pose_jsonl)
    if len(frames) != len(poses):
        raise MapError(f'行数不等：frames={len(frames)} pose={len(poses)}')

    def tick(done: int, total: int, points: int):
        if progress is not None and (done == total or done % max(1, progress_every) == 0):
            progress({'done': done, 'total': total, 'points': points})

    total_frames = len(frames)
    if voxel and voxel > 0:
        buckets: dict[tuple[int, int, int], list[float]] = {}
        for slot, (frame, pose) in enumerate(zip(frames, poses), 1):
            xyz, intensity = read_pcd(frame)
            rotation = quaternion_to_matrix(pose['qw'], pose['qx'], pose['qy'], pose['qz'])
            xyz = xyz @ rotation.T + np.array(
                [pose['tx'], pose['ty'], pose['tz']], dtype=np.float64)
            keys = _voxel_key(xyz, voxel)
            for key, point, value in zip(map(tuple, keys), xyz, intensity):
                bucket = buckets.get(key)
                if bucket is None:
                    buckets[key] = [point[0], point[1], point[2], float(value), 1.0]
                else:
                    bucket[0] += point[0]
                    bucket[1] += point[1]
                    bucket[2] += point[2]
                    bucket[3] += float(value)
                    bucket[4] += 1.0
            tick(slot, total_frames, len(buckets))
        if buckets:
            means = np.array([[v[0] / v[4], v[1] / v[4], v[2] / v[4], v[3] / v[4]]
                              for v in buckets.values()], dtype=np.float64)
        else:
            means = np.zeros((0, 4), dtype=np.float64)
        write_pcd_binary(out_path, means[:, :3], means[:, 3].astype(np.float32))
        points = len(means)
    else:
        counts = [pcd_point_count(frame) for frame in frames]
        total = int(sum(counts))
        if total <= 0:
            raise MapError('所有帧点数为 0，拒绝生成空 map.pcd')
        out_path.parent.mkdir(parents=True, exist_ok=True)
        header = (
            '# .PCD v0.7 - Point Cloud Data file format\n'
            'VERSION 0.7\n'
            'FIELDS x y z intensity\n'
            'SIZE 4 4 4 4\n'
            'TYPE F F F F\n'
            'COUNT 1 1 1 1\n'
            f'WIDTH {total}\nHEIGHT 1\n'
            'VIEWPOINT 0 0 0 1 0 0 0\n'
            f'POINTS {total}\nDATA binary\n'
        )
        points = 0
        with open(out_path, 'wb') as fp:
            fp.write(header.encode('ascii'))
            for slot, (frame, pose) in enumerate(zip(frames, poses), 1):
                xyz, intensity = read_pcd(frame)
                rotation = quaternion_to_matrix(pose['qw'], pose['qx'],
                                                pose['qy'], pose['qz'])
                xyz = xyz @ rotation.T + np.array(
                    [pose['tx'], pose['ty'], pose['tz']], dtype=np.float64)
                arr = np.empty(len(xyz), dtype=[('x', '<f4'), ('y', '<f4'),
                                                ('z', '<f4'), ('intensity', '<f4')])
                arr['x'] = xyz[:, 0]
                arr['y'] = xyz[:, 1]
                arr['z'] = xyz[:, 2]
                arr['intensity'] = intensity
                fp.write(arr.tobytes())
                points += len(arr)
                tick(slot, total_frames, points)
    return {'map_file': str(out_path.resolve()), 'points': int(points),
            'frames': len(frames), 'voxel': float(voxel or 0.0)}


def main(argv=None) -> int:
    import argparse
    parser = argparse.ArgumentParser(
        description='frames/*.pcd + pose.jsonl → map.pcd（全量点云，camera_init 系）')
    parser.add_argument('export_dir', help='export_genz 目录（含 frames/ 与 pose.jsonl）')
    parser.add_argument('--out', default=None, help='输出 PCD（默认 <export>/map.pcd）')
    parser.add_argument('--voxel', type=float, default=0.0,
                        help='体素边长 [m]（0=全量，不做降采样）')
    args = parser.parse_args(argv)
    export_dir = Path(args.export_dir)
    out = Path(args.out) if args.out else export_dir / 'map.pcd'
    try:
        stats = build_map(export_dir / 'frames', export_dir / 'pose.jsonl', out,
                          voxel=args.voxel)
    except MapError as exc:
        print(f'[export_map] FAILED: {exc}', file=sys.stderr)
        return 2
    print(json.dumps(stats, ensure_ascii=False, indent=2))
    return 0


if __name__ == '__main__':
    sys.exit(main())
