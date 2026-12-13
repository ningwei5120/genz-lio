#!/usr/bin/env python3
"""雷达遮挡屏蔽（纯函数部分）：判定点云中落在「方位/俯仰/距离」窗口内的点。

坐标约定（与 MID360 点云一致，传感器坐标系）：
  azimuth   = atan2(y, x)                单位：度，范围 [-180, 180]
  elevation = atan2(z, hypot(x, y))      单位：度，范围 [-90, 90]
  range     = sqrt(x²+y²+z²)             单位：米

屏蔽窗口内的点会被剔除（送往前端/LIO 的点云随之减少），不改动回放/录制数据。
本模块只依赖 numpy，可在无 ROS 环境下单测。
"""
from __future__ import annotations

import math

import numpy as np

WINDOW_FIELDS = ('az_min', 'az_max', 'el_min', 'el_max', 'r_min', 'r_max')

# sensor_msgs/PointField datatype -> numpy dtype（x/y/z 用于几何计算，其余字段原样保留）
DTYPES = {
    1: np.int8,
    2: np.uint8,
    3: np.int16,
    4: np.uint16,
    5: np.int32,
    6: np.uint32,
    7: np.float32,
    8: np.float64,
}


class MaskError(ValueError):
    """屏蔽参数非法。"""


def parse_mask(text: str) -> tuple[float, float, float, float, float, float]:
    """解析 "az_min,az_max,el_min,el_max,r_min,r_max"（度/度/米）。"""
    parts = [p.strip() for p in str(text).split(',') if p.strip()]
    if len(parts) != 6:
        raise MaskError(f'屏蔽窗口需要 6 个数值（az_min,az_max,el_min,el_max,r_min,r_max），'
                        f'实际收到 {len(parts)} 个')
    try:
        values = tuple(float(p) for p in parts)
    except ValueError as exc:
        raise MaskError(f'屏蔽窗口含非数值: {exc}') from exc
    if not all(math.isfinite(v) for v in values):
        raise MaskError('屏蔽窗口含 NaN/Inf')
    az_min, az_max, el_min, el_max, r_min, r_max = values
    if not (-180.0 <= az_min < az_max <= 180.0):
        raise MaskError(f'方位角窗口非法: [{az_min}, {az_max}]（要求 -180 ≤ min < max ≤ 180）')
    if not (-90.0 <= el_min < el_max <= 90.0):
        raise MaskError(f'俯仰角窗口非法: [{el_min}, {el_max}]（要求 -90 ≤ min < max ≤ 90）')
    if not (0.0 <= r_min < r_max):
        raise MaskError(f'距离窗口非法: [{r_min}, {r_max}]（要求 0 ≤ min < max）')
    return values


def window_mask(xyz: np.ndarray, window) -> np.ndarray:
    """返回布尔数组：True 表示点落在屏蔽窗口内（应被剔除）。"""
    xyz = np.asarray(xyz, dtype=np.float64)
    if xyz.ndim != 2 or xyz.shape[1] != 3:
        raise MaskError(f'xyz 形状应为 (N,3)，实际 {xyz.shape}')
    az_min, az_max, el_min, el_max, r_min, r_max = window
    x = xyz[:, 0]
    y = xyz[:, 1]
    z = xyz[:, 2]
    r = np.sqrt(x * x + y * y + z * z)
    az = np.degrees(np.arctan2(y, x))
    el = np.degrees(np.arctan2(z, np.hypot(x, y)))
    return ((az >= az_min) & (az <= az_max)
            & (el >= el_min) & (el <= el_max)
            & (r >= r_min) & (r <= r_max))


def filter_cloud(msg, window):
    """剔除点云中落在窗口内的点；字段布局（point_step/fields/header）保持不变。

    返回 (新的 PointCloud2, 保留点数, 剔���点数)。msg 只需具备 fields/data/width/
    height/point_step/is_dense，便于无 ROS 环境下用鸭子类型对象单测。
    """
    names = [f.name for f in msg.fields]
    for axis in ('x', 'y', 'z'):
        if axis not in names:
            raise MaskError(f'点云缺少字段 {axis!r}（fields={names}）')
    formats = []
    for f in msg.fields:
        if f.datatype not in DTYPES:
            raise MaskError(f'字段 {f.name} 的 datatype={f.datatype} 不支持')
        formats.append(DTYPES[f.datatype])
    try:
        dtype = np.dtype({'names': names, 'formats': formats,
                          'offsets': [f.offset for f in msg.fields],
                          'itemsize': msg.point_step})
    except ValueError as exc:
        raise MaskError(f'点云字段布局无法解释: {exc}') from exc
    count = int(msg.width) * int(msg.height)
    try:
        rows = np.frombuffer(bytes(msg.data), dtype=dtype, count=count)
    except ValueError as exc:
        raise MaskError(f'点云数据长度与布局不符: {exc}') from exc
    xyz = np.empty((count, 3), dtype=np.float64)
    for i, axis in enumerate('xyz'):
        xyz[:, i] = rows[axis]
    drop = window_mask(xyz, window)
    kept = rows[~drop]
    import copy
    out = copy.copy(msg)
    out.data = kept.tobytes()
    out.width = int(kept.size)
    out.height = 1
    out.row_step = msg.point_step * out.width
    out.is_dense = bool(msg.is_dense)
    return out, int(kept.size), int(drop.sum())
