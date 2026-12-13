"""雷达遮挡屏蔽纯函数测试（无 ROS 环境）。"""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'pipeline' / 'mapping'))

from lidar_mask import MaskError, filter_cloud, parse_mask, window_mask  # noqa: E402

WINDOW = (-40.0, 40.0, -20.0, 20.0, 0.0, 3.0)


def test_parse_mask_ok():
    assert parse_mask('-40, 40, -20, 20, 0, 3') == WINDOW
    assert parse_mask(' -1.5,2,-0.5,0.5,0.1,10 ') == (-1.5, 2.0, -0.5, 0.5, 0.1, 10.0)


@pytest.mark.parametrize('text', [
    '1,2,3',                       # 个数不足
    '1,2,3,4,5',                   # 个数过多
    'a,2,3,4,5,6',                 # 非数值
    'nan,2,3,4,5,6',               # NaN
    '50,10,3,4,5,6',               # 方位 min>max
    '-1,1,30,-30,5,6',             # 俯仰 min>max
    '-1,1,3,4,-1,6',               # 距离负数
    '-1,1,181,182,5,6',            # 超出方位范围
])
def test_parse_mask_invalid(text):
    with pytest.raises(MaskError):
        parse_mask(text)


def test_window_mask_geometry():
    pts = np.array([
        [1.0, 0.0, 0.0],        # 方位 0，距离 1 → 窗口内（剔除）
        [-1.0, 0.0, 0.0],       # 方位 180 → 不在窗口
        [0.0, 1.0, 0.0],        # 方位 90 → 越界
        [0.0, 0.0, 5.0],        # 距离 5 m → 越界
        [0.0, 0.0, 2.0],        # 俯仰 90° → 越界
        [2.0, 1.0, 1.0],        # 方位 atan2(1,2)=26.6°、俯仰 atan2(1,√5)=24° → 俯仰越界
        [1.0, 0.0, 0.5],        # 方位 0、俯仰 26.6° → 俯仰越界
        [0.8, 0.0, 1.0],        # 方位 0、俯仰 51° → 越界
        [1.0, 0.2, 0.1],        # 方位 11.3°、俯仰 5.6°、距离 ~1.03 → 在窗口内
    ])
    mask = window_mask(pts, WINDOW)
    assert mask.tolist() == [True, False, False, False, False, False, False, False, True]


def build_fake_cloud(points):
    """构造带 MID360 典型字段布局的鸭子类型 PointCloud2（32 B/点）。"""
    names = ['x', 'y', 'z', 'intensity', 'tag', 'line', 'offset_time', 'timestamp']
    formats = [np.float32, np.float32, np.float32, np.float32,
               np.uint8, np.uint8, np.uint32, np.float64]
    offsets = [0, 4, 8, 12, 16, 17, 20, 24]
    datatypes = [7, 7, 7, 7, 2, 2, 6, 8]
    dtype = np.dtype({'names': names, 'formats': formats,
                      'offsets': offsets, 'itemsize': 32})
    arr = np.zeros(len(points), dtype=dtype)
    for i, (x, y, z) in enumerate(points):
        arr[i]['x'], arr[i]['y'], arr[i]['z'] = x, y, z
        arr[i]['intensity'] = 10.0 + i
        arr[i]['offset_time'] = 1000 + i
        arr[i]['timestamp'] = 1791624273.0 + i * 0.1
    msg = SimpleNamespace(
        fields=[SimpleNamespace(name=n, offset=o, datatype=d, count=1)
                for n, o, d in zip(names, offsets, datatypes)],
        data=arr.tobytes(),
        width=len(points),
        height=1,
        point_step=32,
        row_step=32 * len(points),
        is_dense=True,
    )
    return msg, arr


def test_filter_cloud_keeps_fields_and_drops_window():
    msg, arr = build_fake_cloud([(1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 5.0)])
    out, kept, dropped = filter_cloud(msg, WINDOW)
    assert kept == 2 and dropped == 1
    assert out.width == 2
    assert out.row_step == 2 * 32
    assert len(out.data) == 2 * 32
    assert out.point_step == msg.point_step
    assert [f.name for f in out.fields] == [f.name for f in msg.fields]
    # 点 A 在窗口内被剔除；保留的应正好是 B、C 且 intensity/offset_time 原样。
    kept_arr = np.frombuffer(out.data, dtype=arr.dtype, count=2)
    assert sorted(float(v) for v in kept_arr['intensity']) == [11.0, 12.0]
    # 原始消息未被就地修改（copy.copy 语义）。
    assert msg.width == 3


def test_filter_cloud_missing_axis():
    msg, _ = build_fake_cloud([(1.0, 0.0, 0.0)])
    msg.fields = [f for f in msg.fields if f.name != 'z']
    with pytest.raises(MaskError):
        filter_cloud(msg, WINDOW)
