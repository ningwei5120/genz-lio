#!/usr/bin/env python3
"""静态外参 TF：发布 body → lidar 帧（GenZ-LIO 配置的 T_body_lidar）。

配置里 `mapping.extrinsic_t` / `mapping.extrinsic_r` 描述 LiDAR 在 IMU body 坐标系中
的位姿；RViz 显示原始 LiDAR 话题（frame_id 通常为 livox_frame）需要这条静态 TF。
纯解析/四元数函数不依赖 ROS，可单测；rclpy 只在 main() 内导入。
"""
from __future__ import annotations

import argparse
import math
import sys
from pathlib import Path


def matrix_to_quaternion(r: list[float]) -> tuple[float, float, float, float]:
    """3x3 行主序旋转矩阵 → 四元数 (x, y, z, w)（单位模长）。"""
    if len(r) != 9:
        raise ValueError(f'extrinsic_r 应为 9 个数，实际 {len(r)} 个')
    m00, m01, m02, m10, m11, m12, m20, m21, m22 = (float(v) for v in r)
    trace = m00 + m11 + m22
    if trace > 0.0:
        s = math.sqrt(trace + 1.0) * 2.0
        w = 0.25 * s
        x = (m21 - m12) / s
        y = (m02 - m20) / s
        z = (m10 - m01) / s
    elif m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2.0
        w = (m21 - m12) / s
        x = 0.25 * s
        y = (m01 + m10) / s
        z = (m02 + m20) / s
    elif m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2.0
        w = (m02 - m20) / s
        x = (m01 + m10) / s
        y = 0.25 * s
        z = (m12 + m21) / s
    else:
        s = math.sqrt(1.0 + m22 - m00 - m11) * 2.0
        w = (m10 - m01) / s
        x = (m02 + m20) / s
        y = (m12 + m21) / s
        z = 0.25 * s
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm <= 0.0 or not math.isfinite(norm):
        raise ValueError('extrinsic_r 不是合法旋转矩阵')
    return (x / norm, y / norm, z / norm, w / norm)


def load_extrinsic(config_path: str | Path) -> tuple[tuple[float, float, float],
                                                     tuple[float, float, float, float]]:
    """读取 GenZ-LIO YAML 的 mapping.extrinsic_t / mapping.extrinsic_r。"""
    import yaml
    document = yaml.safe_load(Path(config_path).read_text(encoding='utf-8')) or {}
    mapping = document.get('mapping') or {}
    t = mapping.get('extrinsic_t') or [0.0, 0.0, 0.0]
    r = mapping.get('extrinsic_r') or [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    if len(t) != 3:
        raise ValueError(f'extrinsic_t 应为 3 个数，实际 {len(t)} 个')
    return ((float(t[0]), float(t[1]), float(t[2])), matrix_to_quaternion(r))


def _g(value: float) -> str:
    return f'{value:g}'


def format_xyz(xyz: tuple[float, float, float]) -> str:
    return ','.join(_g(v) for v in xyz)


def format_quat(quat: tuple[float, float, float, float]) -> str:
    return ','.join(_g(v) for v in quat)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        prog='frame_tf.py',
        description='发布 body → lidar 静态外参 TF（GenZ-LIO 配置 extrinsic_t/extrinsic_r）')
    parser.add_argument('--parent', default='body')
    parser.add_argument('--child', default='livox_frame')
    parser.add_argument('--xyz', required=True, help='x,y,z [m]')
    parser.add_argument('--quat', required=True, help='qx,qy,qz,qw')
    return parser


def main(argv=None) -> int:
    args = build_parser().parse_args(argv)
    if '-h' in (argv or sys.argv[1:]) or '--help' in (argv or sys.argv[1:]):
        return 0
    translation = tuple(float(v) for v in args.xyz.split(','))
    quat = tuple(float(v) for v in args.quat.split(','))
    if len(translation) != 3 or len(quat) != 4:
        print('frame_tf.py: --xyz 需 3 个数、--quat 需 4 个数', file=sys.stderr)
        return 2

    import rclpy
    from geometry_msgs.msg import TransformStamped
    from rclpy.node import Node
    from tf2_ros import StaticTransformBroadcaster

    rclpy.init(args=[])
    node = Node('genz_sensor_extrinsic_tf')
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.stamp = node.get_clock().now().to_msg()
    transform.header.frame_id = args.parent
    transform.child_frame_id = args.child
    transform.transform.translation.x = translation[0]
    transform.transform.translation.y = translation[1]
    transform.transform.translation.z = translation[2]
    transform.transform.rotation.x = quat[0]
    transform.transform.rotation.y = quat[1]
    transform.transform.rotation.z = quat[2]
    transform.transform.rotation.w = quat[3]
    broadcaster.sendTransform(transform)
    node.get_logger().info(
        f'static TF {args.parent} -> {args.child} xyz={args.xyz} quat={args.quat}')
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
