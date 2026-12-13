#!/usr/bin/env python3
"""雷达遮挡屏蔽节点（rclpy）：订阅原始点云，剔除方位/俯仰/距离窗口内的点后
以 --out-topic 重新发布；GenZ-LIO 改订该话题。

只过滤送往前端/建图的点云，不改动回放与录制数据（录制仍使用原始话题）。
"""
from __future__ import annotations

import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from lidar_mask import MaskError, filter_cloud, parse_mask  # noqa: E402


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog='lidar_mask_node.py',
        description='MID360 点云遮挡屏蔽：剔除窗口内点后重新发布（不改动回放/录制数据）')
    parser.add_argument('--in-topic', required=True, help='原始点云话题（PointCloud2）')
    parser.add_argument('--out-topic', required=True, help='屏蔽后点云话题')
    parser.add_argument('--mask', required=True,
                        help='az_min,az_max,el_min,el_max,r_min,r_max（度/米）')
    parser.add_argument('--log-every', type=int, default=300,
                        help='每 N 帧打印一行汇总（0=不打印）')
    args = parser.parse_args(argv)
    try:
        window = parse_mask(args.mask)
    except MaskError as exc:
        print(f'[lidar_mask] FAILED: {exc}', file=sys.stderr)
        return 2

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)
    from sensor_msgs.msg import PointCloud2

    class MaskNode(Node):
        def __init__(self):
            super().__init__('lidar_mask_node')
            # 订阅端 BEST_EFFORT：与可靠/尽力而为的发布者都兼容（bag play 记录为可靠）。
            sub_qos = QoSProfile(depth=200,
                                 reliability=ReliabilityPolicy.BEST_EFFORT,
                                 history=HistoryPolicy.KEEP_LAST)
            # 发布端可靠：GenZ 配置 qos_reliability=reliable（qos_depth=1000）可直接匹配。
            pub_qos = QoSProfile(depth=1000,
                                 reliability=ReliabilityPolicy.RELIABLE,
                                 history=HistoryPolicy.KEEP_LAST)
            self.pub = self.create_publisher(PointCloud2, args.out_topic, pub_qos)
            self.sub = self.create_subscription(
                PointCloud2, args.in_topic, self._on_cloud, sub_qos)
            self.frames = 0
            self.dropped = 0
            self.get_logger().info(
                f'masking [{args.in_topic}] -> [{args.out_topic}] window={window}')

        def _on_cloud(self, msg):
            try:
                out, kept, dropped = filter_cloud(msg, window)
            except MaskError as exc:
                self.get_logger().error(f'filter failed: {exc}')
                return
            self.pub.publish(out)
            self.frames += 1
            self.dropped += dropped
            if args.log_every and self.frames % args.log_every == 0:
                print(f'[lidar_mask] frames={self.frames} last_kept={kept} '
                      f'last_dropped={dropped} total_dropped={self.dropped}',
                      flush=True)

    rclpy.init(args=[])
    node = MaskNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, Exception):  # noqa: BLE001 - 信号触发上下文关闭
        pass
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass
    print(f'[lidar_mask] 退出: frames={node.frames} total_dropped={node.dropped}',
          flush=True)
    return 0


if __name__ == '__main__':
    sys.exit(main())
