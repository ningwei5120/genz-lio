#!/usr/bin/env python3
"""在线建图会话监督节点（rclpy）。

职责（FR-LIVE-02/03/04）：
  * 就绪判定：同时收到雷达与 IMU 数据后向 stdout 打印 "[supervisor] READY"；
  * 结束采集服务：提供 std_srvs/srv/Trigger（默认 /mapping/session/finish）；
  * 停止文件：--stop-file 存在即收尾；
  * 自动结束：--duration > 0 时从 READY 起计时；
  * IMU 停摆：就绪后 --stall-seconds > 0 且 IMU 中断超过该秒数 → 退出码 3。

退出码：0 = 收到结束请求（服务/停止文件/时长）；3 = IMU 停摆（会话失败）。
本节点不写会话状态文件（由 session_cli 统一维护）。
"""
from __future__ import annotations

import argparse
import os
import sys
import time
import traceback


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(
        prog='live_supervisor.py',
        description='在线会话监督：就绪判定/IMU 停摆/结束采集服务/停止文件/自动时长')
    parser.add_argument('--lidar-topic', required=True)
    parser.add_argument('--imu-topic', required=True)
    parser.add_argument('--service', default='/mapping/session/finish',
                        help='结束采集服务名（std_srvs/srv/Trigger）')
    parser.add_argument('--stall-seconds', type=float, default=0.0,
                        help='IMU 停摆超时（秒，0=关闭）')
    parser.add_argument('--duration', type=float, default=0.0,
                        help='自动结束秒数（从就绪起算，0=手动）')
    parser.add_argument('--stop-file', default='',
                        help='停止文件路径（存在即收尾，可为空）')
    args = parser.parse_args(argv)

    import rclpy
    from rclpy.node import Node
    from rclpy.qos import (HistoryPolicy, QoSProfile, ReliabilityPolicy)
    from sensor_msgs.msg import Imu, PointCloud2
    from std_srvs.srv import Trigger

    qos = QoSProfile(depth=100,
                     reliability=ReliabilityPolicy.BEST_EFFORT,
                     history=HistoryPolicy.KEEP_LAST)

    state = {
        'lidar': False, 'imu': False, 'ready': False, 'ready_at': None,
        'finish': None, 'last_imu': None, 'stall': False,
    }

    rclpy.init(args=[])
    node = Node('genz_mapping_session_supervisor')
    node.get_logger().info(
        f'listening on {args.lidar_topic} / {args.imu_topic}; '
        f'service={args.service} stall={args.stall_seconds}s duration={args.duration}s')

    def announce_ready():
        state['ready'] = True
        state['ready_at'] = time.monotonic()
        node.get_logger().info('READY: lidar & imu streams are flowing')
        print('[supervisor] READY', flush=True)

    def on_lidar(_msg):
        if not state['lidar']:
            state['lidar'] = True
            node.get_logger().info('first lidar message received')
            if state['imu'] and not state['ready']:
                announce_ready()

    def on_imu(_msg):
        state['imu'] = True
        state['last_imu'] = time.monotonic()
        if state['ready']:  # 就绪后：刷新停摆计时基线
            return
        node.get_logger().info('first imu message received')
        if state['lidar']:
            announce_ready()

    def on_finish(_request, response):
        state['finish'] = state['finish'] or 'service'
        response.success = True
        response.message = 'finishing'
        return response

    node.create_subscription(PointCloud2, args.lidar_topic, on_lidar, qos)
    node.create_subscription(Imu, args.imu_topic, on_imu, qos)
    node.create_service(Trigger, args.service, on_finish)

    code = 0
    try:
        while True:
            try:
                rclpy.spin_once(node, timeout_sec=0.25)
            except Exception:  # noqa: BLE001 - 上下文关闭（收到 SIGINT/SIGTERM）
                break
            if not rclpy.ok():
                break
            now = time.monotonic()
            if state['ready']:
                if args.duration > 0 and now - state['ready_at'] >= args.duration:
                    state['finish'] = state['finish'] or 'duration'
                if (args.stall_seconds > 0 and state['last_imu'] is not None
                        and now - state['last_imu'] > args.stall_seconds):
                    state['stall'] = True
            if args.stop_file and os.path.exists(args.stop_file):
                state['finish'] = state['finish'] or 'stop_file'
            if state['stall']:
                node.get_logger().error(
                    f'sensor stall: no IMU for > {args.stall_seconds}s')
                print(f'[supervisor] sensor stall: {args.stall_seconds}s 内未收到 IMU',
                      flush=True)
                code = 3
                break
            if state['finish']:
                node.get_logger().info(f'finish requested: {state["finish"]}')
                print(f'[supervisor] finish requested: {state["finish"]}', flush=True)
                # 给服务响应留出发送时间
                deadline = time.monotonic() + 0.5
                while rclpy.ok() and time.monotonic() < deadline:
                    rclpy.spin_once(node, timeout_sec=0.1)
                break
            if not state['ready']:
                continue
    except Exception:  # noqa: BLE001 - 保证 finally 清理
        traceback.print_exc()
        code = 3
    finally:
        node.destroy_node()
        try:
            rclpy.try_shutdown()
        except Exception:  # noqa: BLE001
            pass
    print(f'[supervisor] 退出: ready={state["ready"]} finish={state["finish"]} '
          f'stall={state["stall"]}', flush=True)
    return code


if __name__ == '__main__':
    sys.exit(main())
