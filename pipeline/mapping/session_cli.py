#!/usr/bin/env python3
"""会话化建图后端：scripts/run_mapping.sh 的实现（UI 的 {{MAPPING_CLI}}）。

两种模式
--------
bag  : rosbag2(MID360) 回放 → GenZ-LIO（ESIKF 纯里程计）→ 全帧导出
       → 关键帧选择(ks) → export_genz 契约校验 → [--pgo 时继续离线优化]
live : livox_ros_driver2(MID360) 驱动 + 原始 bag 录制(<output>/raw_bag)
       → GenZ-LIO → 结束采集(服务/停止文件/时长) → 同上

本模块只做编排（不实现算法）：前置检查、--dry-run 计划、会话状态文件
<output>/session.json、子进程监督（取消/停摆/结束录制）与导出校验。
算法全部由 run_genz.sh（P3/P4 已回归）与外部工具链完成。

退出码：0 完成；2 前置检查失败；3 会话失败；130 取消。
"""
from __future__ import annotations

import argparse
import ipaddress
import json
import math
import os
import re
import shlex
import signal
import subprocess
import sys
import threading
import time
import uuid
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
CONTRACTS_DIR = ROOT / 'contracts'

sys.path.insert(0, str(CONTRACTS_DIR))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from lidar_mask import MaskError, parse_mask  # noqa: E402
from frame_tf import load_extrinsic, format_xyz, format_quat  # noqa: E402
from live_source import HostIpError, require_host_ip_owned  # noqa: E402

SESSION_FILE = 'session.json'
RAW_BAG_DIR = 'raw_bag'
LOGS_DIR = 'logs'
RUN_LOGS_DIR = '.run_logs'
STOP_FILE_NAME = 'STOP_MAPPING'
FINISH_SERVICE = '/mapping/session/finish'
MASKED_TOPIC = '/livox/lidar_masked'
DEFAULT_LIVE_LIDAR = '/livox/lidar'
DEFAULT_LIVE_IMU = '/livox/imu'
DEFAULT_DOMAIN = 22
DRAIN_SECONDS = 3.0
ROBOT_CONFIGS = {
    'mid360_pcl': 'mid360_pcl.yaml',      # PointCloud2（xfer_format 0），基线
    'mid360_custom': 'mid360.yaml',       # livox_ros_driver2/CustomMsg（xfer_format 1）
}
# GenZ 节点日志中逐帧刷屏的块（每帧 ~15 行）：转发表时过滤，完整日志仍落盘。
GENZ_NOISE = re.compile(
    r'^\[genz_lio_node-\d+\]\s*'
    r'(\[Scale-aware adaptive voxelization\]|\[Hybrid-metric update\]|'
    r'Median range:|Scale Indicator:|Setpoint:|Adaptive voxel size:|'
    r'Point matches:|Plane matches:|# of .*|Map voxels:|Error:.*|Frame time:.*|)'
    r'\s*$')


class PreflightError(Exception):
    """前置检查失败（退出码 2，不启动任何进程/不写任何文件）。"""


class SessionFailed(Exception):
    """会话运行期失败（退出码 3，会话状态 failed）。"""


class Cancelled(Exception):
    """收到终止信号（退出码 130，会话状态 cancelled，不导出部分结果）。"""


# ---------------------------------------------------------------------------
# 参数
# ---------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog='run_mapping.sh',
        description='MID360 回放/在线 → GenZ-LIO → export_genz + 关键帧选择 + 会话状态',
        epilog='非空输出目录永不覆盖；Ctrl+C / 终止信号取消会话且不声明验证产物。')
    p.add_argument('bag', nargs='?', help='rosbag2 目录（bag 模式；--live 时该位置为输出目录）')
    p.add_argument('output', nargs='?',
                   help='新的/空输出目录（缺省: <repo>/runs/<name>_<timestamp>）')
    p.add_argument('--out', dest='out_option', default=None, help='输出目录（与位置参数二选一）')
    p.add_argument('--live', action='store_true', help='在线传感器模式（需 --livox-config）')
    p.add_argument('--rate', type=float, default=1.0, help='回放速率 0.1–4.0（默认 1.0）')
    p.add_argument('--lidar-topic', default=None, help='点云话题（缺省: bag 自动检测 / live /livox/lidar）')
    p.add_argument('--imu-topic', default=None, help='IMU 话题（缺省: bag 自动检测 / live /livox/imu）')
    p.add_argument('--livox-config', default=None, help='Livox MID360_config.json（在线模式必填）')
    p.add_argument('--robot', default=None, choices=sorted(ROBOT_CONFIGS),
                   help='设备/消息格式标签：mid360_pcl（PointCloud2 基线）| mid360_custom（CustomMsg）。'
                        '缺省：live 用 mid360_pcl；bag 按 metadata 中的点云消息类型自动识别')
    p.add_argument('--publish-freq', type=float, default=10.0, help='驱动点云发布频率 5/10/20/50')
    p.add_argument('--frame-id', default='livox_frame', help='驱动发布的 frame_id')
    p.add_argument('--duration', type=float, default=0.0,
                   help='自动结束秒数（在线模式，0=手动）；bag 模式可作限时截断')
    p.add_argument('--sensor-stall-seconds', type=float, default=0.0,
                   help='IMU 停摆超时（秒，0=关闭）')
    p.add_argument('--record-topics', default='', help='附加录制话题（逗号分隔，雷达/IMU 必录）')
    p.add_argument('--setup', default=None, help='工作区 overlay setup.bash（缺省 external/genicp/install/setup.bash）')
    p.add_argument('--sensor-setup', default=None,
                   help='传感器驱动 overlay setup.bash（缺省 external/livox_ros_driver2/install/setup.bash）')
    p.add_argument('--domain-id', type=int, default=DEFAULT_DOMAIN, help='隔离 ROS domain（默认 22）')
    p.add_argument('--startup-timeout', type=float, default=45.0, help='就绪超时秒（默认 45）')
    p.add_argument('--cores', default=None, help='taskset CPU 列表（缺省交给 run_genz.sh 的 0-5）')
    p.add_argument('--nice', type=int, default=None, help='nice 值（缺省交给 run_genz.sh 的 10）')
    p.add_argument('--read-ahead', type=int, default=200, metavar='N',
                   help='bag 回放 read-ahead 队列（默认 200；大消息数据集可加大以减少 '
                        '"Message queue starved"）')
    p.add_argument('--bag-qos', default='best_effort', choices=['best_effort', 'reliable'],
                   help='bag 回放订阅 QoS（默认 best_effort：允许丢旧帧，避免可靠队列无限积压'
                        '导致内存暴涨/回放停滞；reliable=与在线一致）')
    p.add_argument('--bag-qos-depth', type=int, default=10, metavar='N',
                   help='bag 回放订阅队列深度（默认 10）')
    p.add_argument('--progress-timeout', type=float, default=60.0, metavar='S',
                   help='回放阶段无新导出帧超时秒数（0=关闭，默认 60）')
    rviz = p.add_mutually_exclusive_group()
    rviz.add_argument('--rviz', dest='rviz', action='store_true', help='建图时打开 RViz')
    rviz.add_argument('--no-rviz', dest='rviz', action='store_false', help='不打开 RViz')
    p.set_defaults(rviz=False)
    pgo = p.add_mutually_exclusive_group()
    pgo.add_argument('--pgo', dest='pgo', action='store_true',
                     help='导出校验后继续离线优化（hba loops → PGO → BA → 重建 → 评估）')
    pgo.add_argument('--no-pgo', dest='pgo', action='store_false', help='只建图导出（默认）')
    p.set_defaults(pgo=False)
    p.add_argument('--lidar-mask', default='', help='LIO 输入屏蔽 a,b,c,d,e,f（度/米）')
    p.add_argument('--sensor-sim-bag', default=None, metavar='BAG',
                   help='（联调用，无实机时）以回放代替传感器驱动，session.json 标记 simulated_replay')
    merged = p.add_mutually_exclusive_group()
    merged.add_argument('--map', dest='map_enabled', action='store_true',
                        help='收尾时聚合全帧为 <输出>/map.pcd（默认开启）')
    merged.add_argument('--no-map', dest='map_enabled', action='store_false',
                        help='不生成总量点云 map.pcd')
    p.set_defaults(map_enabled=True)
    p.add_argument('--map-voxel', type=float, default=0.0, metavar='M',
                   help='map.pcd 体素降采样边长（米，0=全量，默认 0）')
    p.add_argument('--dry-run', action='store_true', help='只打印 JSON 计划：不启动节点、不写文件')
    return p


def _gfmt(value: float) -> str:
    return f'{value:g}'


def _iso() -> str:
    return datetime.now(timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')


def _resolve(path: str) -> Path:
    return Path(path).expanduser().resolve()


def _parse_record_topics(text: str) -> list[str]:
    topics = [t.strip() for t in str(text).split(',') if t.strip()]
    for topic in topics:
        if not topic.startswith('/') or any(ch.isspace() for ch in topic):
            raise PreflightError(f'附加录制话题非法: {topic!r}（需以 / 开头且不含空白）')
    return topics


def _read_metadata(bag_dir: Path) -> dict:
    meta = bag_dir / 'metadata.yaml'
    if not meta.is_file():
        raise PreflightError(f'数据集缺少 metadata.yaml: {meta}')
    try:
        import yaml
        document = yaml.safe_load(meta.read_text(encoding='utf-8'))
    except Exception as exc:  # noqa: BLE001 - 坏 YAML / 缺 PyYAML 都如实报告
        raise PreflightError(f'无法解析 {meta}: {exc}') from exc
    if not isinstance(document, dict):
        raise PreflightError(f'{meta} 结构非法')
    # rosbag2 真实结构：rosbag2_bagfile_information: {version, duration, topics_with_message_count}
    info = document.get('rosbag2_bagfile_information')
    return info if isinstance(info, dict) else document


def bag_topics(bag_dir: Path) -> dict[str, str]:
    """metadata.yaml → {topic: type}。"""
    topics: dict[str, str] = {}
    for entry in _read_metadata(bag_dir).get('topics_with_message_count') or []:
        info = (entry or {}).get('topic_metadata') or {}
        name, type_ = info.get('name'), info.get('type')
        if name and type_:
            topics[str(name)] = str(type_)
    return topics


def bag_duration_seconds(bag_dir: Path) -> float | None:
    doc = _read_metadata(bag_dir)
    duration = doc.get('duration') or {}
    if isinstance(duration, dict):
        seconds = duration.get('nanoseconds')
        if isinstance(seconds, int) and seconds > 0:
            return seconds / 1e9
    info = (doc.get('information') or {}) if isinstance(doc.get('information'), dict) else {}
    seconds = info.get('duration') if isinstance(info.get('duration'), (int, float)) else None
    return float(seconds) if seconds else None


def detect_topics(args, bag_dir: Path | None) -> tuple[str, str, dict]:
    """确定 (lidar, imu, {topic: type})。显式参数优先，bag 模式按 metadata 自动检测。"""
    if args.live:
        return args.lidar_topic or DEFAULT_LIVE_LIDAR, args.imu_topic or DEFAULT_LIVE_IMU, {}
    if bag_dir is None:
        raise PreflightError('缺少数据集目录参数')
    topics = bag_topics(bag_dir)
    lidar = args.lidar_topic
    imu = args.imu_topic
    if lidar and lidar not in topics:
        raise PreflightError(f'bag 中不存在点云话题 {lidar}')
    if imu and imu not in topics:
        raise PreflightError(f'bag 中不存在 IMU 话题 {imu}')
    if not lidar:
        for candidate in ('/livox/lidar_pc2', '/livox/lidar'):
            if candidate in topics:
                lidar = candidate
                break
    if not lidar:
        candidates = [name for name, type_ in topics.items()
                      if type_.startswith('sensor_msgs/msg/PointCloud2')]
        if len(candidates) == 1:
            lidar = candidates[0]
        else:
            raise PreflightError(f'无法自动检测点云话题（PointCloud2 候选: {candidates}），请用 --lidar-topic 指定')
    if not imu:
        for candidate in ('/livox/imu',):
            if candidate in topics:
                imu = candidate
                break
    if not imu:
        candidates = [name for name, type_ in topics.items()
                      if type_.startswith('sensor_msgs/msg/Imu')]
        if len(candidates) == 1:
            imu = candidates[0]
        else:
            raise PreflightError(f'无法自动检测 IMU 话题（Imu 候选: {candidates}），请用 --imu-topic 指定')
    return lidar, imu, topics


def read_livox_config(path: Path) -> dict:
    try:
        document = json.loads(path.read_text(encoding='utf-8'))
    except (OSError, json.JSONDecodeError) as exc:
        raise PreflightError(f'传感器配置无法读取或不是合法 JSON: {path}（{exc}）') from exc
    mid = document.get('MID360')
    if not isinstance(mid, dict):
        raise PreflightError(f'传感器配置缺少 MID360 段: {path}')
    info = mid.get('host_net_info') or {}
    lidar_configs = mid.get('lidar_configs') or []
    host_ip = info.get('cmd_data_ip') or info.get('point_data_ip')
    lidar_ip = None
    if lidar_configs and isinstance(lidar_configs[0], dict):
        lidar_ip = lidar_configs[0].get('ip')
    for name, value in (('host_net_info.cmd_data_ip', host_ip), ('lidar_configs[0].ip', lidar_ip)):
        try:
            ipaddress.IPv4Address(str(value))
        except ipaddress.AddressValueError as exc:
            raise PreflightError(f'传感器配置 {name}={value!r} 不是合法 IPv4: {exc}') from exc
    return {'path': str(path), 'host_ip': str(host_ip), 'lidar_ip': str(lidar_ip)}


def local_ipv4_addresses() -> set[str] | None:
    try:
        result = subprocess.run(['ip', '-4', '-o', 'addr', 'show'], capture_output=True,
                                text=True, timeout=5)
    except (OSError, subprocess.TimeoutExpired):
        return None
    if result.returncode != 0:
        return None
    addresses: set[str] = set()
    for line in result.stdout.splitlines():
        for part in line.split():
            if '/' in part and part.count('.') == 3:
                addresses.add(part.split('/')[0])
    return addresses


def default_output(args) -> Path:
    runs_dir = Path(os.environ.get('AGT_GENZ_RUNS_DIR', str(ROOT / 'runs')))
    stem = 'live_mid360' if args.live else (Path(args.bag).name if args.bag else 'bag')
    stem = re.sub(r'[^\w.\-]+', '_', stem) or 'run'
    return runs_dir / f'{stem}_{datetime.now().strftime("%Y%m%d_%H%M%S_%f")}'


def _setup_script(args) -> Path:
    if args.setup:
        return _resolve(args.setup)
    return ROOT / 'external' / 'genicp' / 'install' / 'setup.bash'


def _sensor_setup(args) -> Path | None:
    if args.sensor_setup:
        return _resolve(args.sensor_setup)
    env = os.environ.get('AGT_GENZ_LIVOX_SETUP')
    if env:
        return _resolve(env)
    return ROOT / 'external' / 'livox_ros_driver2' / 'install' / 'setup.bash'


def _ros_setup() -> Path:
    return Path(os.environ.get('AGT_GENZ_ROS_SETUP', '/opt/ros/humble/setup.bash'))


# ---------------------------------------------------------------------------
# 计划（preflight + dry-run 的 JSON）
# ---------------------------------------------------------------------------
def check_output(output: Path) -> None:
    """输出目录前置规则（UI 的预检与这里逐条对齐）。

    拒绝：含引号/换行、已存在且非目录、非空、父路径不可写或不是目录。
    """
    if "'" in str(output) or '\n' in str(output):
        raise PreflightError('输出路径不能包含单引号或换行（GenZ 导出钩子限制）: '
                             + str(output))
    if output.exists():
        if not output.is_dir():
            raise PreflightError(f'输出路径已存在且不是目录: {output}')
        if any(output.iterdir()):
            raise PreflightError(f'输出目录非空，拒绝覆盖: {output}')
    parent = output.parent
    while not parent.exists() and parent != parent.parent:
        parent = parent.parent
    if parent.exists() and not parent.is_dir():
        raise PreflightError(f'输出父路径不是目录: {parent}')
    if not os.access(parent, os.W_OK):
        raise PreflightError(f'输出目录不可写: {parent}')


def output_inside_input(output: Path, bag_dir: Path | None) -> bool:
    """输出目录是否落在只读输入（bag）内。"""
    if bag_dir is None:
        return False
    try:
        return output == bag_dir or output.is_relative_to(bag_dir)
    except ValueError:
        return False


def _extrinsic_process(config: Path, frame_id: str) -> list[str] | None:
    """静态外参 TF：body → <frame_id>（LiDAR 在 IMU body 中的位姿）。"""
    try:
        translation, quat = load_extrinsic(config)
    except (OSError, ValueError) as exc:
        raise PreflightError(f'无法读取外参（{config}）: {exc}') from exc
    if all(abs(v) < 1e-12 for v in translation) and abs(quat[3] - 1.0) < 1e-12 \
            and all(abs(v) < 1e-12 for v in quat[:3]):
        return None  # 恒等外参无需额外静态 TF
    return ['python3', str(Path(__file__).resolve().parent / 'frame_tf.py'),
            '--parent', 'body', '--child', frame_id,
            '--xyz', format_xyz(translation), '--quat', format_quat(quat)]


def build_plan(args) -> dict:
    warnings: list[str] = []
    ros_setup = _ros_setup()
    if not ros_setup.is_file():
        warnings.append(f'ROS 环境脚本不存在: {ros_setup}')
    setup = _setup_script(args)
    if not setup.is_file():
        raise PreflightError(f'工作区 overlay 不存在（先编译 genicp）: {setup}')
    run_genz = ROOT / 'pipeline' / 'mapping' / 'run_genz.sh'
    if not run_genz.is_file():
        raise PreflightError(f'建图入口不存在: {run_genz}')

    rate = float(args.rate)
    if not math.isfinite(rate) or not (0.1 <= rate <= 4.0):
        raise PreflightError(f'回放速率必须在 0.1–4.0: {rate}')
    if not math.isfinite(args.duration) or args.duration < 0:
        raise PreflightError(f'自动结束秒数不能为负: {args.duration}')
    if not math.isfinite(args.sensor_stall_seconds) or args.sensor_stall_seconds < 0:
        raise PreflightError(f'停摆超时不能为负: {args.sensor_stall_seconds}')
    if not (0 <= args.domain_id <= 101):
        raise PreflightError(f'ROS domain 必须在 0–101: {args.domain_id}')
    if not (args.startup_timeout > 0):
        raise PreflightError(f'就绪超时必须 > 0: {args.startup_timeout}')
    record_topics = _parse_record_topics(args.record_topics)

    try:
        mask = parse_mask(args.lidar_mask) if args.lidar_mask else None
    except MaskError as exc:
        raise PreflightError(str(exc)) from exc

    bag_dir = None
    bag_types: dict[str, str] = {}
    if not args.live:
        if not args.bag:
            raise PreflightError('缺少数据集目录参数（bag 模式）')
        bag_dir = _resolve(args.bag)
        if not bag_dir.is_dir():
            raise PreflightError(f'数据集目录不存在: {bag_dir}')
        lidar_topic, imu_topic, bag_types = detect_topics(args, bag_dir)
    else:
        if not args.livox_config:
            raise PreflightError('在线模式必须提供 --livox-config（MID360_config.json）')
        lidar_topic, imu_topic, _ = detect_topics(args, None)

    # 输出目录
    out_text = args.out_option
    if out_text is not None and args.output is not None:
        raise PreflightError('输出目录不能同时用位置参数和 --out 指定')
    if args.live:
        candidates = [p for p in (args.bag, args.output) if p]
        if len(candidates) > 1:
            raise PreflightError('在线模式最多一个位置参数（输出目录）')
        out_text = out_text or (candidates[0] if candidates else None)
    else:
        out_text = out_text or args.output
    output = _resolve(out_text) if out_text else default_output(args)
    check_output(output)
    if output_inside_input(output, bag_dir):
        raise PreflightError(f'输出目录不能位于只读输入（数据集）内: {output}（输入 {bag_dir}）')

    # 设备/消息格式：live 默认 PointCloud2 基线；bag 按 metadata 的点云类型自动识别，
    # 否则 CustomMsg 数据集会订阅错类型 → 0 帧 → TF/点云都没有（RViz 空白）。
    bag_lidar_type = bag_types.get(lidar_topic, '') if bag_dir is not None else ''
    is_custom_msg = 'CustomMsg' in bag_lidar_type
    if args.robot is not None:
        device = args.robot
        expected = 'mid360_custom' if is_custom_msg else 'mid360_pcl'
        if (not args.live or args.sensor_sim_bag) and bag_lidar_type and device != expected:
            raise PreflightError(
                f'bag 点云类型为 {bag_lidar_type}，与显式指定的 --robot {device} 不匹配；'
                f'请改用 --robot {expected}，或省略 --robot 让程序按 metadata 自动识别')
    elif args.live:
        device = 'mid360_pcl'
    else:
        device = 'mid360_custom' if is_custom_msg else 'mid360_pcl'
        if is_custom_msg:
            warnings.append(f'bag 点云类型为 {bag_lidar_type}，已自动使用 mid360_custom 配置'
                            '（configs/mid360.yaml，lidar_type: livox）')
    if device not in ROBOT_CONFIGS:
        raise PreflightError(f'未知设备/消息格式: {device!r}（可选 {sorted(ROBOT_CONFIGS)}）')
    config = ROOT / 'configs' / ROBOT_CONFIGS[device]
    if not config.is_file():
        raise PreflightError(f'GenZ 配置不存在: {config}')

    live_info = None
    sensor_source = 'rosbag_replay' if not args.live else 'livox_ros_driver2'
    sensor_setup = None
    if not args.live and is_custom_msg:
        # CustomMsg 回放需要 livox_ros_driver2 的消息类型支持（ros2 bag play 反序列化）。
        candidate = _sensor_setup(args)
        if candidate is not None and candidate.is_file():
            sensor_setup = candidate
        else:
            warnings.append('bag 使用 CustomMsg，但未找到 livox_ros_driver2 overlay'
                            '（external/livox_ros_driver2/install/setup.bash）；'
                            '回放可能因缺少消息类型而失败。')
    if args.live:
        if args.sensor_sim_bag:
            sim_bag = _resolve(args.sensor_sim_bag)
            if not sim_bag.is_dir():
                raise PreflightError(f'仿真数据目录不存在: {sim_bag}')
            lidar_topic, imu_topic, bag_types = detect_topics(
                argparse.Namespace(live=False, lidar_topic=args.lidar_topic,
                                   imu_topic=args.imu_topic, bag=str(sim_bag)), sim_bag)
            sensor_source = 'simulated_replay'
        else:
            sensor_setup = _sensor_setup(args)
            if sensor_setup is None or not sensor_setup.is_file():
                raise PreflightError(f'Livox 驱动 overlay 不存在（先编译 livox_ros_driver2）: {sensor_setup}')
        livox_path = _resolve(args.livox_config)
        if not livox_path.is_file():
            raise PreflightError(f'传感器配置文件不存在: {livox_path}')
        live_info = read_livox_config(livox_path)
        if not args.sensor_sim_bag:
            # host IP 归属校验只在真正启动时执行（dry-run 保持纯静态，
            # 不依赖本机网卡状态：换机器预览计划也能拿到 JSON 计划）。
            if not args.dry_run:
                try:
                    require_host_ip_owned(live_info['host_ip'], str(livox_path))
                except HostIpError as exc:
                    raise PreflightError(str(exc)) from exc
            if not any(abs(args.publish_freq - v) < 1e-9 for v in (5, 10, 20, 50)):
                raise PreflightError(f'发布频率只支持 5/10/20/50 Hz: {args.publish_freq}')
            if not str(args.frame_id).strip():
                raise PreflightError('frame_id 不能为空')
        if device == 'mid360_custom' and mask is not None:
            raise PreflightError('雷达屏蔽仅支持 PointCloud2（mid360_pcl）；CustomMsg 下不可用')

    if not args.live and mask is not None:
        lidar_type = bag_types.get(lidar_topic, '')
        if not lidar_type.startswith('sensor_msgs/msg/PointCloud2'):
            raise PreflightError(f'bag 点云类型为 {lidar_type or "未知"}，屏蔽仅支持 PointCloud2')

    consumer = MASKED_TOPIC if mask is not None else lidar_topic

    env = {'ROS_DOMAIN_ID': str(args.domain_id), 'ROS_LOCALHOST_ONLY': '1',
           'GENZ_EXPORT_DIR': str(output)}

    cores = args.cores
    nice = args.nice
    genz_cmd = [str(run_genz), '--out', str(output), '--config', str(config),
                '--domain', str(args.domain_id), '--lidar-topic', consumer,
                '--imu-topic', imu_topic]
    genz_cmd += ['--bag', str(bag_dir)] if not args.live else ['--no-play']
    if not args.live:
        genz_cmd += ['--rate', _gfmt(rate)]
        if args.read_ahead > 0:
            genz_cmd += ['--read-ahead', str(args.read_ahead)]
        if args.duration > 0:
            genz_cmd += ['--duration', _gfmt(args.duration)]
        if mask is not None:
            # GenZ 订阅屏蔽后的 /livox/lidar_masked，但回放必须过滤/发布原始话题。
            genz_cmd += ['--play-lidar-topic', lidar_topic]
    if args.rviz:
        genz_cmd += ['--rviz']
    if cores:
        genz_cmd += ['--cores', str(cores)]
    if nice is not None:
        genz_cmd += ['--nice', str(nice)]

    processes: dict[str, list[str]] = {'genz': genz_cmd}
    # 回放模式：bag play 发布 /clock，GenZ 节点与 RViz 用同一时间源（use_sim_time）。
    use_sim_time = not args.live
    if not args.live:
        watchdog = 300.0
        if bag_dir is not None:
            duration = bag_duration_seconds(bag_dir)
            if duration:
                # 50 Hz 级高帧率 bag 在慢机器上回放会远慢于数据时长；
                # 以时长 1.5 倍 + 3 min 为上限，避免永远不回落到“看起来死机”。
                watchdog = max(300.0, duration / rate * 1.5 + 180.0)
        if args.duration > 0:
            watchdog = max(300.0, args.duration / rate * 1.5 + 180.0)
    else:
        watchdog = None

    # bag 回放：生成运行时配置副本，覆盖订阅 QoS，避免可靠 KEEP_LAST 1000
    # 在高帧率 bag 前无限积压（内存暴涨、player 被背压拖到停滞）。
    runtime_config = None
    if not args.live and args.bag_qos != 'reliable':
        runtime_config = str(output / RUN_LOGS_DIR / 'genz_replay.yaml')

    # 静态外参 TF（body → 驱动发布的 frame_id）：rviz 显示原始 LiDAR 帧需要。
    frame_id = str(args.frame_id).strip() or 'livox_frame'
    extrinsic_tf = _extrinsic_process(config, frame_id)
    if extrinsic_tf is not None:
        processes['extrinsic_tf'] = extrinsic_tf

    if mask is not None:
        processes['mask'] = ['python3', str(Path(__file__).resolve().parent / 'lidar_mask_node.py'),
                             '--in-topic', lidar_topic, '--out-topic', MASKED_TOPIC,
                             # 等号形式：值以负号开头时 argparse 不会误判为选项
                             '--mask=' + _mask_text(mask)]

    if args.live:
        if args.sensor_sim_bag:
            processes['sensor'] = ['ros2', 'bag', 'play', str(_resolve(args.sensor_sim_bag)),
                                   '--rate', '1.0', '--disable-keyboard-controls',
                                   '--clock',
                                   '--topics', lidar_topic, imu_topic]
        else:
            xfer = '1' if device == 'mid360_custom' else '0'
            processes['driver'] = ['ros2', 'launch', 'mid360_bringup', 'mid360_driver.launch.py',
                                   'config_path:=' + live_info['path'],
                                   'frame_id:=' + frame_id,
                                   'publish_freq:=' + _gfmt(args.publish_freq),
                                   'xfer_format:=' + xfer, 'multi_topic:=0']
        processes['recorder'] = ['ros2', 'bag', 'record', '-o', str(output / RAW_BAG_DIR),
                                 lidar_topic, imu_topic, *record_topics]
        processes['supervisor'] = ['python3',
                                   str(Path(__file__).resolve().parent / 'live_supervisor.py'),
                                   '--lidar-topic', lidar_topic, '--imu-topic', imu_topic,
                                   '--service', FINISH_SERVICE,
                                   '--stall-seconds', _gfmt(args.sensor_stall_seconds),
                                   '--duration', _gfmt(args.duration),
                                   '--stop-file', str(output / STOP_FILE_NAME)]

    plan = {
        'mode': 'live' if args.live else 'bag',
        'dry_run': bool(args.dry_run),
        'output': str(output),
        'session_file': str(output / SESSION_FILE),
        'bag': str(bag_dir) if bag_dir is not None else None,
        'raw_bag': str(output / RAW_BAG_DIR) if args.live else None,
        'lidar_topic': lidar_topic,
        'imu_topic': imu_topic,
        'lidar_consumer_topic': consumer,
        'lidar_mask': dict(zip(('az_min', 'az_max', 'el_min', 'el_max', 'r_min', 'r_max'), mask))
        if mask is not None else None,
        'config': str(config),
        'device': device,
        'lidar_type': bag_lidar_type or None,
        'sensor_source': sensor_source,
        'setup': str(setup),
        'sensor_setup': str(sensor_setup) if sensor_setup else None,
        'domain': args.domain_id,
        'environment': env,
        'use_sim_time': use_sim_time,
        'frame_id': frame_id,
        'map_file': str(output / 'map.pcd'),
        'runtime_config': runtime_config,
        'options': {
            'map_enabled': bool(args.map_enabled),
            'map_voxel': args.map_voxel,
            'rate': rate if not args.live else 1.0,
            'duration_seconds': args.duration,
            'sensor_stall_seconds': args.sensor_stall_seconds,
            'record_topics': record_topics,
            'rviz': bool(args.rviz),
            'pgo': bool(args.pgo),
            'lidar_mask': args.lidar_mask or None,
            'use_sim_time': use_sim_time,
            'extrinsic_tf': extrinsic_tf is not None,
            'resolved_topics': {'lidar': lidar_topic, 'imu': imu_topic},
            'read_ahead': args.read_ahead if not args.live else None,
            'bag_qos': args.bag_qos if not args.live else None,
            'bag_qos_depth': args.bag_qos_depth if not args.live else None,
            'progress_timeout': args.progress_timeout if not args.live else None,
        },
        'processes': processes,
        'command': genz_cmd,
        'network_hint': {'host_ip': live_info['host_ip'], 'lidar_ip': live_info['lidar_ip']}
        if live_info else None,
        'watchdog_seconds': watchdog,
        'startup_timeout': args.startup_timeout,
        'warnings': warnings,
    }
    return plan


def _mask_text(mask) -> str:
    return ','.join(_gfmt(v) for v in mask)


# ---------------------------------------------------------------------------
# 环境与子进程
# ---------------------------------------------------------------------------
def load_ros_env(ros_setup: Path, setup: Path, sensor_setup: Path | None) -> dict[str, str]:
    """在子 shell 中 source 环境脚本并取回完整环境（argv 不拼接用户输入路径）。"""
    pieces = ['set +u', 'source ' + shlex.quote(str(ros_setup)),
              'source ' + shlex.quote(str(setup))]
    if sensor_setup is not None:
        pieces.append('source ' + shlex.quote(str(sensor_setup)))
    pieces.append('env -0')
    try:
        result = subprocess.run(['bash', '-c', ' && '.join(pieces)],
                                capture_output=True, timeout=60)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f'环境脚本加载失败: {exc}') from exc
    if result.returncode != 0:
        stderr = (result.stderr or b'').decode(errors='replace').strip()
        raise RuntimeError(f'环境脚本加载失败（exit={result.returncode}）: {stderr[-400:]}')
    environment: dict[str, str] = {}
    for item in result.stdout.split(b'\0'):
        if b'=' not in item:
            continue
        key, value = item.split(b'=', 1)
        environment[key.decode(errors='replace')] = value.decode(errors='replace')
    return environment


_PRINT_LOCK = threading.Lock()


def emit(text: str) -> None:
    with _PRINT_LOCK:
        sys.stdout.write(text if text.endswith('\n') else text + '\n')
        sys.stdout.flush()


class Session:
    """会话状态文件（原子写入）。"""

    def __init__(self, path: Path, payload: dict):
        self.path = path
        self.record = payload
        self.lock = threading.Lock()
        self._write()

    def _write(self):
        tmp = self.path.with_suffix('.json.tmp')
        tmp.write_text(json.dumps(self.record, ensure_ascii=False, indent=2) + '\n',
                       encoding='utf-8')
        os.replace(tmp, self.path)

    def mark(self, status: str, message: str, **extra) -> None:
        with self.lock:
            now = _iso()
            self.record.update(status=status, message=message, updated_at=now, **extra)
            self.record.setdefault('history', []).append(
                {'status': status, 'time': now, 'message': message})
            self._write()

    def touch(self, message: str) -> None:
        """只更新 message/updated_at（进度刷新，不追加 history）。"""
        with self.lock:
            self.record.update(message=message, updated_at=_iso())
            self._write()


class Proc:
    """子进程（独立进程组）+ 输出泵（合并 stdout/stderr → 日志文件 + 过滤后转发）。"""

    def __init__(self, name: str, argv: list[str], env: dict[str, str], log_path: Path,
                 forward=None):
        self.name = name
        self.log_path = Path(log_path)
        self._fh = open(self.log_path, 'ab')
        self.proc = subprocess.Popen(argv, env=env, stdout=subprocess.PIPE,
                                     stderr=subprocess.STDOUT,
                                     start_new_session=True, cwd=str(ROOT))
        self._forward = forward or (lambda line: line.rstrip('\n'))
        self._thread = threading.Thread(target=self._pump, daemon=True)
        self._thread.start()

    def _pump(self):
        try:
            for raw in iter(self.proc.stdout.readline, b''):
                self._fh.write(raw)
                self._fh.flush()
                text = raw.decode('utf-8', errors='replace')
                out = self._forward(text)
                if out:
                    emit(out)
        finally:
            try:
                self.proc.stdout.close()
            except Exception:  # noqa: BLE001
                pass
            self._fh.close()

    def poll(self):
        return self.proc.poll()

    def kill_group(self, sig: int):
        try:
            os.killpg(self.proc.pid, sig)
        except (ProcessLookupError, PermissionError):
            pass

    def stop(self, sig: int = signal.SIGINT, grace: float = 10.0):
        if self.proc.poll() is None:
            self.kill_group(sig)
        deadline = time.monotonic() + grace
        while self.proc.poll() is None and time.monotonic() < deadline:
            time.sleep(0.1)
        if self.proc.poll() is None:
            self.kill_group(signal.SIGKILL)
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                pass


def _sweep_session_processes(output: str) -> list[int]:
    """兜底清理：environ 含 GENZ_EXPORT_DIR=<output> 的进程。

    输出目录在一次会话中独占（前置检查拒绝非空目录），因此该环境变量标记的
    进程只可能属于本会话（launch 子节点、timeout 自成的进程组等）。仅在
    子进程组终止后调用，保证「停止/取消」后无本会话进程残留。
    """
    needle = f'GENZ_EXPORT_DIR={output}'.encode()
    killed: list[int] = []
    for name in os.listdir('/proc'):
        if not name.isdigit():
            continue
        try:
            with open(f'/proc/{name}/environ', 'rb') as fh:
                entries = fh.read().split(b'\0')
            if needle not in entries:
                continue
            os.kill(int(name), signal.SIGKILL)
            killed.append(int(name))
        except (OSError, ValueError):
            continue
    return killed


class FileFollower(threading.Thread):
    """跟随日志文件（等待出现、逐行读）；stop_event 置位后做一次收尾读取。"""

    def __init__(self, path: Path, forward, stop_event: threading.Event):
        super().__init__(daemon=True)
        self.path = Path(path)
        self.forward = forward
        self.stop_event = stop_event

    def run(self):
        fh = None
        try:
            while True:
                if fh is None:
                    if not self.path.exists():
                        if self.stop_event.wait(0.2):
                            return
                        continue
                    fh = open(self.path, 'r', errors='replace')
                line = fh.readline()
                if not line:
                    if self.stop_event.is_set():
                        for rest in fh:
                            out = self.forward(rest)
                            if out:
                                emit(out)
                        return
                    self.stop_event.wait(0.15)
                    continue
                out = self.forward(line)
                if out:
                    emit(out)
        except Exception:  # noqa: BLE001 - 跟随线程不得影响主流程
            pass
        finally:
            if fh is not None:
                fh.close()


def _count_frames(output: Path) -> int:
    frames_dir = output / 'frames'
    if not frames_dir.is_dir():
        return 0
    return sum(1 for _ in frames_dir.glob('*.pcd'))


def _interruptible_sleep(seconds: float, stop_event: threading.Event) -> None:
    if stop_event.wait(seconds):
        raise Cancelled


def _check_cancel(stop_event: threading.Event) -> None:
    if stop_event.is_set():
        raise Cancelled


# ---------------------------------------------------------------------------
# 会话执行
# ---------------------------------------------------------------------------
def run_session(args, plan) -> int:
    output = Path(plan['output'])
    stop_event = threading.Event()

    def _on_signal(_signum, _frame):
        stop_event.set()

    signal.signal(signal.SIGTERM, _on_signal)
    signal.signal(signal.SIGINT, _on_signal)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, _on_signal)

    output.mkdir(parents=True, exist_ok=True)
    (output / LOGS_DIR).mkdir(exist_ok=True)
    session = Session(output / SESSION_FILE, {
        'schema_version': 1,
        'session_id': uuid.uuid4().hex,
        'status': 'preparing',
        'created_at': _iso(),
        'updated_at': _iso(),
        'pid': os.getpid(),
        'mode': plan['mode'],
        'bag_path': plan['bag'],
        'lidar_topic': plan['lidar_topic'],
        'imu_topic': plan['imu_topic'],
        'lidar_consumer_topic': plan['lidar_consumer_topic'],
        'sensor_source': plan['sensor_source'],
        'options': plan['options'],
        'message': f'会话已创建: {output}',
        'history': [],
    })
    emit(f'[session] output={output}')
    emit(f'[session] session_file={output / SESSION_FILE}')
    for warning in plan.get('warnings') or []:
        emit(f'[session] WARN: {warning}')

    procs: dict[str, Proc] = {}
    follow_stop = threading.Event()
    followers: list[FileFollower] = []
    env = dict(os.environ)
    env.update(plan['environment'])
    try:
        try:
            ros_env = load_ros_env(_ros_setup(), Path(plan['setup']),
                                   Path(plan['sensor_setup']) if plan['sensor_setup'] else None)
            env = ros_env
            env.update(plan['environment'])
        except RuntimeError as exc:
            session.mark('failed', str(exc), artifact_verified=False)
            emit(f'[session] FAILED: {exc}')
            return 2
        if args.live:
            code = _run_live(args, plan, session, procs, env, stop_event, follow_stop, followers)
        else:
            code = _run_bag(args, plan, session, procs, env, stop_event, follow_stop, followers)
        return code
    except Cancelled:
        session.mark('cancelled', '收到终止信号，会话已取消（未导出/未验证部分结果）',
                     artifact_verified=False)
        emit('[session] CANCELLED: 收到终止信号，会话取消；不导出部分结果')
        _stop_all(procs, graceful_recorder=args.live)
        return 130
    except SessionFailed as exc:
        session.mark('failed', str(exc), artifact_verified=False)
        emit(f'[session] FAILED: {exc}')
        _stop_all(procs, graceful_recorder=args.live)
        return 3
    except Exception as exc:  # noqa: BLE001 - 任何未预期错误都要如实落会话并退出非零
        import traceback
        traceback.print_exc()
        session.mark('failed', f'未预期错误: {exc}', artifact_verified=False)
        emit(f'[session] FAILED: 未预期错误: {exc}')
        _stop_all(procs, graceful_recorder=args.live)
        return 3
    finally:
        follow_stop.set()
        for follower in followers:
            follower.join(timeout=2)
        _stop_all(procs, graceful_recorder=False)
        # 兜底：清除仍带有本会话 GENZ_EXPORT_DIR 的残留进程（launch 子节点、timeout 进程组等）
        try:
            leftovers = _sweep_session_processes(str(plan['output']))
            if leftovers:
                emit(f'[session] 清理残留进程: {leftovers}')
        except Exception:  # noqa: BLE001 - 清理失败不得改写会话结论
            pass


def describe_exit_code(name: str, code: int) -> str:
    """已知退出码的友好说明（P3-4）：驱动关闭时 11/-11 是已知崩溃，不影响流程。"""
    if name in ('driver', 'sensor') and code in (11, -11):
        return (f'{name} 退出码 {code}：Livox 驱动关闭时的已知退出崩溃，'
                '不影响已完成的录制/建图流程。')
    return f'{name} 退出码 {code}'


def _stop_all(procs: dict[str, Proc], graceful_recorder: bool = False):
    order = list(procs)
    if graceful_recorder and 'recorder' in procs:
        order.remove('recorder')
        procs['recorder'].stop(signal.SIGINT, grace=30)
    for name in reversed(order):
        procs[name].stop(signal.SIGINT, grace=8)


def _forward_genz(line: str):
    if GENZ_NOISE.match(line.rstrip('\n') + '\n'):
        return None
    if GENZ_NOISE.match(line):
        return None
    return line.rstrip('\n')


def prepare_bag_runtime_config(plan: dict, output: Path) -> list[str]:
    """生成 bag 回放专用 GenZ 配置副本（覆盖订阅 QoS），返回替换好 --config 的命令。

    高帧率 bag（如 50 Hz Livox CustomMsg）远快于 GenZ 处理速度；在线默认
    reliable + KEEP_LAST 1000 会让订阅队列持续积压（每帧数百 KB → 数百 MB~GB），
    还可能被 DDS 背压拖住 rosbag2 player（"Message queue starved"），最终内存/卡顿
    甚至拖垮桌面。回放改为 best_effort + 小深度：允许丢旧帧、保留最新扫描，
    内存有界且 player 不再被阻塞。
    """
    command = list(plan['command'])
    runtime = plan.get('runtime_config')
    if not runtime or plan['mode'] == 'live':
        return command
    source = Path(plan['config'])
    if not source.is_file():
        raise SessionFailed(f'GenZ 配置不存在: {source}')
    try:
        import yaml
        document = yaml.safe_load(source.read_text(encoding='utf-8')) or {}
    except Exception as exc:  # noqa: BLE001
        raise SessionFailed(f'无法生成回放配置（读取 {source} 失败: {exc}）') from exc
    if not isinstance(document, dict):
        raise SessionFailed(f'无法生成回放配置（{source} 顶层不是映射）')
    common = document.get('common')
    if not isinstance(common, dict):
        common = {}
        document['common'] = common
    options = plan.get('options') or {}
    common['qos_reliability'] = options.get('bag_qos') or 'best_effort'
    common['qos_depth'] = int(options.get('bag_qos_depth') or 10)
    target = Path(runtime)
    target.parent.mkdir(parents=True, exist_ok=True)
    target.write_text(yaml.safe_dump(document, sort_keys=False, allow_unicode=True),
                      encoding='utf-8')
    if '--config' in command:
        index = command.index('--config')
        command[index + 1] = str(target)
    return command


def _run_bag(args, plan, session, procs, env, stop_event, follow_stop, followers) -> int:
    output = Path(plan['output'])
    session.mark('preparing', '启动屏蔽节点与 GenZ-LIO')
    try:
        genz_command = prepare_bag_runtime_config(plan, output)
    except SessionFailed:
        raise
    except Exception as exc:  # noqa: BLE001
        raise SessionFailed(f'生成回放运行时配置失败: {exc}') from exc
    if 'extrinsic_tf' in plan['processes']:
        procs['extrinsic_tf'] = Proc('extrinsic_tf', plan['processes']['extrinsic_tf'], env,
                                     output / LOGS_DIR / 'extrinsic_tf.log',
                                     lambda line: line.rstrip('\n'))
        _check_cancel(stop_event)
        time.sleep(0.5)
        if procs['extrinsic_tf'].poll() is not None:
            raise SessionFailed(f'静态外参 TF 启动失败（退出码 {procs["extrinsic_tf"].poll()}），'
                                '见 logs/extrinsic_tf.log')
    if 'mask' in plan['processes']:
        procs['mask'] = Proc('mask', plan['processes']['mask'], env,
                             output / LOGS_DIR / 'mask.log',
                             lambda line: line.rstrip('\n'))
        _check_cancel(stop_event)
        time.sleep(1.0)
        if procs['mask'].poll() is not None:
            raise SessionFailed(f'屏蔽节点启动失败（退出码 {procs["mask"].poll()}），见 logs/mask.log')

    listening = threading.Event()

    def swallow_noise(line: str):
        if 'listening on' in line or 'dense export enabled' in line:
            listening.set()
        return _forward_genz(line)

    procs['genz'] = Proc('genz', genz_command, env, output / LOGS_DIR / 'genz.log',
                         swallow_noise)
    followers.append(FileFollower(output / RUN_LOGS_DIR / 'genz.log', swallow_noise, follow_stop))
    followers[-1].start()

    deadline = time.monotonic() + plan['startup_timeout']
    while not listening.is_set():
        _check_cancel(stop_event)
        if procs['genz'].poll() is not None:
            raise SessionFailed(f'GenZ-LIO 启动失败（退出码 {procs["genz"].poll()}），见 .run_logs/genz.log')
        if time.monotonic() > deadline:
            raise SessionFailed(f'GenZ-LIO 就绪超时（{plan["startup_timeout"]:g} s）')
        stop_event.wait(0.25)
    session.mark('ready', 'GenZ-LIO 已就绪')

    replay_start = time.monotonic()
    while _count_frames(output) == 0:
        _check_cancel(stop_event)
        if procs['genz'].poll() is not None:
            raise SessionFailed(f'回放结束但未导出任何帧（退出码 {procs["genz"].poll()}）')
        if time.monotonic() - replay_start > plan['startup_timeout']:
            raise SessionFailed('回放启动后未见任何导出帧（继续等待将无意义）')
        stop_event.wait(0.25)
    session.mark('replaying', '回放中（首帧已导出）')

    progress_timeout = float((plan.get('options') or {}).get('progress_timeout') or 0.0)
    last_touch = 0.0
    last_progress = time.monotonic()
    last_frames = _count_frames(output)
    while procs['genz'].poll() is None:
        _check_cancel(stop_event)
        now = time.monotonic()
        if plan['watchdog_seconds'] and now - replay_start > plan['watchdog_seconds']:
            procs['genz'].stop(signal.SIGTERM, grace=8)
            raise SessionFailed(f'回放超时（>{plan["watchdog_seconds"]:g} s），已终止')
        frames_now = _count_frames(output)
        if frames_now > last_frames:
            last_frames = frames_now
            last_progress = now
        elif progress_timeout and now - last_progress > progress_timeout:
            procs['genz'].stop(signal.SIGTERM, grace=8)
            raise SessionFailed(
                f'回放停滞：{progress_timeout:g} s 内没有新的导出帧（已 {frames_now} 帧）。'
                '该 bag 的 LiDAR 帧率较高（如 50 Hz）时 GenZ 可能跟不上：请用 --rate 0.5 '
                '降低回放速率、关闭 RViz，或保持默认 --bag-qos best_effort 避免队列积压')
        if now - last_touch > 4.0:
            session.touch(f'回放中 · 已导出 {frames_now} 帧')
            last_touch = now
        stop_event.wait(0.5)

    rc = procs['genz'].proc.returncode
    if rc != 0:
        raise SessionFailed(f'回放/导出失败（run_genz.sh 退出码 {rc}），见 .run_logs/')
    frames = _count_frames(output)
    if frames == 0:
        raise SessionFailed('导出为空（0 帧），拒绝继续导出/验证')
    session.mark('draining', f'回放结束（{frames} 帧），等待前端落盘')
    _interruptible_sleep(0.5, stop_event)
    return _finalize(args, plan, session, env, stop_event, frames)


def _run_live(args, plan, session, procs, env, stop_event, follow_stop, followers) -> int:
    output = Path(plan['output'])
    if 'extrinsic_tf' in plan['processes']:
        procs['extrinsic_tf'] = Proc('extrinsic_tf', plan['processes']['extrinsic_tf'], env,
                                     output / LOGS_DIR / 'extrinsic_tf.log',
                                     lambda line: line.rstrip('\n'))
        _check_cancel(stop_event)
        time.sleep(0.5)
        if procs['extrinsic_tf'].poll() is not None:
            raise SessionFailed(f'静态外参 TF 启动失败（退出码 {procs["extrinsic_tf"].poll()}），'
                                '见 logs/extrinsic_tf.log')
    if 'mask' in plan['processes']:
        procs['mask'] = Proc('mask', plan['processes']['mask'], env,
                             output / LOGS_DIR / 'mask.log',
                             lambda line: line.rstrip('\n'))
        _check_cancel(stop_event)
        time.sleep(1.0)
        if procs['mask'].poll() is not None:
            raise SessionFailed(f'屏蔽节点启动失败（退出码 {procs["mask"].poll()}）')

    if 'sensor' in plan['processes']:
        sensor_name = 'sensor'
    else:
        sensor_name = 'driver'
    procs[sensor_name] = Proc(sensor_name, plan['processes'][sensor_name], env,
                              output / LOGS_DIR / f'{sensor_name}.log',
                              lambda line: line.rstrip('\n'))
    _check_cancel(stop_event)
    if procs[sensor_name].poll() is not None:
        raise SessionFailed(f'传感器{"仿真回放" if sensor_name == "sensor" else "驱动"}启动失败'
                            f'（退出码 {procs[sensor_name].poll()}），见 logs/{sensor_name}.log')

    procs['recorder'] = Proc('recorder', plan['processes']['recorder'], env,
                             output / LOGS_DIR / 'recorder.log',
                             lambda line: line.rstrip('\n'))
    ready_event = threading.Event()

    def supervisor_forward(line: str):
        if 'READY' in line:
            ready_event.set()
        return line.rstrip('\n')

    procs['supervisor'] = Proc('supervisor', plan['processes']['supervisor'], env,
                               output / LOGS_DIR / 'supervisor.log', supervisor_forward)

    listening = threading.Event()

    def swallow_noise(line: str):
        if 'listening on' in line or 'dense export enabled' in line:
            listening.set()
        return _forward_genz(line)

    procs['genz'] = Proc('genz', plan['command'], env, output / LOGS_DIR / 'genz.log',
                         swallow_noise)
    followers.append(FileFollower(output / RUN_LOGS_DIR / 'genz.log', swallow_noise, follow_stop))
    followers[-1].start()

    session.mark('preparing', '启动驱动/录制器/GenZ-LIO，等待传感器数据')
    deadline = time.monotonic() + plan['startup_timeout']
    while not ready_event.is_set():
        _check_cancel(stop_event)
        if procs['supervisor'].poll() == 3:
            raise SessionFailed(f'传感器不可达：{plan["startup_timeout"]:g} s 内未同时收到雷达与 IMU '
                                '数据（检查 MID360 电源/网线/config 中的 host/lidar IP）')
        if procs['supervisor'].poll() is not None and not ready_event.is_set():
            raise SessionFailed(f'监督节点提前退出（退出码 {procs["supervisor"].poll()}），见 logs/supervisor.log')
        if procs['genz'].poll() is not None:
            raise SessionFailed(f'GenZ-LIO 提前退出（退出码 {procs["genz"].poll()}）')
        if procs[sensor_name].poll() is not None:
            raise SessionFailed(f'传感器进程提前退出（退出码 {procs[sensor_name].poll()}）')
        if time.monotonic() > deadline:
            raise SessionFailed(f'传感器就绪超时：{plan["startup_timeout"]:g} s 内未同时收到雷达与 IMU 数据')
        stop_event.wait(0.25)
    session.mark('ready', '传感器数据已就绪')
    session.mark('recording', '录制 raw_bag 并建图（结束录制：服务/停止文件/自动时长）')

    last_touch = 0.0
    while procs['supervisor'].poll() is None:
        _check_cancel(stop_event)
        now = time.monotonic()
        for name in (sensor_name, 'recorder', 'genz'):
            if procs[name].poll() is not None:
                code = procs[name].poll()
                if name in ('driver', 'sensor') and code in (11, -11):
                    # 驱动关闭时的已知退出崩溃：追加友好说明后仍按会话失败处理
                    emit(f'[session] WARN: {describe_exit_code(name, code)}')
                raise SessionFailed(f'{name} 提前退出（{describe_exit_code(name, code)}）— 会话失败')
        if now - last_touch > 4.0:
            session.touch(f'录制中 · 已导出 {_count_frames(output)} 帧')
            last_touch = now
        stop_event.wait(0.5)
    rc = procs['supervisor'].proc.returncode
    if rc == 3:
        raise SessionFailed('传感器停摆：IMU 数据中断超时')
    if rc != 0:
        raise SessionFailed(f'监督节点异常退出（{rc}），见 logs/supervisor.log')

    session.mark('finishing', '收到结束请求，正在关闭 raw_bag 录制')
    procs['recorder'].stop(signal.SIGINT, grace=45)
    metadata = output / RAW_BAG_DIR / 'metadata.yaml'
    if not metadata.is_file():
        raise SessionFailed('raw_bag 录制未正常落盘（缺 metadata.yaml），拒绝导出不完整录制')
    session.mark('raw_bag_closed', 'raw_bag 已关闭（metadata.yaml 已写入）')
    for name in (sensor_name, 'mask'):
        if name in procs:
            procs[name].stop(signal.SIGINT, grace=10)
    _interruptible_sleep(DRAIN_SECONDS, stop_event)
    procs['genz'].stop(signal.SIGINT, grace=20)
    return _finalize(args, plan, session, env, stop_event, _count_frames(output))


def _finalize(args, plan, session, env, stop_event, frames: int) -> int:
    output = Path(plan['output'])
    _check_cancel(stop_event)
    session.mark('exporting', f'关键帧选择（0.5 s 时间阈值，规格 A4；全帧 {frames}）')
    import keyframe_select
    stats = keyframe_select.select_keyframes(output, output / 'ks')
    _check_cancel(stop_event)
    session.mark('verifying', f'契约校验（行数等式/采样点云/关键帧 {stats["keyframes"]}）')
    import export_contract
    export_contract.validate_export(output, check_ks=True)
    point_count = 0
    frame_files = sorted((output / 'frames').glob('*.pcd'))
    for pcd in frame_files:
        point_count += export_contract.check_pcd(pcd)
    _check_cancel(stop_event)

    map_stats = None
    map_frame = 'world'
    if args.map_enabled:
        session.mark('aggregating', '聚合全帧点云 → map.pcd（camera_init 里程计系）')

        def _map_progress(info: dict):
            _check_cancel(stop_event)
            message = (f'聚合 map.pcd · {info["done"]}/{info["total"]} 帧 · '
                       f'{info["points"]} 点')
            session.touch(message)
            emit(f'[session] {message}')

        import export_map
        map_stats = export_map.build_map(output / 'frames', output / 'pose.jsonl',
                                         output / 'map.pcd', voxel=args.map_voxel,
                                         progress=_map_progress)
        _check_cancel(stop_event)
        point_count = map_stats['points']
        map_frame = 'camera_init'
        emit(f'[session] map={map_stats["map_file"]} points={map_stats["points"]}'
             f' voxel={map_stats["voxel"]:g}')

    extra = dict(artifact_path=str(output), artifact_verified=True,
                 backend_id='genz_lio', reference_type='export_genz',
                 frame_count=len(frame_files), keyframe_count=stats['keyframes'],
                 map_point_count=point_count, map_frame=map_frame,
                 map_file=str(output / 'map.pcd') if map_stats else None)
    if args.pgo:
        session.mark('optimizing', '离线优化（hba loops 必须 → PGO → BA → 重建 → 评估）')
        rc = _run_streaming(['bash', str(ROOT / 'scripts' / 'optimize_export.sh'), str(output)],
                            env, stop_event)
        metrics = output / 'agt_opt' / 'eval' / 'metrics.json'
        if rc != 0 or not metrics.is_file():
            raise SessionFailed(f'离线优化失败（exit={rc}，metrics.json={"存在" if metrics.is_file() else "缺失"}）')
        extra.update(optimization_bundle=str(output / 'agt_opt'),
                     metrics_file=str(metrics))
    session.mark('completed',
                 f'导出完成并通过契约校验：{len(frame_files)} 帧 / {stats["keyframes"]} 关键帧'
                 + ('；离线优化完成' if args.pgo else ''),
                 **extra)
    emit(f'[session] COMPLETED: {output}（{len(frame_files)} 帧 / {stats["keyframes"]} 关键帧）')
    return 0


def _run_streaming(argv: list[str], env: dict[str, str], stop_event: threading.Event) -> int:
    proc = subprocess.Popen(argv, env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, start_new_session=True, cwd=str(ROOT))

    def pump():
        for raw in iter(proc.stdout.readline, b''):
            emit(raw.decode('utf-8', errors='replace').rstrip('\n'))

    thread = threading.Thread(target=pump, daemon=True)
    thread.start()
    while proc.poll() is None:
        if stop_event.wait(0.5):
            try:
                os.killpg(proc.pid, signal.SIGINT)
            except (ProcessLookupError, PermissionError):
                pass
            raise Cancelled
    thread.join(timeout=5)
    return proc.returncode


_NEGATIVE_VALUE = re.compile(r'^-(?:\d|\.\d)')


def _is_negative_value(token: str) -> bool:
    """负数值（-1、-0.5、-40,40,... 等），不误伤 -h/-n 等短选项。"""
    return bool(_NEGATIVE_VALUE.match(token))


def _normalize_argv(argv: list[str]) -> list[str]:
    """`--opt -40,40,...`（值以负号开头会被 argparse 误判为选项）→ `--opt=-40,40,...`。

    通用规则：任意 `--option` 后紧跟的负数值 token 都改成等号形式；
    `-h`/`--help` 和 `--opt=value` 不变。
    """
    result: list[str] = []
    index = 0
    while index < len(argv):
        item = argv[index]
        if (item.startswith('--') and '=' not in item and index + 1 < len(argv)
                and _is_negative_value(argv[index + 1])):
            result.append(item + '=' + argv[index + 1])
            index += 2
            continue
        result.append(item)
        index += 1
    return result


def main(argv=None) -> int:
    try:
        sys.stdout.reconfigure(line_buffering=True)
    except Exception:  # noqa: BLE001
        pass
    raw = sys.argv[1:] if argv is None else argv
    args = build_parser().parse_args(_normalize_argv(raw))
    try:
        plan = build_plan(args)
    except PreflightError as exc:
        print(f'Mapping preflight failed: {exc}', file=sys.stderr)
        return 2
    if args.dry_run:
        print(json.dumps(plan, ensure_ascii=False, indent=2))
        return 0
    return run_session(args, plan)


if __name__ == '__main__':
    sys.exit(main())
