"""会话化建图后端（session_cli.py）前置检查与 dry-run 测试（无 ROS 环境）。"""
from __future__ import annotations

import json
import os
import subprocess
import sys
from pathlib import Path

import pytest

PROJECT_DIR = Path(__file__).resolve().parents[2]
SESSION_CLI = PROJECT_DIR / 'pipeline' / 'mapping' / 'session_cli.py'
SETUP = PROJECT_DIR / 'external' / 'genicp' / 'install' / 'setup.bash'

BAG_METADATA = """\
rosbag2_bagfile_information:
  version: 5
  storage_identifier: sqlite3
  relative_file_paths:
    - bag_0.db3
  duration:
    nanoseconds: 30000000000
  starting_time:
    nanoseconds_since_epoch: 1791624273000000000
  message_count: 1234
  topics_with_message_count:
    - topic_metadata:
        name: /livox/lidar_pc2
        type: sensor_msgs/msg/PointCloud2
        serialization_format: cdr
        offered_qos_profiles: "- history: 3\\n  depth: 0\\n  reliability: 1\\n  durability: 2\\n"
      message_count: 303
    - topic_metadata:
        name: /livox/imu
        type: sensor_msgs/msg/Imu
        serialization_format: cdr
        offered_qos_profiles: "- history: 3\\n  depth: 0\\n  reliability: 1\\n  durability: 2\\n"
      message_count: 3000
"""


def clean_env() -> dict[str, str]:
    env = dict(os.environ)
    env.pop('PYTHONPATH', None)
    return env


def run_cli(*args: str, cwd: Path | None = None):
    return subprocess.run([sys.executable, str(SESSION_CLI), *args],
                          capture_output=True, text=True, timeout=120,
                          env=clean_env(), cwd=str(cwd or PROJECT_DIR))


@pytest.fixture()
def bag(tmp_path: Path) -> Path:
    root = tmp_path / 'bag'
    root.mkdir()
    (root / 'metadata.yaml').write_text(BAG_METADATA, encoding='utf-8')
    return root


@pytest.fixture()
def livox_config(tmp_path: Path) -> Path:
    document = {
        'lidar_summary_info': {'lidar_type': 8},
        'MID360': {
            'host_net_info': {'cmd_data_ip': '127.0.0.1', 'point_data_ip': '127.0.0.1'},
            'lidar_configs': [{'ip': '192.168.1.117'}],
        },
    }
    path = tmp_path / 'MID360_config.json'
    path.write_text(json.dumps(document), encoding='utf-8')
    return path


class TestBagDryRun:
    def test_dry_run_prints_plan_without_side_effects(self, bag, tmp_path):
        out = tmp_path / 'never-created'
        result = run_cli(str(bag), '--out', str(out), '--rate', '2',
                         '--setup', str(SETUP), '--domain-id', '22',
                         '--no-rviz', '--no-pgo', '--dry-run')
        assert result.returncode == 0, result.stderr
        plan = json.loads(result.stdout)
        assert plan['mode'] == 'bag'
        assert plan['dry_run'] is True
        assert plan['lidar_topic'] == '/livox/lidar_pc2'
        assert plan['imu_topic'] == '/livox/imu'
        assert plan['environment']['ROS_DOMAIN_ID'] == '22'
        assert plan['environment']['ROS_LOCALHOST_ONLY'] == '1'
        assert plan['watchdog_seconds'] >= 300
        assert 'genz' in plan['processes']
        assert '--bag' in plan['processes']['genz']
        assert not out.exists(), 'dry-run 不得创建输出目录'

    def test_dry_run_with_mask_sets_consumer_topic(self, bag, tmp_path):
        result = run_cli(str(bag), '--out', str(tmp_path / 'o'),
                         '--setup', str(SETUP), '--lidar-mask', '-40,40,-20,20,0,3',
                         '--dry-run')
        assert result.returncode == 0, result.stderr
        plan = json.loads(result.stdout)
        assert plan['lidar_consumer_topic'] == '/livox/lidar_masked'
        assert 'mask' in plan['processes']
        assert plan['lidar_mask']['r_max'] == 3.0

    def test_pgo_flag_recorded_in_plan(self, bag, tmp_path):
        result = run_cli(str(bag), '--out', str(tmp_path / 'o'),
                         '--setup', str(SETUP), '--pgo', '--dry-run')
        assert result.returncode == 0, result.stderr
        assert json.loads(result.stdout)['options']['pgo'] is True


class TestPreflightFailures:
    def test_nonempty_output_rejected(self, bag, tmp_path):
        out = tmp_path / 'occupied'
        out.mkdir()
        (out / 'keep.txt').write_text('x', encoding='utf-8')
        result = run_cli(str(bag), '--out', str(out), '--setup', str(SETUP),
                         '--dry-run')
        assert result.returncode == 2
        assert result.stderr.startswith('Mapping preflight failed:')
        assert '非空' in result.stderr

    def test_missing_metadata_rejected(self, tmp_path):
        empty_bag = tmp_path / 'empty-bag'
        empty_bag.mkdir()
        result = run_cli(str(empty_bag), '--out', str(tmp_path / 'o'),
                         '--setup', str(SETUP), '--dry-run')
        assert result.returncode == 2
        assert 'metadata.yaml' in result.stderr

    def test_live_requires_livox_config(self, tmp_path):
        result = run_cli('--live', '--out', str(tmp_path / 'o'),
                         '--setup', str(SETUP), '--dry-run')
        assert result.returncode == 2
        assert 'livox-config' in result.stderr

    def test_live_invalid_ip_rejected(self, tmp_path):
        bad = tmp_path / 'bad.json'
        bad.write_text(json.dumps({'MID360': {
            'host_net_info': {'cmd_data_ip': '127.0.0.1'},
            'lidar_configs': [{'ip': '999.1.1.1'}]}}), encoding='utf-8')
        result = run_cli('--live', '--out', str(tmp_path / 'o'), '--livox-config',
                         str(bad), '--setup', str(SETUP), '--dry-run')
        assert result.returncode == 2
        assert 'IPv4' in result.stderr

    def test_live_host_ip_not_local_rejected(self, tmp_path):
        bad = tmp_path / 'notlocal.json'
        bad.write_text(json.dumps({'MID360': {
            'host_net_info': {'cmd_data_ip': '10.255.255.254'},
            'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
        # P0-5：dry-run 保持纯静态（不依赖本机网卡）——返回计划 JSON，退出码 0。
        dry = run_cli('--live', '--out', str(tmp_path / 'o'), '--livox-config',
                      str(bad), '--setup', str(SETUP), '--dry-run')
        assert dry.returncode == 0, dry.stderr
        assert json.loads(dry.stdout)['network_hint']['host_ip'] == '10.255.255.254'
        assert not (tmp_path / 'o').exists(), 'dry-run 不得创建输出目录'
        # 真正启动（非 dry-run）时在创建任何目录/进程之前拒绝：退出码 2 + 可操作提示。
        out = tmp_path / 'would-be-created'
        run = run_cli('--live', '--out', str(out), '--livox-config',
                      str(bad), '--setup', str(SETUP))
        assert run.returncode == 2
        assert '不属于本机' in run.stderr
        assert 'ip addr add' in run.stderr
        assert not out.exists(), 'host IP 校验失败不得创建输出目录'

    def test_live_bad_publish_freq_rejected(self, livox_config, tmp_path):
        result = run_cli('--live', '--out', str(tmp_path / 'o'), '--livox-config',
                         str(livox_config), '--publish-freq', '7', '--setup',
                         str(SETUP), '--dry-run')
        assert result.returncode == 2
        assert '5/10/20/50' in result.stderr

    def test_bad_mask_rejected(self, bag, tmp_path):
        result = run_cli(str(bag), '--out', str(tmp_path / 'o'),
                         '--lidar-mask', '10,5,-20,20,0,3', '--setup', str(SETUP),
                         '--dry-run')
        assert result.returncode == 2
        assert '方位角窗口非法' in result.stderr


class TestLiveDryRun:
    def test_live_dry_run_plan(self, livox_config, tmp_path):
        result = run_cli('--live', '--out', str(tmp_path / 'o'),
                         '--livox-config', str(livox_config),
                         '--setup', str(SETUP), '--duration', '30',
                         '--sensor-stall-seconds', '8',
                         '--record-topics', '/tf,/clock', '--dry-run')
        assert result.returncode == 0, result.stderr
        plan = json.loads(result.stdout)
        assert plan['mode'] == 'live'
        assert plan['raw_bag'].endswith('/raw_bag')
        assert plan['lidar_topic'] == '/livox/lidar'
        assert plan['imu_topic'] == '/livox/imu'
        assert plan['network_hint']['lidar_ip'] == '192.168.1.117'
        for name in ('driver', 'recorder', 'supervisor', 'genz'):
            assert name in plan['processes'], name
        recorder = plan['processes']['recorder']
        assert '/livox/lidar' in recorder and '/livox/imu' in recorder
        assert '/tf' in recorder and '/clock' in recorder
        supervisor = plan['processes']['supervisor']
        assert '/mapping/session/finish' in supervisor
        assert not (tmp_path / 'o').exists()

    def test_simulated_sensor_plan(self, livox_config, bag, tmp_path):
        result = run_cli('--live', '--out', str(tmp_path / 'o'),
                         '--livox-config', str(livox_config),
                         '--sensor-sim-bag', str(bag), '--setup', str(SETUP),
                         '--dry-run')
        assert result.returncode == 0, result.stderr
        plan = json.loads(result.stdout)
        assert plan['sensor_source'] == 'simulated_replay'
        assert 'sensor' in plan['processes']
        assert 'driver' not in plan['processes']
