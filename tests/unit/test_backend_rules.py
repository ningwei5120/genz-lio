"""后端规则测试（UI 检测清单 P0/P1 对照）：
- P0-1 通用负值归一化 + argparse 解析；
- P0-3 静态外参 TF（extrinsic_t / extrinsic_r → 四元数、进程规划、恒等外参不发布）；
- P0-4 bag 模式 use_sim_time / --clock；
- P0-5 host_ip_owned / require_host_ip_owned / 配置诊断；
- P0-6 check_output 全规则 + output_inside_input；
- 契约测试：RViz Fixed Frame 必须在实际 TF 树帧集合内，发布点云 frame_id ⊆ TF 帧集合。
"""
from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path

import pytest

PROJECT_DIR = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT_DIR / 'pipeline' / 'mapping'))

import frame_tf  # noqa: E402
import live_source  # noqa: E402
import session_cli  # noqa: E402

SETUP = PROJECT_DIR / 'external' / 'genicp' / 'install' / 'setup.bash'

BAG_METADATA = """\
rosbag2_bagfile_information:
  version: 5
  storage_identifier: sqlite3
  duration:
    nanoseconds: 30000000000
  topics_with_message_count:
    - topic_metadata:
        name: /livox/lidar
        type: sensor_msgs/msg/PointCloud2
      message_count: 300
    - topic_metadata:
        name: /livox/imu
        type: sensor_msgs/msg/Imu
      message_count: 3000
"""


@pytest.fixture()
def bag(tmp_path: Path) -> Path:
    root = tmp_path / 'bag'
    root.mkdir()
    (root / 'metadata.yaml').write_text(BAG_METADATA, encoding='utf-8')
    return root


class TestNormalizeNegativeValues:
    @pytest.mark.parametrize('argv, expected', [
        (['--lidar-mask', '-40,40,-20,20,0,3'], ['--lidar-mask=-40,40,-20,20,0,3']),
        (['--voxel', '-0.1'], ['--voxel=-0.1']),
        (['--offset', '-1'], ['--offset=-1']),
        (['--opt', '-.5'], ['--opt=-.5']),
        (['--lidar-mask=-40,40,-20,20,0,3'], ['--lidar-mask=-40,40,-20,20,0,3']),
        (['-h'], ['-h']), (['--help'], ['--help']),
        (['--flag', '-x'], ['--flag', '-x']),  # 非数值 token 不动
        (['--opt', 'value'], ['--opt', 'value']),
    ])
    def test_normalize(self, argv, expected):
        assert session_cli._normalize_argv(argv) == expected

    def test_parses_through_argument_parser(self):
        parser = session_cli.build_parser()
        args = parser.parse_args(
            session_cli._normalize_argv(['--lidar-mask', '-51,40,-20,20,0,3']))
        assert args.lidar_mask == '-51,40,-20,20,0,3'

    def test_is_negative_value(self):
        assert session_cli._is_negative_value('-40,40,-20,20,0,3')
        assert session_cli._is_negative_value('-0.5')
        assert not session_cli._is_negative_value('-h')
        assert not session_cli._is_negative_value('--lidar-mask')


class TestStaticExtrinsicTf:
    def test_matrix_to_quaternion_roundtrip(self):
        qx, qy, qz, qw = frame_tf.matrix_to_quaternion([1, 0, 0, 0, 1, 0, 0, 0, 1])
        assert (qx, qy, qz, qw) == (0.0, 0.0, 0.0, 1.0)
        angle = math.radians(90.0)
        c, s = math.cos(angle), math.sin(angle)
        r = [c, -s, 0.0, s, c, 0.0, 0.0, 0.0, 1.0]  # 绕 z 轴 90°
        qx, qy, qz, qw = frame_tf.matrix_to_quaternion(r)
        assert qz == pytest.approx(math.sqrt(0.5), abs=1e-9)
        assert qw == pytest.approx(math.sqrt(0.5), abs=1e-9)
        assert math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw) == pytest.approx(1.0)

    def test_load_extrinsic_from_project_config(self):
        translation, quat = frame_tf.load_extrinsic(PROJECT_DIR / 'configs' / 'mid360_pcl.yaml')
        assert translation == pytest.approx((0.011, 0.02329, -0.04412))
        assert quat == pytest.approx((0.0, 0.0, 0.0, 1.0))

    def test_plan_includes_extrinsic_tf_process(self, bag, tmp_path):
        plan = session_cli.build_plan(session_cli.build_parser().parse_args(
            session_cli._normalize_argv([
                str(bag), '--out', str(tmp_path / 'o'), '--setup', str(SETUP),
                '--dry-run'])))
        assert 'extrinsic_tf' in plan['processes']
        process = plan['processes']['extrinsic_tf']
        assert process[1].endswith('frame_tf.py')
        assert process[process.index('--xyz') + 1] == '0.011,0.02329,-0.04412'
        assert process[process.index('--quat') + 1] == '0,0,0,1'
        assert plan['options']['extrinsic_tf'] is True

    def test_identity_extrinsic_publishes_no_tf_process(self, tmp_path):
        config = tmp_path / 'identity.yaml'
        config.write_text(
            'mapping:\n'
            '  extrinsic_t: [0, 0, 0]\n'
            '  extrinsic_r: [1, 0, 0, 0, 1, 0, 0, 0, 1]\n', encoding='utf-8')
        assert session_cli._extrinsic_process(config, 'livox_frame') is None


class TestRvizAndSimTime:
    RVIZ = PROJECT_DIR / 'pipeline' / 'mapping' / 'rviz' / 'genz_lio_ros2.rviz'

    def rviz_topics(self) -> list[str]:
        import re
        text = self.RVIZ.read_text(encoding='utf-8')
        return re.findall(r'Value: (/\S+)', text)

    def test_fixed_frame_is_actual_tf_root(self):
        """P0-2：Fixed Frame 必须是 GenZ 节点实际广播的 TF 根帧（world）。"""
        text = self.RVIZ.read_text(encoding='utf-8')
        assert 'Fixed Frame: world' in text
        # GenZ OdometryServer 的真实帧名（源码契约）
        header = (PROJECT_DIR / 'external' / 'genicp' / 'ros' / 'src' /
                  'OdometryServer.hpp').read_text(encoding='utf-8')
        assert 'world_frame = "world"' in header
        assert 'odom_frame = "camera_init"' in header
        assert 'body_frame = "body"' in header

    def test_all_rviz_topics_are_published_by_node(self):
        """P0-2：RViz 里配置的每个话题都由 GenZ 节点发布（防拼写漂移）。"""
        source = (PROJECT_DIR / 'external' / 'genicp' / 'ros' / 'src' /
                  'OdometryServer.cpp').read_text(encoding='utf-8')
        topics = set(self.rviz_topics())
        assert topics, '未能从 rviz 配置提取话题'
        for topic in topics:
            assert f'"{topic}"' in source, f'rviz 话题 {topic} 不在节点发布列表中'

    def test_bag_mode_uses_sim_time_and_publishes_clock(self, bag, tmp_path):
        """P0-4：回放模式 genz/RViz 用模拟时间，bag play 发布 /clock。"""
        plan = session_cli.build_plan(session_cli.build_parser().parse_args(
            session_cli._normalize_argv([
                str(bag), '--out', str(tmp_path / 'o'), '--setup', str(SETUP),
                '--dry-run'])))
        assert plan['use_sim_time'] is True
        assert plan['options']['use_sim_time'] is True
        run_genz = (PROJECT_DIR / 'pipeline' / 'mapping' / 'run_genz.sh').read_text()
        assert 'use_sim_time:=' in run_genz
        launch = (PROJECT_DIR / 'external' / 'genicp' / 'ros' / 'launch' /
                  'odometry.launch.py').read_text()
        installed = (PROJECT_DIR / 'external' / 'genicp' / 'install' / 'genz_lio' /
                     'share' / 'genz_lio' / 'launch' / 'odometry.launch.py')
        assert launch == installed.read_text(), 'install 副本必须与源 launch 同步'
        assert 'use_sim_time' in launch
        cli = (PROJECT_DIR / 'pipeline' / 'mapping' / 'session_cli.py').read_text()
        assert "'--clock'" in cli

    def test_live_mode_does_not_use_sim_time(self, tmp_path):
        config = tmp_path / 'MID360_config.json'
        config.write_text(json.dumps({'MID360': {
            'host_net_info': {'cmd_data_ip': '127.0.0.1'},
            'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
        plan = session_cli.build_plan(session_cli.build_parser().parse_args(
            session_cli._normalize_argv([
                '--live', '--out', str(tmp_path / 'o'), '--livox-config', str(config),
                '--setup', str(SETUP), '--dry-run'])))
        assert plan['use_sim_time'] is False


class TestHostIpOwnership:
    def test_loopback_is_owned(self):
        assert live_source.host_ip_owned('127.0.0.1') is True

    def test_unassigned_ip_not_owned(self):
        assert live_source.host_ip_owned('10.255.255.254') is False

    def test_require_raises_actionable_error(self):
        with pytest.raises(live_source.HostIpError) as excinfo:
            live_source.require_host_ip_owned('10.255.255.254', '/x/MID360_config.json')
        message = str(excinfo.value)
        assert '不属于本机' in message
        assert 'sudo ip addr add' in message
        assert 'MID360_config.json' in message

    def test_require_passes_for_owned_ip(self):
        live_source.require_host_ip_owned('127.0.0.1')

    def test_probe_report_ok_for_loopback_config(self, tmp_path):
        config = tmp_path / 'c.json'
        config.write_text(json.dumps({'MID360': {
            'host_net_info': {'cmd_data_ip': '127.0.0.1'},
            'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
        report = live_source.probe_sensor_ip(config)
        assert report['ok'] is True
        assert report['host_ip_owned'] is True
        text = live_source.format_probe_report(report)
        assert '结论：网络配置可达' in text

    def test_probe_report_problem_for_foreign_host_ip(self, tmp_path):
        config = tmp_path / 'c.json'
        config.write_text(json.dumps({'MID360': {
            'host_net_info': {'cmd_data_ip': '10.255.255.254'},
            'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
        report = live_source.probe_sensor_ip(config)
        assert report['ok'] is False
        assert any('不属于本机网卡' in item for item in report['problems'])


class TestOutputPreflight:
    def test_nonempty_and_not_directory_rejected(self, tmp_path):
        occupied = tmp_path / 'occupied'
        occupied.mkdir()
        (occupied / 'x.txt').write_text('x', encoding='utf-8')
        with pytest.raises(session_cli.PreflightError, match='非空'):
            session_cli.check_output(occupied)
        file_path = tmp_path / 'file'
        file_path.write_text('x', encoding='utf-8')
        with pytest.raises(session_cli.PreflightError, match='不是目录'):
            session_cli.check_output(file_path)

    def test_quote_and_newline_rejected(self, tmp_path):
        with pytest.raises(session_cli.PreflightError, match='单引号'):
            session_cli.check_output(tmp_path / "has'quote")
        with pytest.raises(session_cli.PreflightError):
            session_cli.check_output(tmp_path / 'has\nnewline')

    def test_new_or_empty_dir_accepted(self, tmp_path):
        session_cli.check_output(tmp_path / 'brand-new')
        empty = tmp_path / 'empty'
        empty.mkdir()
        session_cli.check_output(empty)

    def test_parent_not_directory_rejected(self, tmp_path):
        file_path = tmp_path / 'file'
        file_path.write_text('x', encoding='utf-8')
        with pytest.raises(session_cli.PreflightError, match='父路径不是目录'):
            session_cli.check_output(file_path / 'child')

    def test_output_inside_input(self, bag, tmp_path):
        assert session_cli.output_inside_input(bag / 'out', bag) is True
        assert session_cli.output_inside_input(bag, bag) is True
        assert session_cli.output_inside_input(tmp_path / 'out', bag) is False
        assert session_cli.output_inside_input(tmp_path / 'out', None) is False

    def test_cli_rejects_output_inside_bag(self, bag, tmp_path, capsys):
        result = session_cli.main([str(bag), '--out', str(bag / 'out'), '--setup',
                                   str(SETUP), '--dry-run'])
        assert result == 2
        assert '只读输入' in capsys.readouterr().err
        assert not (bag / 'out').exists()


class TestConfigTemplatesAndExitCodes:
    """P2-2：默认模板用官方 IP，实机配置独立存放；P3-4：已知退出码友好说明。"""

    def test_default_livox_template_uses_official_ips(self):
        default = json.loads((PROJECT_DIR / 'configs' / 'livox' /
                              'MID360_config.json').read_text(encoding='utf-8'))
        host = default['MID360']['host_net_info']
        assert host['cmd_data_ip'] == '192.168.1.5'
        assert default['lidar_configs'][0]['ip'] == '192.168.1.12'
        lab = json.loads((PROJECT_DIR / 'configs' / 'livox' /
                          'MID360_lab_config.json').read_text(encoding='utf-8'))
        assert lab['MID360']['host_net_info']['cmd_data_ip'] == '192.168.1.50'
        assert lab['lidar_configs'][0]['ip'] == '192.168.1.117'

    def test_exit_code_11_friendly_description(self):
        for code in (11, -11):
            text = session_cli.describe_exit_code('driver', code)
            assert '已知退出崩溃' in text
            assert '不影响' in text
        assert '退出码' in session_cli.describe_exit_code('genz', 11)
        assert session_cli.describe_exit_code('genz', 11).count('已知') == 0


CUSTOM_BAG_METADATA = """\
rosbag2_bagfile_information:
  version: 5
  storage_identifier: sqlite3
  duration:
    nanoseconds: 204488700620
  topics_with_message_count:
    - topic_metadata:
        name: /livox/lidar
        type: livox_ros_driver2/msg/CustomMsg
      message_count: 10225
    - topic_metadata:
        name: /livox/imu
        type: sensor_msgs/msg/Imu
      message_count: 40897
"""


def _plan_for_bag(bag_root: Path, out: Path, *extra: str):
    parser = session_cli.build_parser()
    argv = session_cli._normalize_argv(
        [str(bag_root), '--out', str(out), '--setup', str(SETUP), '--dry-run', *extra])
    return session_cli.build_plan(parser.parse_args(argv))


class TestBagMessageTypeAutoDetect:
    """bag 模式按 metadata 中的点云消息类型自动选择 GenZ 配置。"""

    def test_custom_msg_bag_selects_mid360_custom_config(self, tmp_path):
        bag = tmp_path / 'custom_bag'
        bag.mkdir()
        (bag / 'metadata.yaml').write_text(CUSTOM_BAG_METADATA, encoding='utf-8')
        plan = _plan_for_bag(bag, tmp_path / 'o')
        assert plan['device'] == 'mid360_custom'
        assert plan['config'].endswith('configs/mid360.yaml')
        assert plan['lidar_type'] == 'livox_ros_driver2/msg/CustomMsg'
        assert plan['lidar_topic'] == '/livox/lidar'
        assert plan['imu_topic'] == '/livox/imu'
        # CustomMsg 回放需要 livox_ros_driver2 消息类型支持
        setup = PROJECT_DIR / 'external' / 'livox_ros_driver2' / 'install' / 'setup.bash'
        if setup.is_file():
            assert plan['sensor_setup'] and plan['sensor_setup'].endswith('livox_ros_driver2/install/setup.bash')
        assert any('CustomMsg' in w and 'mid360_custom' in w for w in plan['warnings'])

    def test_pointcloud2_bag_keeps_mid360_pcl_config(self, tmp_path):
        bag = tmp_path / 'pcl_bag'
        bag.mkdir()
        (bag / 'metadata.yaml').write_text(
            'rosbag2_bagfile_information:\n'
            '  topics_with_message_count:\n'
            '    - topic_metadata:\n'
            '        name: /livox/lidar\n'
            '        type: sensor_msgs/msg/PointCloud2\n'
            '    - topic_metadata:\n'
            '        name: /livox/imu\n'
            '        type: sensor_msgs/msg/Imu\n', encoding='utf-8')
        plan = _plan_for_bag(bag, tmp_path / 'o')
        assert plan['device'] == 'mid360_pcl'
        assert plan['config'].endswith('configs/mid360_pcl.yaml')
        assert plan['lidar_type'] == 'sensor_msgs/msg/PointCloud2'
        assert not any('CustomMsg' in w for w in plan['warnings'])

    def test_explicit_mismatched_robot_rejected(self, tmp_path, capsys):
        bag = tmp_path / 'custom_bag'
        bag.mkdir()
        (bag / 'metadata.yaml').write_text(CUSTOM_BAG_METADATA, encoding='utf-8')
        rc = session_cli.main([str(bag), '--out', str(tmp_path / 'o'),
                               '--setup', str(SETUP), '--robot', 'mid360_pcl',
                               '--dry-run'])
        assert rc == 2
        err = capsys.readouterr().err
        assert '不匹配' in err and 'mid360_custom' in err
        assert not (tmp_path / 'o').exists()

    def test_explicit_custom_robot_on_pcl_bag_rejected(self, tmp_path, capsys):
        bag = tmp_path / 'pcl_bag'
        bag.mkdir()
        (bag / 'metadata.yaml').write_text(
            'rosbag2_bagfile_information:\n'
            '  topics_with_message_count:\n'
            '    - topic_metadata:\n'
            '        name: /livox/lidar\n'
            '        type: sensor_msgs/msg/PointCloud2\n'
            '    - topic_metadata:\n'
            '        name: /livox/imu\n'
            '        type: sensor_msgs/msg/Imu\n', encoding='utf-8')
        rc = session_cli.main([str(bag), '--out', str(tmp_path / 'o'),
                               '--setup', str(SETUP), '--robot', 'mid360_custom',
                               '--dry-run'])
        assert rc == 2
        assert 'mid360_pcl' in capsys.readouterr().err

    def test_custom_msg_bag_with_mask_rejected(self, tmp_path, capsys):
        bag = tmp_path / 'custom_bag'
        bag.mkdir()
        (bag / 'metadata.yaml').write_text(CUSTOM_BAG_METADATA, encoding='utf-8')
        rc = session_cli.main([str(bag), '--out', str(tmp_path / 'o'),
                               '--setup', str(SETUP), '--lidar-mask',
                               '-40,40,-20,20,0,3', '--dry-run'])
        assert rc == 2
        assert '屏蔽仅支持 PointCloud2' in capsys.readouterr().err

    def test_live_defaults_to_mid360_pcl(self, tmp_path):
        config = tmp_path / 'MID360_config.json'
        config.write_text(json.dumps({'MID360': {
            'host_net_info': {'cmd_data_ip': '127.0.0.1'},
            'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
        parser = session_cli.build_parser()
        args = parser.parse_args(['--live', '--out', str(tmp_path / 'o'),
                                  '--livox-config', str(config), '--setup',
                                  str(SETUP), '--dry-run'])
        plan = session_cli.build_plan(args)
        assert plan['device'] == 'mid360_pcl'


class TestBagReplayGuards:
    """回放限流/看门狗/运行时 QoS 配置（防长时间回放卡死）。"""

    def _bag_with_duration(self, tmp_path, seconds=204.0, custom=True):
        bag = tmp_path / 'bag'
        bag.mkdir()
        meta = (
            'rosbag2_bagfile_information:\n'
            '  duration:\n'
            f'    nanoseconds: {int(seconds * 1e9)}\n'
            '  topics_with_message_count:\n'
            '    - topic_metadata:\n'
            '        name: /livox/lidar\n'
            f'        type: {("livox_ros_driver2/msg/CustomMsg" if custom else "sensor_msgs/msg/PointCloud2")}\n'
            '      message_count: 10225\n'
            '    - topic_metadata:\n'
            '        name: /livox/imu\n'
            '        type: sensor_msgs/msg/Imu\n'
            '      message_count: 40897\n')
        (bag / 'metadata.yaml').write_text(meta, encoding='utf-8')
        return bag

    def test_plan_defaults_replay_guards(self, tmp_path):
        bag = self._bag_with_duration(tmp_path)
        plan = _plan_for_bag(bag, tmp_path / 'o')
        assert plan['options']['bag_qos'] == 'best_effort'
        assert plan['options']['bag_qos_depth'] == 10
        assert plan['options']['read_ahead'] == 200
        assert plan['options']['progress_timeout'] == 60.0
        assert plan['runtime_config'] and plan['runtime_config'].endswith('genz_replay.yaml')
        # 204 s bag：watchdog 不再固定 300 s，而是 204*1.5+180
        assert abs(plan['watchdog_seconds'] - (204.0 * 1.5 + 180.0)) < 1.0

    def test_explicit_reliable_keeps_original_config(self, tmp_path):
        bag = self._bag_with_duration(tmp_path)
        plan = _plan_for_bag(bag, tmp_path / 'o', '--bag-qos', 'reliable', '--bag-qos-depth', '1000')
        assert plan['options']['bag_qos'] == 'reliable'
        assert plan['options']['bag_qos_depth'] == 1000
        assert plan['runtime_config'] is None

    def test_prepare_bag_runtime_config_overrides_qos(self, tmp_path):
        bag = self._bag_with_duration(tmp_path)
        plan = _plan_for_bag(bag, tmp_path / 'o')
        out = tmp_path / 'out'
        out.mkdir()
        args = argparse.Namespace(pgo=False, map_enabled=False, map_voxel=0.0)
        command = session_cli.prepare_bag_runtime_config(plan, out)
        target = Path(plan['runtime_config'])
        assert target.is_file()
        text = target.read_text(encoding='utf-8')
        assert 'qos_reliability: best_effort' in text
        assert 'qos_depth: 10' in text
        assert 'lidar_type: livox' in text
        idx = command.index('--config')
        assert command[idx + 1] == str(target)
        del args

    def test_progress_timeout_can_be_disabled(self, tmp_path):
        bag = self._bag_with_duration(tmp_path)
        plan = _plan_for_bag(bag, tmp_path / 'o', '--progress-timeout', '0')
        assert plan['options']['progress_timeout'] == 0.0
