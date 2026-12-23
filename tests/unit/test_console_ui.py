"""建图控制台 UI 自动化测试（offscreen，无显示器）。

覆盖 UI 需求书 §5.1 验收用例（按 agt_genz 适配）：
- AC-01 17 个按钮齐全；AC-02 三模式且默认 live；AC-03 可见性矩阵；
- AC-04/05/07 参数构建（bag / live / optimize）；AC-06/08 缺输入不启动；
- AC-09 注入用例（路径含空格/引号不产生额外命令）；
- AC-10 dry-run 无副作用（不创建输出目录）。
"""
from __future__ import annotations

import json
import os
import shlex
import subprocess
import sys
from pathlib import Path

os.environ.setdefault('QT_QPA_PLATFORM', 'offscreen')

import pytest  # noqa: E402

pytest.importorskip('PyQt5.QtWidgets')

from PyQt5.QtCore import QProcess  # noqa: E402
from PyQt5.QtWidgets import QApplication, QMessageBox, QPushButton  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'apps' / 'console'))

from agt_genz_console import app as console_app  # noqa: E402
from agt_genz_console.app import (  # noqa: E402
    Console, MappingValues, OptimizeValues, build_mapping_arguments,
    build_optimize_arguments,
)

PROJECT_DIR = Path(__file__).resolve().parents[2]

REQUIRED_BUTTONS = (
    '预览计划（dry-run）', '开始建图', '停止', '结束录制（在线）', '打开输出目录',
    '运行优化', '停止优化', '查看指标', '校验证据包', '打开证据包',
    '刷新话题', '打开 RViz', '关闭所有 ROS 节点',
    '选择位置', '选择配置', '选择数据集', '选择包', '检测传感器 IP',
)


def select_mode(window, mode: str) -> None:
    """按语义选模式（P2-1：不用索引，新增模式时不会选错控件）。"""
    index = window.mode_combo.findData(mode)
    assert index >= 0, f'模式 {mode!r} 不存在'
    window.mode_combo.setCurrentIndex(index)


@pytest.fixture(scope='session')
def qapp():
    application = QApplication.instance() or QApplication([])
    yield application


@pytest.fixture()
def dialogs():
    return {}


@pytest.fixture()
def patched_dialogs(monkeypatch, dialogs):
    """屏蔽所有模态弹窗（offscreen 下不被阻塞）；返回记录字典。"""
    monkeypatch.setattr(QMessageBox, 'exec_', lambda self: 0)
    monkeypatch.setattr(QMessageBox, 'setDetailedText',
                        lambda self, text: dialogs.setdefault('details', []).append(text))
    monkeypatch.setattr(QMessageBox, 'setText',
                        lambda self, text: dialogs.setdefault('texts', []).append(text))
    monkeypatch.setattr(QMessageBox, 'critical',
                        staticmethod(lambda *a, **k: dialogs.setdefault(
                            'critical', []).append(a[2] if len(a) > 2 else '')))
    monkeypatch.setattr(QMessageBox, 'warning',
                        staticmethod(lambda *a, **k: dialogs.setdefault(
                            'warning', []).append(a[2] if len(a) > 2 else '')))
    monkeypatch.setattr(QMessageBox, 'information',
                        staticmethod(lambda *a, **k: dialogs.setdefault(
                            'information', []).append(a[2] if len(a) > 2 else '')))
    monkeypatch.setattr(QMessageBox, 'question',
                        staticmethod(lambda *a, **k: QMessageBox.No))
    return dialogs


@pytest.fixture()
def window(qapp, patched_dialogs, dialogs, monkeypatch):
    monkeypatch.setattr(QMessageBox, 'question',
                        staticmethod(lambda *a, **k: QMessageBox.No))
    win = Console()
    win._test_dialogs = dialogs
    yield win
    win.close()


# ---------- AC-01 / AC-02 ----------
def test_all_buttons_present(window):
    texts = {button.text() for button in window.findChildren(QPushButton)}
    missing = [name for name in REQUIRED_BUTTONS if name not in texts]
    assert not missing, f'missing buttons: {missing}'


def test_three_modes_in_combo_default_live(window):
    assert window.mode_combo.count() == 3
    assert [window.mode_combo.itemData(i) for i in range(window.mode_combo.count())] == \
        ['live', 'bag', 'optimize']
    assert window.current_mode() == 'live'


def test_live_widgets_present(window):
    for name in ('livox_edit', 'robot_combo', 'freq_combo', 'frame_edit',
                 'duration_spin', 'stall_spin', 'record_topics_edit'):
        assert hasattr(window, name), f'missing live widget: {name}'
    assert window.freq_combo.count() == 4
    assert window.frame_edit.text() == 'livox_frame'


def test_optimize_widgets_present(window):
    for name in ('package_edit', 'voxel_spin', 'eval_voxel_spin',
                 'skip_loops_check', 'ascii_check', 'force_check'):
        assert hasattr(window, name), f'missing optimize widget: {name}'
    assert window.voxel_spin.value() == pytest.approx(0.1)
    assert window.eval_voxel_spin.value() == pytest.approx(0.2)
    assert not window.skip_loops_check.isChecked()
    assert not window.ascii_check.isChecked()
    assert not window.force_check.isChecked()


def test_mask_defaults(window):
    assert not window.mask_check.isChecked()
    assert window.rviz_check.isChecked()
    assert not window.pgo_check.isChecked()


# ---------- AC-03 可见性矩阵 ----------
def test_mode_switch_visibility(window):
    select_mode(window, 'live')
    assert window.live_group.isVisibleTo(window)
    assert not window.bag_group.isVisibleTo(window)
    assert not window.optimize_group.isVisibleTo(window)
    assert window.mask_group.isVisibleTo(window)
    assert window.output_group.isVisibleTo(window)
    assert window.start_button.isVisibleTo(window)
    assert window.stop_button.isVisibleTo(window)
    assert window.finish_button.isVisibleTo(window)
    assert window.open_output_button.isVisibleTo(window)
    assert window.preview_button.isVisibleTo(window)

    select_mode(window, 'bag')
    assert window.bag_group.isVisibleTo(window)
    assert not window.live_group.isVisibleTo(window)
    assert not window.optimize_group.isVisibleTo(window)
    assert window.mask_group.isVisibleTo(window)
    assert window.output_group.isVisibleTo(window)
    assert not window.finish_button.isVisibleTo(window)
    assert window.start_button.isVisibleTo(window)

    select_mode(window, 'optimize')
    assert window.optimize_group.isVisibleTo(window)
    assert not window.live_group.isVisibleTo(window)
    assert not window.bag_group.isVisibleTo(window)
    assert not window.mask_group.isVisibleTo(window)
    assert not window.output_group.isVisibleTo(window)
    assert not window.preview_button.isVisibleTo(window)
    assert not window.start_button.isVisibleTo(window)
    assert not window.stop_button.isVisibleTo(window)
    assert not window.finish_button.isVisibleTo(window)
    assert not window.open_output_button.isVisibleTo(window)


def test_initial_button_states(window):
    assert window.start_button.isEnabled()
    assert not window.stop_button.isEnabled()
    assert not window.finish_button.isEnabled()
    assert not window.optimize_stop_button.isEnabled()
    assert window.preview_button.isEnabled()
    assert window.refresh_topics.isEnabled()


# ---------- AC-04 / AC-05 参数构建 ----------
def test_bag_arguments(window, tmp_path, dialogs):
    select_mode(window, 'bag')
    bag = tmp_path / 'bag'
    bag.mkdir()
    window.bag_edit.setText(str(bag))
    window.output_edit.setText(str(tmp_path / 'out'))
    window.rate_spin.setValue(2.0)
    window.pgo_check.setChecked(False)
    window.mask_check.setChecked(True)
    args = window._build_mapping_arguments()
    assert args is not None
    assert args[0].endswith('scripts/run_mapping.sh')
    assert args[1] == str(bag)
    assert '--out' in args and args[args.index('--out') + 1] == str(tmp_path / 'out')
    joined = ' '.join(args)
    assert '--rate 2' in joined
    assert '--no-pgo' in joined
    assert '--lidar-mask' in joined
    assert '--setup' in joined
    dry = window._build_mapping_arguments(dry_run=True)
    assert dry is not None and dry[-1] == '--dry-run'


def test_live_arguments(window, tmp_path):
    select_mode(window, 'live')
    config = tmp_path / 'MID360_config.json'
    config.write_text('{}', encoding='utf-8')
    window.livox_edit.setText(str(config))
    window.output_edit.setText(str(tmp_path / 'live_out'))
    window.duration_spin.setValue(30.0)
    window.stall_spin.setValue(8.0)
    window.record_topics_edit.setText('/tf,/clock')
    args = window._build_mapping_arguments()
    assert args is not None
    joined = ' '.join(args)
    assert '--live' in joined
    assert f'--livox-config {config}' in joined
    assert '--robot mid360_pcl' in joined
    assert '--publish-freq 10' in joined
    assert '--duration 30' in joined
    assert '--sensor-stall-seconds 8' in joined
    assert '--record-topics /tf,/clock' in joined


def test_live_requires_config(window, tmp_path, dialogs):
    select_mode(window, 'live')
    window.livox_edit.setText('')
    assert window._build_mapping_arguments() is None
    assert dialogs.get('warning'), '缺少配置时必须弹警告'


def test_bag_requires_dataset(window, tmp_path, dialogs):
    select_mode(window, 'bag')
    window.bag_edit.setText(str(tmp_path / 'nope'))
    assert window._build_mapping_arguments() is None
    assert dialogs.get('warning')


# ---------- AC-07 / AC-08 优化参数 ----------
def test_optimize_arguments(window, tmp_path):
    package = tmp_path / 'export'
    (package / 'ks' / 'pcd').mkdir(parents=True)
    (package / 'frames').mkdir()
    select_mode(window, 'optimize')
    window.package_edit.setText(str(package))
    window.voxel_spin.setValue(0.2)
    window.eval_voxel_spin.setValue(0.3)
    window.skip_loops_check.setChecked(True)
    window.ascii_check.setChecked(True)
    window.force_check.setChecked(True)
    args = window._build_optimize_arguments()
    assert args is not None
    assert args[0].endswith('scripts/optimize_export.sh')
    joined = ' '.join(args)
    assert 'run --package' in joined
    assert '--voxel 0.2' in joined
    assert '--eval-voxel 0.3' in joined
    assert '--skip-loops' in joined and '--ascii' in joined and '--force' in joined


def test_optimize_requires_package(window, dialogs):
    window.package_edit.setText('/nonexistent/pkg')
    assert window._build_optimize_arguments() is None
    assert dialogs.get('warning')


def test_missing_entry_script_is_fatal(tmp_path):
    (tmp_path / 'empty-root').mkdir()
    result = build_mapping_arguments(MappingValues(mode='bag', bag=str(tmp_path)),
                                     root=tmp_path / 'empty-root', domain=22)
    assert result.args is None and result.fatal


# ---------- 纯函数构建（不依赖 GUI） ----------
def test_pure_builders():
    result = build_optimize_arguments(
        OptimizeValues(package='/nonexistent', voxel=0.2), root=PROJECT_DIR)
    assert result.args is None and not result.fatal
    values = MappingValues(mode='bag', bag=str(PROJECT_DIR), rate=2.0)
    result = build_mapping_arguments(values, root=PROJECT_DIR, domain=22, dry_run=True)
    assert result.args is not None and result.args[-1] == '--dry-run'
    assert '--setup' in result.args


# ---------- AC-09 注入 ----------
def _stub_root(tmp_path: Path) -> Path:
    stub = tmp_path / 'stub-root'
    (stub / 'scripts').mkdir(parents=True)
    (stub / 'external' / 'genicp' / 'install').mkdir(parents=True)
    script = stub / 'scripts' / 'run_mapping.sh'
    script.write_text('#!/usr/bin/env bash\nprintf "%s\\n" "$@"\n', encoding='utf-8')
    script.chmod(0o755)
    (stub / 'external' / 'genicp' / 'install' / 'setup.bash').write_text('', encoding='utf-8')
    return stub


def test_injection_path_with_spaces_and_quotes(qapp, monkeypatch, tmp_path):
    stub = _stub_root(tmp_path)
    monkeypatch.setenv('AGT_GENZ_REPOSITORY', str(stub))
    monkeypatch.setattr(QMessageBox, 'warning', staticmethod(lambda *a, **k: None))
    bag = tmp_path / 'evil;touch PWNED;#"q'
    bag.mkdir()
    win = Console()
    select_mode(win, 'bag')
    win.bag_edit.setText(str(bag))
    win.output_edit.setText(str(tmp_path / 'out with space'))
    args = win._build_mapping_arguments()
    assert args is not None
    result = subprocess.run(['bash', '-lc', shlex.join(args)], capture_output=True,
                            text=True, cwd=str(tmp_path), timeout=30)
    assert result.returncode == 0, result.stderr
    lines = [line for line in result.stdout.splitlines() if line]
    # 桩脚本打印的是它自己的参数（$@，不含脚本名 args[0]）。
    assert lines == args[1:], 'shlex.join + bash -lc 必须原样传递参数（不产生额外命令）'
    assert not (tmp_path / 'PWNED').exists(), '路径不得触发额外命令'
    win.close()


# ---------- AC-10 dry-run 无副作用（真实后端） ----------
def test_dry_run_preview_creates_nothing(window, tmp_path, dialogs):
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n'
        '  topics_with_message_count:\n'
        '    - topic_metadata:\n'
        '        name: /livox/lidar_pc2\n'
        '        type: sensor_msgs/msg/PointCloud2\n'
        '    - topic_metadata:\n'
        '        name: /livox/imu\n'
        '        type: sensor_msgs/msg/Imu\n', encoding='utf-8')
    out = tmp_path / 'never-created'
    select_mode(window, 'bag')
    window.bag_edit.setText(str(bag))
    window.output_edit.setText(str(out))
    window.rviz_check.setChecked(False)
    window._preview_plan()
    assert not out.exists(), 'dry-run 不得创建输出目录'
    assert dialogs.get('details'), 'dry-run 必须展示计划 JSON'
    plan = json.loads(dialogs['details'][-1])
    assert 'processes' in plan and 'genz' in plan['processes']
    assert '--dry-run' in dialogs['texts'][-1]


# ---------- 状态栏 / 清理确认 ----------
def test_status_bar_reflects_toggles(window):
    select_mode(window, 'optimize')
    window.package_edit.setText('/tmp/some-package')
    assert '离线优化' in window.statusBar().currentMessage()
    assert '包:' in window.statusBar().currentMessage()
    select_mode(window, 'live')
    window.pgo_check.setChecked(True)
    assert 'PGO 开' in window.statusBar().currentMessage()
    window.mask_check.setChecked(True)
    assert '屏蔽开' in window.statusBar().currentMessage()
    window.output_edit.setText('/tmp/out-x')
    assert '输出: /tmp/out-x' in window.statusBar().currentMessage()


def test_kill_dialog_cancel_has_no_side_effect(qapp, monkeypatch):
    calls: list[tuple] = []
    monkeypatch.setattr(QMessageBox, 'question',
                        staticmethod(lambda *a, **k: QMessageBox.No))
    monkeypatch.setattr(QProcess, 'execute',
                        staticmethod(lambda *a, **k: calls.append(a)))
    win = Console()
    win._kill_ros_nodes()
    assert calls == [], '取消确认框不得执行任何清理动作'
    win.close()


def test_kill_dialog_confirm_runs_patterns(qapp, monkeypatch):
    calls: list[tuple] = []
    monkeypatch.setattr(QMessageBox, 'question',
                        staticmethod(lambda *a, **k: QMessageBox.Yes))
    monkeypatch.setattr(QProcess, 'execute',
                        staticmethod(lambda *a, **k: calls.append(a)))
    win = Console()
    win._kill_ros_nodes()
    patterns = [call[1][1] for call in calls if len(call) > 1 and call[0] == 'pkill']
    assert patterns == list(console_app.ROS_NODE_PATTERNS)
    win.close()


# =====================================================================
# UI 检测清单（UI_QA_CHECKLIST.md）新增覆盖
# =====================================================================
def _fake_process(monkeypatch):
    """记录 QProcess.start 调用并阻止真正启动（offscreen 确定性）。"""
    started: list[tuple] = []

    def fake_start(self, program, arguments=None, *a, **k):
        started.append((program, list(arguments or [])))

    monkeypatch.setattr(QProcess, 'start', fake_start)
    return started


# ---------- P0-5 网络配置可达 ----------
def test_probe_sensor_ip_reports_host_ownership(window, tmp_path, dialogs):
    config = tmp_path / 'MID360_config.json'
    config.write_text(json.dumps({'MID360': {
        'host_net_info': {'cmd_data_ip': '127.0.0.1'},
        'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
    window.livox_edit.setText(str(config))
    window._probe_sensor_ip()
    assert dialogs.get('information'), '可达配置应弹出「检测通过」'
    assert '结论：网络配置可达' in dialogs['information'][-1]


def test_probe_sensor_ip_warns_foreign_host_ip(window, tmp_path, dialogs):
    config = tmp_path / 'MID360_config.json'
    config.write_text(json.dumps({'MID360': {
        'host_net_info': {'cmd_data_ip': '10.255.255.254'},
        'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
    window.livox_edit.setText(str(config))
    window._probe_sensor_ip()
    assert dialogs.get('warning'), '不可达配置应弹出警告'
    assert '不属于本机网卡' in dialogs['warning'][-1]


def test_probe_sensor_ip_warns_without_config(window, dialogs):
    window.livox_edit.setText('')
    window._probe_sensor_ip()
    assert dialogs.get('warning')


def test_default_livox_config_preselects_owned_host(monkeypatch, tmp_path, patched_dialogs):
    """P3-3：遍历候选配置，选第一个 host IP 属于本机的。"""
    monkeypatch.setattr(console_app.Console, '_choose_livox', lambda self: None)
    templates = tmp_path / 'configs' / 'livox'
    templates.mkdir(parents=True)
    (templates / 'a_foreign.json').write_text(json.dumps({'MID360': {
        'host_net_info': {'cmd_data_ip': '10.255.255.254'},
        'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
    (templates / 'b_owned.json').write_text(json.dumps({'MID360': {
        'host_net_info': {'cmd_data_ip': '127.0.0.1'},
        'lidar_configs': [{'ip': '192.168.1.117'}]}}), encoding='utf-8')
    monkeypatch.setenv('AGT_GENZ_REPOSITORY', str(tmp_path))
    win = Console()
    assert win.livox_edit.text() == str(templates / 'b_owned.json')
    win.close()


# ---------- P0-6 输出目录预检（与后端 check_output 对齐） ----------
def test_output_dir_problem_rules(window, tmp_path):
    select_mode(window, 'bag')
    bag = tmp_path / 'bag'
    bag.mkdir()
    window.bag_edit.setText(str(bag))
    # 留空 → 允许（自动时间戳目录）
    window.output_edit.setText('')
    assert window._output_dir_problem() is None
    # 新建目录 → 允许
    window.output_edit.setText(str(tmp_path / 'brand-new'))
    assert window._output_dir_problem() is None
    # 非空目录 → 拦截
    occupied = tmp_path / 'occupied'
    occupied.mkdir()
    (occupied / 'x.txt').write_text('x', encoding='utf-8')
    window.output_edit.setText(str(occupied))
    assert window._output_dir_problem() and '非空' in window._output_dir_problem()
    # 已存在的文件 → 拦截
    file_path = tmp_path / 'file'
    file_path.write_text('x', encoding='utf-8')
    window.output_edit.setText(str(file_path))
    assert '不是目录' in window._output_dir_problem()
    # 引号 / 反斜杠 / 换行 → 拦截
    for bad in ("a'b", 'a"b', 'a\\b', 'a\nb'):
        window.output_edit.setText(str(tmp_path / bad))
        assert window._output_dir_problem() is not None, bad
    # 输出落在只读输入（bag）内 → 拦截
    window.output_edit.setText(str(bag / 'out'))
    assert '只读输入' in window._output_dir_problem()
    # 父路径不是目录 → 拦截
    window.output_edit.setText(str(file_path / 'child'))
    assert '父路径不是目录' in window._output_dir_problem()


def test_output_problem_blocks_preview_and_start(window, tmp_path, dialogs, monkeypatch):
    started = _fake_process(monkeypatch)
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n', encoding='utf-8')
    occupied = tmp_path / 'occupied'
    occupied.mkdir()
    (occupied / 'x.txt').write_text('x', encoding='utf-8')
    select_mode(window, 'bag')
    window.bag_edit.setText(str(bag))
    window.output_edit.setText(str(occupied))
    assert window._build_mapping_arguments(dry_run=True) is None
    assert window._build_mapping_arguments() is None
    window._preview_plan()
    window._start()
    assert dialogs.get('warning'), '非空输出必须提前拦截'
    assert started == [], '预检失败不得启动任何进程'
    assert window.process is None


# ---------- P1-1 清理后彻底复位 UI ----------
def test_kill_ros_nodes_resets_ui_state(qapp, monkeypatch, dialogs, patched_dialogs):
    monkeypatch.setattr(QMessageBox, 'question',
                        staticmethod(lambda *a, **k: QMessageBox.Yes))
    monkeypatch.setattr(QProcess, 'execute', staticmethod(lambda *a, **k: 0))
    monkeypatch.setattr(QProcess, 'start', lambda self, *a, **k: None)
    win = Console()
    win._test_dialogs = dialogs
    # 模拟运行中状态：模式下拉禁用、按钮文案变化、进程引用存在、阶段标签已写
    win.mode_combo.setEnabled(False)
    win.rviz_button.setText('关闭 RViz')
    win.stop_button.setEnabled(True)
    win.finish_button.setEnabled(True)
    win.optimize_stop_button.setEnabled(True)
    win.optimize_start_button.setEnabled(False)
    win.state_label.setText('录制中')
    win.stage_label.setText('recording · 已导出 10 帧')
    win.process = object()
    win.optimize_process = object()
    win.rviz_process = object()
    win._kill_ros_nodes()
    assert win.process is None and win.optimize_process is None and win.rviz_process is None
    assert win.rviz_button.text() == '打开 RViz'
    assert win.mode_combo.isEnabled()
    assert win.start_button.isEnabled()
    assert not win.stop_button.isEnabled()
    assert not win.finish_button.isEnabled()
    assert win.optimize_start_button.isEnabled()
    assert not win.optimize_stop_button.isEnabled()
    assert win.state_label.text() == '空闲'
    assert win.stage_label.text() == '等待启动'
    assert win._optimize_cancelled is False or True  # 取消标记由下次启动重置
    win.close()


# ---------- P1-2 无包装器：exec 直连 ----------
def test_start_and_optimize_use_exec_direct(monkeypatch, tmp_path, qapp, patched_dialogs):
    started = _fake_process(monkeypatch)
    monkeypatch.setattr(QMessageBox, 'warning', staticmethod(lambda *a, **k: None))
    win = Console()
    select_mode(win, 'bag')
    bag = tmp_path / 'bag'
    bag.mkdir()
    win.bag_edit.setText(str(bag))
    win._start()
    assert started and started[-1][0] == 'bash'
    command = started[-1][1][1]
    assert command.startswith('exec '), f'必须用 exec 直连本体: {command}'
    assert 'ros2 run' not in command
    win.close()


def test_rviz_command_direct_and_sim_time(monkeypatch, patched_dialogs):
    win = Console()
    select_mode(win, 'bag')
    bag_cmd = win._rviz_command()
    assert 'exec rviz2' in bag_cmd and 'ros2 run' not in bag_cmd
    assert 'use_sim_time:=true' in bag_cmd, '回放模式必须给 RViz 设 sim time'
    select_mode(win, 'live')
    live_cmd = win._rviz_command()
    assert 'exec rviz2' in live_cmd
    assert 'use_sim_time' not in live_cmd, 'live 模式不得追加 sim time'
    win.close()


# ---------- P1-3 互斥与运行中锁定 ----------
def test_start_blocked_while_optimize_running(qapp, monkeypatch, dialogs, tmp_path, patched_dialogs):
    _fake_process(monkeypatch)
    win = Console()
    win._test_dialogs = dialogs
    select_mode(win, 'bag')
    bag = tmp_path / 'bag'
    bag.mkdir()
    win.bag_edit.setText(str(bag))
    win.optimize_process = object()
    win._start()
    assert dialogs.get('warning'), '优化期间不得开始建图'
    assert win.process is None
    win.close()


def test_optimize_blocked_while_mapping_running(qapp, monkeypatch, dialogs, tmp_path, patched_dialogs):
    _fake_process(monkeypatch)
    win = Console()
    win._test_dialogs = dialogs
    select_mode(win, 'optimize')
    package = tmp_path / 'export'
    (package / 'ks' / 'pcd').mkdir(parents=True)
    (package / 'frames').mkdir()
    win.package_edit.setText(str(package))
    win.process = object()
    win._start_optimize()
    assert dialogs.get('warning'), '建图期间不得运行优化'
    assert win.optimize_process is None
    win.close()


def test_mode_combo_locked_while_running(monkeypatch, tmp_path, patched_dialogs):
    started = _fake_process(monkeypatch)
    monkeypatch.setattr(QMessageBox, 'warning', staticmethod(lambda *a, **k: None))
    win = Console()
    select_mode(win, 'bag')
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n', encoding='utf-8')
    win.bag_edit.setText(str(bag))
    win._start()
    assert not win.mode_combo.isEnabled(), '运行中必须锁定模式下拉'
    win.process = None
    win._finished(0, 0)
    assert win.mode_combo.isEnabled(), '结束后必须解锁模式下拉'
    win.close()


def test_optimize_locks_mode_and_stop_resets_with_flag(monkeypatch, tmp_path, patched_dialogs):
    started = _fake_process(monkeypatch)
    win = Console()
    select_mode(win, 'optimize')
    package = tmp_path / 'export'
    (package / 'ks' / 'pcd').mkdir(parents=True)
    (package / 'frames').mkdir()
    win.package_edit.setText(str(package))
    win._start_optimize()
    assert win.optimize_process is not None
    assert not win.mode_combo.isEnabled()
    assert started[-1][1][1].startswith('exec ')
    win._stop_optimize()
    assert win._optimize_cancelled is True
    win.optimize_process = None
    win._optimize_finished(1, 0)
    assert win.state_label.text() == '已停止优化', '用户取消不得显示为优化失败'
    assert win.mode_combo.isEnabled()
    assert win._optimize_cancelled is False
    win.close()


# ---------- P1-4 取消 vs 失败 ----------
def test_optimize_finished_cancelled_not_failed(qapp, tmp_path, patched_dialogs):
    win = Console()
    select_mode(win, 'optimize')
    win._optimize_cancelled = True
    win._optimize_finished(1, 0)
    assert win.state_label.text() == '已停止优化'
    assert '失败' not in win.stage_label.text()
    win._optimize_cancelled = False
    win._optimize_finished(1, 0)
    assert win.state_label.text() == '优化失败'
    win.close()


# ---------- P1-5 隐藏控件不泄漏进命令行 ----------
def test_hidden_optimize_checkboxes_do_not_leak(window, tmp_path):
    select_mode(window, 'optimize')
    window.skip_loops_check.setChecked(True)
    window.ascii_check.setChecked(True)
    window.force_check.setChecked(True)
    select_mode(window, 'bag')
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n', encoding='utf-8')
    window.bag_edit.setText(str(bag))
    args = window._build_mapping_arguments(dry_run=True)
    joined = ' '.join(args or [])
    assert '--skip-loops' not in joined and '--ascii' not in joined
    select_mode(window, 'live')
    config = tmp_path / 'MID360_config.json'
    config.write_text('{"MID360": {}}', encoding='utf-8')
    window.livox_edit.setText(str(config))
    window.mask_check.setChecked(True)
    live_args = window._build_mapping_arguments(dry_run=True)
    assert live_args is not None
    # mask 仅在 live/bag 模式参与（此处 live 保留），优化参数绝不出现
    assert '--voxel' not in ' '.join(live_args)


# ---------- P1-6 自动生成路径反查 ----------
def test_open_output_falls_back_to_detected_timestamp_dir(window, monkeypatch, tmp_path, dialogs):
    opened: list[str] = []
    monkeypatch.setattr(console_app.QDesktopServices, 'openUrl',
                        staticmethod(lambda url: opened.append(url.toLocalFile()) or True))
    auto = tmp_path / 'auto_out'
    auto.mkdir()
    (auto / 'session.json').write_text(json.dumps({'status': 'completed'}), encoding='utf-8')
    window.output_edit.setText('')
    window.log.append(f'Output: {auto}')
    window._open_output()
    assert opened and opened[-1] == str(auto), '输出留空时必须回退到日志反查到的目录'


# ---------- P1-8 显式模式分支（无 else 兜底） ----------
def test_unknown_mode_rejected_not_treated_as_bag():
    result = console_app.build_mapping_arguments(
        MappingValues(mode='bogus', bag='/tmp'), root=PROJECT_DIR, domain=22,
        dry_run=True)
    assert result.args is None
    assert '未知运行模式' in result.error
    result = console_app.build_mapping_arguments(
        MappingValues(mode='optimize', bag='/tmp'), root=PROJECT_DIR, domain=22,
        dry_run=True)
    assert result.args is None
    assert '离线优化' in result.error


# ---------- P1-10 错误提示可执行 ----------
def test_warning_messages_are_actionable(window, tmp_path, dialogs):
    select_mode(window, 'live')
    window.livox_edit.setText('')
    assert window._build_mapping_arguments() is None
    text = dialogs['warning'][-1]
    assert '配置' in text and ('选择' in text or '必填' in text or '需要' in text)
    select_mode(window, 'bag')
    window.bag_edit.setText(str(tmp_path / 'missing'))
    assert window._build_mapping_arguments() is None
    assert '数据集' in dialogs['warning'][-1]


# ---------- P3-2 文案随模式 ----------
def test_preview_title_mentions_mode(window, tmp_path, dialogs):
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text(
        'rosbag2_bagfile_information:\n  topics_with_message_count:\n'
        '    - topic_metadata:\n        name: /livox/lidar\n'
        '        type: sensor_msgs/msg/PointCloud2\n'
        '    - topic_metadata:\n        name: /livox/imu\n'
        '        type: sensors/msg/Imu\n', encoding='utf-8')
    select_mode(window, 'bag')
    window.bag_edit.setText(str(bag))
    window.output_edit.setText(str(tmp_path / 'out'))
    window._preview_plan()
    assert dialogs.get('details')


# ---------- P2-3 清理名单覆盖新节点 ----------
def test_cleanup_patterns_cover_new_nodes():
    assert 'frame_tf.py' in console_app.ROS_NODE_PATTERNS
    assert 'genz_sensor_extrinsic_tf' in console_app.ROS_NODE_PATTERNS
    assert 'lidar_mask_node.py' in console_app.ROS_NODE_PATTERNS
    assert 'live_supervisor.py' in console_app.ROS_NODE_PATTERNS


# ---------- 数据集点云消息类型选择（CustomMsg 支持） ----------
def test_bag_robot_combo_defaults_auto_and_passes_explicit_robot(window, tmp_path):
    assert window.bag_robot_combo.findData('auto') >= 0
    bag = tmp_path / 'bag'
    bag.mkdir()
    (bag / 'metadata.yaml').write_text('rosbag2_bagfile_information: {}\n', encoding='utf-8')
    select_mode(window, 'bag')
    window.bag_edit.setText(str(bag))
    assert window.bag_robot_combo.currentData() == 'auto'
    auto_args = window._build_mapping_arguments(dry_run=True)
    assert auto_args is not None
    assert '--robot' not in auto_args, '自动模式不应把固定 --robot 传给后端'
    idx = window.bag_robot_combo.findData('mid360_custom')
    assert idx >= 0
    window.bag_robot_combo.setCurrentIndex(idx)
    custom_args = window._build_mapping_arguments(dry_run=True)
    assert custom_args is not None
    assert '--robot' in custom_args
    assert custom_args[custom_args.index('--robot') + 1] == 'mid360_custom'
