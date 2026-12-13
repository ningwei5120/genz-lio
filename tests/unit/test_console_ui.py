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
    '选择位置', '选择配置', '选择数据集', '选择包',
)


@pytest.fixture(scope='session')
def qapp():
    application = QApplication.instance() or QApplication([])
    yield application


@pytest.fixture()
def dialogs():
    return {}


@pytest.fixture()
def window(qapp, monkeypatch, dialogs):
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
    window.mode_combo.setCurrentIndex(0)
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

    window.mode_combo.setCurrentIndex(1)
    assert window.bag_group.isVisibleTo(window)
    assert not window.live_group.isVisibleTo(window)
    assert not window.optimize_group.isVisibleTo(window)
    assert window.mask_group.isVisibleTo(window)
    assert window.output_group.isVisibleTo(window)
    assert not window.finish_button.isVisibleTo(window)
    assert window.start_button.isVisibleTo(window)

    window.mode_combo.setCurrentIndex(2)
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
    window.mode_combo.setCurrentIndex(1)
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
    window.mode_combo.setCurrentIndex(0)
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
    window.mode_combo.setCurrentIndex(0)
    window.livox_edit.setText('')
    assert window._build_mapping_arguments() is None
    assert dialogs.get('warning'), '缺少配置时必须弹警告'


def test_bag_requires_dataset(window, tmp_path, dialogs):
    window.mode_combo.setCurrentIndex(1)
    window.bag_edit.setText(str(tmp_path / 'nope'))
    assert window._build_mapping_arguments() is None
    assert dialogs.get('warning')


# ---------- AC-07 / AC-08 优化参数 ----------
def test_optimize_arguments(window, tmp_path):
    package = tmp_path / 'export'
    (package / 'ks' / 'pcd').mkdir(parents=True)
    (package / 'frames').mkdir()
    window.mode_combo.setCurrentIndex(2)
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
    win.mode_combo.setCurrentIndex(1)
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
    window.mode_combo.setCurrentIndex(1)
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
    window.mode_combo.setCurrentIndex(2)
    window.package_edit.setText('/tmp/some-package')
    assert '离线优化' in window.statusBar().currentMessage()
    assert '包:' in window.statusBar().currentMessage()
    window.mode_combo.setCurrentIndex(0)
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
