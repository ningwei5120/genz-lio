"""AGT GenZ Console：GenZ-LIO 建图/优化控制台（PyQt5 薄前端）。

三种模式的操作界面，覆盖项目全部手动流程：
1. 在线传感器建图（live）：Livox 驱动 + raw_bag 录制 + GenZ-LIO；结束采集走
   /mapping/session/finish 服务（domain 22）。
2. 数据集建图（bag）：rosbag2 回放 → GenZ-LIO → export_genz + 关键帧选择。
3. 离线优化（optimize）：export_genz → loops/PGO/BA/重建/评估证据包。

本窗口只是已验证 CLI 管线（scripts/run_mapping.sh / scripts/optimize_export.sh）的
薄前端：不实现算法、不绕过前置检查、不伪造成功；命令构建为不依赖 GUI 的纯函数。
"""
from __future__ import annotations

import json
import os
import re
import shlex
import signal
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path

from PyQt5.QtCore import QProcess, QProcessEnvironment, Qt, QTimer, QUrl
from PyQt5.QtGui import QDesktopServices
from PyQt5.QtWidgets import (
    QApplication, QCheckBox, QComboBox, QDoubleSpinBox, QFileDialog, QGridLayout,
    QGroupBox, QHBoxLayout, QLabel, QLineEdit, QListWidget, QListWidgetItem,
    QMainWindow, QMessageBox, QPushButton, QScrollArea, QSplitter, QTextEdit,
    QVBoxLayout, QWidget,
)

STYLE = """
QMainWindow, QWidget { background: #141821; color: #d8dee9; }
QScrollArea { border: none; }
QGroupBox {
  background: #1b2029; border: 1px solid #2c3440; border-radius: 10px;
  margin-top: 14px; padding: 14px 10px 10px 10px; font-weight: 600;
}
QGroupBox::title { subcontrol-origin: margin; left: 12px; padding: 0 6px; color: #7aa2f7; }
QLabel { font-size: 13px; }
QLabel#title { font-size: 20px; font-weight: 700; color: #7aa2f7; }
QLabel#subtitle { color: #6b7486; font-size: 12px; }
QLabel#state { padding: 4px 10px; border-radius: 6px; background: #223042; color: #9ece6a; font-weight: 600; }
QLineEdit, QComboBox, QDoubleSpinBox {
  background: #0f131a; border: 1px solid #2c3440; border-radius: 6px;
  padding: 6px 8px; selection-background-color: #3d59a1;
}
QLineEdit:focus, QComboBox:focus, QDoubleSpinBox:focus { border-color: #7aa2f7; }
QPushButton {
  background: #2c3440; border: 1px solid #36415a; border-radius: 8px;
  padding: 8px 16px; font-weight: 600;
}
QPushButton:hover { background: #36415a; }
QPushButton:disabled { color: #5c6472; background: #1b2029; }
QPushButton#start { background: #2a4a35; border-color: #3f7a51; color: #9ece6a; }
QPushButton#start:hover { background: #356045; }
QPushButton#start:disabled { background: #1f2a24; color: #4a5a50; }
QPushButton#stop { background: #4a2a2f; border-color: #7a3f48; color: #f7768e; }
QPushButton#stop:hover { background: #603540; }
QPushButton#stop:disabled { background: #2a1f22; color: #5a4a4e; }
QPushButton#danger { background: #3a2a1f; border-color: #7a5a3f; color: #e0af68; }
QPushButton#danger:hover { background: #4a3828; }
QPushButton#accent { background: #22304a; border-color: #3d5a8a; color: #7aa2f7; }
QPushButton#accent:hover { background: #2c3e60; }
QListWidget { background: #0f131a; border: 1px solid #2c3440; border-radius: 6px; }
QListWidget::item { padding: 4px; }
QTextEdit { background: #0f131a; border: 1px solid #2c3440; border-radius: 6px; font-family: monospace; }
QCheckBox { spacing: 8px; }
QCheckBox::indicator { width: 16px; height: 16px; border-radius: 4px; border: 1px solid #36415a; background: #0f131a; }
QCheckBox::indicator:checked { background: #7aa2f7; border-color: #7aa2f7; }
QSplitter::handle { background: #2c3440; width: 4px; }
"""

# 本软件相关进程（清理按钮使用；均带独立 ROS domain，不触碰机器人运行时域）。
ROS_NODE_PATTERNS = (
    'run_mapping.sh', 'pipeline.mapping.session_cli', 'run_genz.sh',
    'genz_lio_node', 'ros2 launch genz_lio', 'lidar_mask_node.py',
    'live_supervisor.py', 'livox_ros_driver2_node', 'ros2 launch mid360_bringup',
    'rosbag2_player', 'ros2 bag play', 'ros2 bag record', 'rviz2',
    'frame_tf.py', 'genz_sensor_extrinsic_tf',
)

FINISH_SERVICE = '/mapping/session/finish'
ROS_DOMAIN = int(os.environ.get('AGT_GENZ_ROS_DOMAIN', '22'))
TERMINAL_SESSION_STATUSES = ('completed', 'failed', 'cancelled')


def _pid_alive(pid: int) -> bool:
    """会话进程是否仍存活（用于识别被强杀后残留的“回放中”僵尸状态）。"""
    try:
        os.kill(int(pid), 0)
        return True
    except ProcessLookupError:
        return False
    except (PermissionError, OSError):
        return True


def repository_root() -> Path:
    env = os.environ.get('AGT_GENZ_REPOSITORY')
    if env:
        return Path(env).resolve()
    return Path(__file__).resolve().parents[3]


def setup_script(root: Path) -> str:
    return str(root / 'external' / 'genicp' / 'install' / 'setup.bash')


def sensor_overlay(root: Path) -> Path:
    return root / 'external' / 'livox_ros_driver2' / 'install' / 'setup.bash'


def rviz_config(root: Path) -> Path:
    return root / 'pipeline' / 'mapping' / 'rviz' / 'genz_lio_ros2.rviz'


def livox_default_templates(root: Path) -> Path:
    return root / 'configs' / 'livox'


def _load_live_source_module():
    """延迟导入在线网络检查模块（不依赖 ROS）。"""
    mapping_dir = Path(__file__).resolve().parents[3] / 'pipeline' / 'mapping'
    if str(mapping_dir) not in sys.path:
        sys.path.insert(0, str(mapping_dir))
    import live_source  # noqa: WPS433
    return live_source


def mapping_cli(root: Path) -> Path:
    return root / 'scripts' / 'run_mapping.sh'


def optimize_cli(root: Path) -> Path:
    return root / 'scripts' / 'optimize_export.sh'


# ---------------------------------------------------------------------------
# 纯函数命令构建（不依赖 GUI，可单测）
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class MappingValues:
    mode: str = 'live'
    output: str = ''
    bag: str = ''
    rate: float = 1.0
    livox_config: str = ''
    robot: str = 'mid360_pcl'
    bag_robot: str = 'auto'  # bag 模式：auto=按消息类型自动识别；也可显式指定
    publish_freq: float = 10.0
    frame_id: str = 'livox_frame'
    duration: float = 0.0
    stall: float = 0.0
    record_topics: str = ''
    rviz: bool = True
    pgo: bool = False
    mask: tuple[float, ...] | None = None


@dataclass(frozen=True)
class OptimizeValues:
    package: str = ''
    voxel: float = 0.1
    eval_voxel: float = 0.2
    skip_loops: bool = False
    ascii: bool = False
    force: bool = False


@dataclass(frozen=True)
class BuildResult:
    args: list[str] | None
    error: str | None = None
    fatal: bool = False  # True → 错误框（入口脚本缺失）；False → 警告框（输入无效）


def _g(value: float) -> str:
    return f'{value:g}'


def build_mapping_arguments(values: MappingValues, *, root: Path, domain: int,
                            dry_run: bool = False) -> BuildResult:
    script = mapping_cli(root)
    if not script.is_file():
        return BuildResult(None, f'找不到启动脚本：{script}', fatal=True)
    if values.mode == 'live':
        config = values.livox_config.strip()
        if not config or not Path(config).is_file():
            return BuildResult(None, '在线模式需要先选择 Livox MID360 配置 JSON。')
        args = [str(script), '--live']
        if values.output.strip():
            args += ['--out', values.output.strip()]
        args += ['--livox-config', config,
                 '--robot', values.robot,
                 '--publish-freq', _g(values.publish_freq),
                 '--frame-id', values.frame_id.strip() or 'livox_frame',
                 '--duration', _g(values.duration),
                 '--sensor-stall-seconds', _g(values.stall)]
        topics = values.record_topics.strip()
        if topics:
            args += ['--record-topics', topics]
    elif values.mode == 'bag':
        bag = values.bag.strip()
        if not bag or not Path(bag).is_dir():
            return BuildResult(None, '请先选择数据集目录（包含 metadata.yaml）。')
        args = [str(script), bag]
        if values.output.strip():
            args += ['--out', values.output.strip()]
        args += ['--rate', _g(values.rate)]
        if values.bag_robot and values.bag_robot != 'auto':
            args += ['--robot', values.bag_robot]
    elif values.mode == 'optimize':
        return BuildResult(None, '离线优化不是建图模式；请切到「离线优化」并运行优化。')
    else:
        return BuildResult(None, f'未知运行模式：{values.mode!r}（可选 live / bag / optimize）。')
    args += ['--setup', setup_script(root), '--domain-id', str(domain)]
    args += ['--rviz' if values.rviz else '--no-rviz']
    args += ['--pgo' if values.pgo else '--no-pgo']
    if values.mode in ('live', 'bag') and values.mask is not None:
        # 值以负号开头（如 -40,40,...）时 argparse 会误判为选项，故用等号形式传递。
        args.append('--lidar-mask=' + ','.join(_g(v) for v in values.mask))
    if dry_run:
        args.append('--dry-run')
    return BuildResult(args)


def build_optimize_arguments(values: OptimizeValues, *, root: Path) -> BuildResult:
    script = optimize_cli(root)
    if not script.is_file():
        return BuildResult(None, f'找不到优化脚本：{script}', fatal=True)
    package = values.package.strip()
    if not package:
        return BuildResult(None, '请先选择导出目录（含 frames/ 与 ks/）。')
    if not (Path(package) / 'ks' / 'pcd').is_dir():
        return BuildResult(None, '请先选择有效的导出目录（含 frames/ 与 ks/；'
                                  'ks 由建图会话自动生成）。')
    args = [str(script), 'run', '--package', package,
            '--voxel', _g(values.voxel), '--eval-voxel', _g(values.eval_voxel)]
    if values.skip_loops:
        args.append('--skip-loops')
    if values.ascii:
        args.append('--ascii')
    if values.force:
        args.append('--force')
    return BuildResult(args)


class MaskPreview(QWidget):
    """Small top-down sketch of the suppressed azimuth/range window."""

    def __init__(self):
        super().__init__()
        self.setMinimumSize(160, 160)
        self.window = {'azimuth_min': -40.0, 'azimuth_max': 40.0,
                       'range_max': 3.0, 'enabled': True}

    def set_window(self, window, enabled):
        self.window = dict(window)
        self.window['enabled'] = enabled
        self.update()

    def paintEvent(self, _event):
        from PyQt5.QtGui import QColor, QPainter, QPen
        from PyQt5.QtCore import QPointF, QRectF
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        side = max(40, min(self.width(), self.height()) - 12)
        rect = QRectF((self.width() - side) / 2, (self.height() - side) / 2, side, side)
        painter.setPen(QPen(QColor('#2c3440'), 1))
        painter.setBrush(QColor('#0f131a'))
        painter.drawEllipse(rect)
        center = rect.center()
        painter.setPen(QPen(QColor('#7aa2f7'), 2))
        painter.drawLine(QPointF(center.x(), center.y()),
                         QPointF(center.x() + side / 2 - 4, center.y()))
        if self.window.get('enabled'):
            start = self.window['azimuth_min']
            end = self.window['azimuth_max']
            span = end - start if end >= start else end + 360.0 - start
            radius = side / 2 * min(1.0, max(0.15, self.window['range_max'] / 10.0))
            painter.setPen(Qt.NoPen)
            painter.setBrush(QColor(255, 89, 51, 90))
            painter.drawPie(QRectF(center.x() - radius, center.y() - radius,
                                   radius * 2, radius * 2),
                            int(start * 16), int(span * 16))
        painter.end()


class Console(QMainWindow):
    def __init__(self):
        super().__init__()
        self.root = repository_root()
        self.setWindowTitle('AGT GenZ Console')
        self.setMinimumSize(1040, 700)
        self.resize(1320, 880)
        self.process: QProcess | None = None
        self.optimize_process: QProcess | None = None
        self.rviz_process: QProcess | None = None
        self._topic_proc: QProcess | None = None
        self._draft: QProcess | None = None
        self._optimize_cancelled = False
        self._session_stale = False
        self._build_ui()
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._poll_session)
        self._timer.start(1000)

    # ---------- layout ----------
    def _build_ui(self):
        central = QWidget()
        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setFrameShape(QScrollArea.NoFrame)
        scroll.setWidget(central)
        self.setCentralWidget(scroll)
        outer = QVBoxLayout(central)
        outer.setContentsMargins(18, 14, 18, 14)
        outer.setSpacing(10)

        header = QHBoxLayout()
        titles = QVBoxLayout()
        title = QLabel('AGT GenZ Console')
        title.setObjectName('title')
        subtitle = QLabel('在线传感器建图 · 数据集回放建图 · 离线优化证据包')
        subtitle.setObjectName('subtitle')
        titles.addWidget(title)
        titles.addWidget(subtitle)
        header.addLayout(titles, 1)
        self.state_label = QLabel('空闲')
        self.state_label.setObjectName('state')
        header.addWidget(self.state_label, 0, Qt.AlignTop)
        outer.addLayout(header)

        body = QSplitter(Qt.Horizontal)
        body.setChildrenCollapsible(False)
        outer.addWidget(body, 1)

        left_scroll = QScrollArea()
        left_scroll.setWidgetResizable(True)
        left_scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarAlwaysOff)
        left_body = QWidget()
        left_layout = QVBoxLayout(left_body)
        left_layout.setContentsMargins(0, 0, 8, 0)
        left_layout.setSpacing(10)
        left_layout.addWidget(self._mode_group())
        left_layout.addWidget(self._output_group())
        left_layout.addWidget(self._live_group())
        left_layout.addWidget(self._bag_group())
        left_layout.addWidget(self._mask_group())
        left_layout.addWidget(self._optimize_group())
        left_layout.addWidget(self._actions_group())
        left_layout.addStretch(1)
        left_scroll.setWidget(left_body)
        body.addWidget(left_scroll)

        right = QWidget()
        right_layout = QVBoxLayout(right)
        right_layout.setContentsMargins(8, 0, 0, 0)
        right_layout.setSpacing(10)
        right_layout.addWidget(self._topics_group(), 1)
        right_layout.addWidget(self._session_group(), 2)
        body.addWidget(right)
        body.setStretchFactor(0, 3)
        body.setStretchFactor(1, 2)
        body.setSizes([760, 560])

        controls = QHBoxLayout()
        self.preview_button = QPushButton('预览计划（dry-run）')
        self.preview_button.setObjectName('accent')
        self.preview_button.clicked.connect(self._preview_plan)
        self.start_button = QPushButton('开始建图')
        self.start_button.setObjectName('start')
        self.start_button.clicked.connect(self._start)
        self.stop_button = QPushButton('停止')
        self.stop_button.setObjectName('stop')
        self.stop_button.setEnabled(False)
        self.stop_button.clicked.connect(self._stop)
        self.finish_button = QPushButton('结束录制（在线）')
        self.finish_button.setObjectName('accent')
        self.finish_button.setEnabled(False)
        self.finish_button.clicked.connect(self._finish_live)
        self.open_output_button = QPushButton('打开输出目录')
        self.open_output_button.setObjectName('accent')
        self.open_output_button.clicked.connect(self._open_output)
        controls.addWidget(self.preview_button, 1)
        controls.addWidget(self.start_button, 1)
        controls.addWidget(self.stop_button, 1)
        controls.addWidget(self.finish_button, 1)
        controls.addWidget(self.open_output_button, 1)
        outer.addLayout(controls)
        self._update_mode()
        self._update_status_bar()

    def _mode_group(self) -> QWidget:
        group = QGroupBox('运行模式')
        layout = QVBoxLayout(group)
        self.mode_combo = QComboBox()
        self.mode_combo.addItem('在线传感器建图（MID360 live）', 'live')
        self.mode_combo.addItem('数据集建图（rosbag2 回放）', 'bag')
        self.mode_combo.addItem('离线优化（export_genz → 证据包）', 'optimize')
        self.mode_combo.currentIndexChanged.connect(self._update_mode)
        layout.addWidget(self.mode_combo)
        self.rviz_check = QCheckBox('建图时同时打开 RViz 实时观看')
        self.rviz_check.setChecked(True)
        self.rviz_check.toggled.connect(self._update_status_bar)
        layout.addWidget(self.rviz_check)
        self.pgo_check = QCheckBox('启用 PGO 回环优化（GenZ 无内建回环；勾选＝导出后'
                                   '自动执行离线优化 loops→PGO→BA）')
        self.pgo_check.toggled.connect(self._update_status_bar)
        layout.addWidget(self.pgo_check)
        return group

    def _output_group(self) -> QWidget:
        self.output_group = QGroupBox('保存位置（建图输出）')
        layout = QVBoxLayout(self.output_group)
        row = QHBoxLayout()
        self.output_edit = QLineEdit()
        self.output_edit.setPlaceholderText('留空自动生成时间戳目录；导出布局'
                                            '（frames/ + ks/ + map.pcd）保存在该目录')
        self.output_edit.textChanged.connect(self._update_status_bar)
        row.addWidget(self.output_edit, 1)
        browse = QPushButton('选择位置')
        browse.clicked.connect(self._choose_output)
        row.addWidget(browse)
        layout.addLayout(row)
        self.output_hint = QLabel('把原始数据录制到 <输出目录>/raw_bag（可离线重放）；'
                                  '导出布局（frames/ + ks/ + map.pcd 总量点云）位于 <输出目录>。')
        self.output_hint.setObjectName('subtitle')
        self.output_hint.setWordWrap(True)
        layout.addWidget(self.output_hint)
        return self.output_group

    def _live_group(self) -> QWidget:
        self.live_group = QGroupBox('在线传感器设置（livox_ros_driver2 MID360）')
        layout = QVBoxLayout(self.live_group)
        rows = QGridLayout()
        rows.addWidget(QLabel('Livox 配置 JSON'), 0, 0)
        self.livox_edit = QLineEdit()
        self.livox_edit.setPlaceholderText('必填：MID360_config.json（含 host/lidar IP）')
        self.livox_edit.setText(self._default_livox_config())
        rows.addWidget(self.livox_edit, 0, 1, 1, 2)
        browse = QPushButton('选择配置')
        browse.clicked.connect(self._choose_livox)
        rows.addWidget(browse, 0, 3)
        self.probe_button = QPushButton('检测传感器 IP')
        self.probe_button.setObjectName('accent')
        self.probe_button.clicked.connect(self._probe_sensor_ip)
        rows.addWidget(self.probe_button, 0, 4)
        rows.addWidget(QLabel('设备/消息格式'), 1, 0)
        self.robot_combo = QComboBox()
        self.robot_combo.addItem('mid360_pcl（PointCloud2 基线）', 'mid360_pcl')
        self.robot_combo.addItem('mid360_custom（CustomMsg 变体）', 'mid360_custom')
        rows.addWidget(self.robot_combo, 1, 1)
        rows.addWidget(QLabel('发布频率 Hz'), 2, 0)
        self.freq_combo = QComboBox()
        for freq in ('5', '10', '20', '50'):
            self.freq_combo.addItem(freq, float(freq))
        self.freq_combo.setCurrentText('10')
        rows.addWidget(self.freq_combo, 2, 1)
        rows.addWidget(QLabel('frame_id'), 3, 0)
        self.frame_edit = QLineEdit('livox_frame')
        rows.addWidget(self.frame_edit, 3, 1)
        rows.addWidget(QLabel('自动结束（秒，0=手动）'), 4, 0)
        self.duration_spin = QDoubleSpinBox()
        self.duration_spin.setRange(0.0, 86400.0)
        self.duration_spin.setValue(0.0)
        rows.addWidget(self.duration_spin, 4, 1)
        rows.addWidget(QLabel('IMU 停摆超时（秒，0=关闭）'), 5, 0)
        self.stall_spin = QDoubleSpinBox()
        self.stall_spin.setRange(0.0, 120.0)
        self.stall_spin.setValue(5.0)
        rows.addWidget(self.stall_spin, 5, 1)
        rows.addWidget(QLabel('附加录制话题'), 6, 0)
        self.record_topics_edit = QLineEdit()
        self.record_topics_edit.setPlaceholderText('逗号分隔；雷达/IMU 始终录制')
        rows.addWidget(self.record_topics_edit, 6, 1, 1, 2)
        layout.addLayout(rows)
        hint = QLabel('结束后自动关闭 raw_bag 并走与回放相同的导出/校验流程；'
                      '「结束录制（在线）」按钮在 domain 22 调 /mapping/session/finish。')
        hint.setObjectName('subtitle')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        return self.live_group

    def _bag_group(self) -> QWidget:
        self.bag_group = QGroupBox('数据集（rosbag2 回放）')
        layout = QVBoxLayout(self.bag_group)
        row = QHBoxLayout()
        self.bag_edit = QLineEdit()
        self.bag_edit.setPlaceholderText('选择包含 metadata.yaml 的 rosbag2 目录')
        row.addWidget(self.bag_edit, 1)
        browse = QPushButton('选择数据集')
        browse.clicked.connect(self._choose_bag)
        row.addWidget(browse)
        layout.addLayout(row)
        row2 = QHBoxLayout()
        row2.addWidget(QLabel('回放速率'))
        self.rate_spin = QDoubleSpinBox()
        self.rate_spin.setRange(0.1, 4.0)
        self.rate_spin.setSingleStep(0.1)
        self.rate_spin.setValue(1.0)
        row2.addWidget(self.rate_spin)
        row2.addStretch(1)
        layout.addLayout(row2)
        row3 = QHBoxLayout()
        row3.addWidget(QLabel('点云消息类型'))
        self.bag_robot_combo = QComboBox()
        self.bag_robot_combo.addItem('自动识别（按 bag 消息类型）', 'auto')
        self.bag_robot_combo.addItem('mid360_pcl（sensor_msgs/PointCloud2）', 'mid360_pcl')
        self.bag_robot_combo.addItem('mid360_custom（livox CustomMsg）', 'mid360_custom')
        self.bag_robot_combo.currentIndexChanged.connect(self._update_status_bar)
        row3.addWidget(self.bag_robot_combo, 1)
        layout.addLayout(row3)
        hint = QLabel('自动识别会读取 metadata.yaml：PointCloud2 → mid360_pcl（mid360_pcl.yaml），'
                      'CustomMsg → mid360_custom（mid360.yaml，lidar_type: livox）。'
                      '选错类型会导致 0 帧、RViz 空白（节点与 bag 消息类型不匹配）。')
        hint.setObjectName('subtitle')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        return self.bag_group

    def _mask_group(self) -> QWidget:
        self.mask_group = QGroupBox('雷达遮挡屏蔽（车体/设备遮挡点云滤除，仅建图模式）')
        layout = QVBoxLayout(self.mask_group)
        self.mask_check = QCheckBox('启用屏蔽（只过滤 LIO 输入的点云，不改动回放/录制数据）')
        self.mask_check.toggled.connect(self._update_status_bar)
        layout.addWidget(self.mask_check)
        grid = QGridLayout()
        grid.addWidget(QLabel('方位角°'), 0, 0)
        self.az_min = QDoubleSpinBox()
        self.az_min.setRange(-180.0, 180.0)
        self.az_min.setValue(-40.0)
        self.az_max = QDoubleSpinBox()
        self.az_max.setRange(-180.0, 180.0)
        self.az_max.setValue(40.0)
        grid.addWidget(self.az_min, 0, 1)
        grid.addWidget(self.az_max, 0, 2)
        grid.addWidget(QLabel('俯仰角°'), 1, 0)
        self.el_min = QDoubleSpinBox()
        self.el_min.setRange(-90.0, 90.0)
        self.el_min.setValue(-20.0)
        self.el_max = QDoubleSpinBox()
        self.el_max.setRange(-90.0, 90.0)
        self.el_max.setValue(20.0)
        grid.addWidget(self.el_min, 1, 1)
        grid.addWidget(self.el_max, 1, 2)
        grid.addWidget(QLabel('距离 m'), 2, 0)
        self.r_min = QDoubleSpinBox()
        self.r_min.setRange(0.0, 100.0)
        self.r_min.setValue(0.0)
        self.r_min.setSingleStep(0.1)
        self.r_max = QDoubleSpinBox()
        self.r_max.setRange(0.1, 100.0)
        self.r_max.setValue(3.0)
        self.r_max.setSingleStep(0.1)
        grid.addWidget(self.r_min, 2, 1)
        grid.addWidget(self.r_max, 2, 2)
        layout.addLayout(grid)
        row = QHBoxLayout()
        self.mask_preview = MaskPreview()
        row.addWidget(self.mask_preview)
        hint = QLabel('扇形示意 LIO 输入的屏蔽区域（方位/俯仰/距离），\n'
                      '只影响送往前端的点云，不修改回放/录制数据。')
        hint.setObjectName('subtitle')
        hint.setWordWrap(True)
        row.addWidget(hint, 1)
        layout.addLayout(row)
        for widget in (self.az_min, self.az_max, self.el_min, self.el_max,
                       self.r_min, self.r_max):
            widget.valueChanged.connect(self._update_mask_preview)
        self.mask_check.toggled.connect(self._update_mask_preview)
        self._update_mask_preview()
        return self.mask_group

    def _update_mask_preview(self):
        self.mask_preview.set_window({
            'azimuth_min': self.az_min.value(),
            'azimuth_max': self.az_max.value(),
            'range_max': self.r_max.value(),
        }, self.mask_check.isChecked())

    def _optimize_group(self) -> QWidget:
        self.optimize_group = QGroupBox('离线优化（loops → PGO → BA → 重建 → 评估）')
        layout = QVBoxLayout(self.optimize_group)
        row = QHBoxLayout()
        self.package_edit = QLineEdit()
        self.package_edit.setPlaceholderText('选择 export_genz 导出目录（含 frames/、pose.jsonl 与 ks/）')
        self.package_edit.textChanged.connect(self._update_status_bar)
        row.addWidget(self.package_edit, 1)
        browse = QPushButton('选择包')
        browse.clicked.connect(self._choose_package)
        row.addWidget(browse)
        layout.addLayout(row)
        grid = QGridLayout()
        grid.addWidget(QLabel('重建 voxel [m]'), 0, 0)
        self.voxel_spin = QDoubleSpinBox()
        self.voxel_spin.setRange(0.01, 1.0)
        self.voxel_spin.setSingleStep(0.01)
        self.voxel_spin.setValue(0.1)
        grid.addWidget(self.voxel_spin, 0, 1)
        grid.addWidget(QLabel('评估 voxel [m]'), 0, 2)
        self.eval_voxel_spin = QDoubleSpinBox()
        self.eval_voxel_spin.setRange(0.05, 2.0)
        self.eval_voxel_spin.setSingleStep(0.05)
        self.eval_voxel_spin.setValue(0.2)
        grid.addWidget(self.eval_voxel_spin, 0, 3)
        layout.addLayout(grid)
        boxes = QHBoxLayout()
        self.skip_loops_check = QCheckBox('跳过回环补检（--skip-loops，仅回归对照）')
        self.ascii_check = QCheckBox('同时导出 ascii PLY')
        self.force_check = QCheckBox('覆盖已有证据包（--force）')
        boxes.addWidget(self.skip_loops_check)
        boxes.addWidget(self.ascii_check)
        boxes.addWidget(self.force_check)
        layout.addLayout(boxes)
        buttons = QHBoxLayout()
        self.optimize_start_button = QPushButton('运行优化')
        self.optimize_start_button.setObjectName('start')
        self.optimize_start_button.clicked.connect(self._start_optimize)
        self.optimize_stop_button = QPushButton('停止优化')
        self.optimize_stop_button.setObjectName('stop')
        self.optimize_stop_button.setEnabled(False)
        self.optimize_stop_button.clicked.connect(self._stop_optimize)
        self.metrics_button = QPushButton('查看指标')
        self.metrics_button.setObjectName('accent')
        self.metrics_button.clicked.connect(self._show_metrics)
        self.verify_button = QPushButton('校验证据包')
        self.verify_button.setObjectName('accent')
        self.verify_button.clicked.connect(self._verify_bundle)
        self.open_bundle_button = QPushButton('打开证据包')
        self.open_bundle_button.setObjectName('accent')
        self.open_bundle_button.clicked.connect(self._open_bundle)
        buttons.addWidget(self.optimize_start_button)
        buttons.addWidget(self.optimize_stop_button)
        buttons.addWidget(self.metrics_button)
        buttons.addWidget(self.verify_button)
        buttons.addWidget(self.open_bundle_button)
        layout.addLayout(buttons)
        hint = QLabel('产出 <导出目录>/agt_opt/：eval/metrics.json、manifest.json、'
                      'checksums.sha256（可一键校验）。')
        hint.setObjectName('subtitle')
        hint.setWordWrap(True)
        layout.addWidget(hint)
        return self.optimize_group

    def _actions_group(self) -> QWidget:
        group = QGroupBox('快捷操作')
        layout = QHBoxLayout(group)
        self.rviz_button = QPushButton('打开 RViz')
        self.rviz_button.setObjectName('accent')
        self.rviz_button.clicked.connect(self._toggle_rviz)
        self.kill_button = QPushButton('关闭所有 ROS 节点')
        self.kill_button.setObjectName('danger')
        self.kill_button.clicked.connect(self._kill_ros_nodes)
        layout.addWidget(self.rviz_button)
        layout.addWidget(self.kill_button)
        return group

    def _topics_group(self) -> QWidget:
        group = QGroupBox(f'现有话题（ROS domain {ROS_DOMAIN} 视图）')
        layout = QVBoxLayout(group)
        row = QHBoxLayout()
        self.topics_label = QLabel('尚未刷新')
        self.topics_label.setObjectName('subtitle')
        row.addWidget(self.topics_label, 1)
        self.refresh_topics = QPushButton('刷新话题')
        self.refresh_topics.clicked.connect(self._refresh_topics)
        row.addWidget(self.refresh_topics)
        layout.addLayout(row)
        self.topic_list = QListWidget()
        self.topic_list.setSelectionMode(QListWidget.NoSelection)
        self.topic_list.setMinimumHeight(120)
        layout.addWidget(self.topic_list, 1)
        return group

    def _session_group(self) -> QWidget:
        group = QGroupBox('会话状态与日志')
        layout = QVBoxLayout(group)
        self.stage_label = QLabel('等待启动')
        self.stage_label.setObjectName('subtitle')
        layout.addWidget(self.stage_label)
        self.log = QTextEdit()
        self.log.setReadOnly(True)
        self.log.document().setMaximumBlockCount(100000)
        layout.addWidget(self.log, 1)
        return group

    # ---------- 控件取值 ----------
    def current_mode(self) -> str:
        return self.mode_combo.currentData()

    def _stage(self, text: str):
        self.stage_label.setText(text)

    def _mapping_values(self) -> MappingValues:
        mask = None
        if self.mask_check.isChecked():
            mask = tuple(w.value() for w in (self.az_min, self.az_max, self.el_min,
                                             self.el_max, self.r_min, self.r_max))
        return MappingValues(
            mode=self.current_mode(),
            output=self.output_edit.text(),
            bag=self.bag_edit.text(),
            rate=self.rate_spin.value(),
            livox_config=self.livox_edit.text(),
            robot=self.robot_combo.currentData(),
            bag_robot=self.bag_robot_combo.currentData(),
            publish_freq=self.freq_combo.currentData(),
            frame_id=self.frame_edit.text(),
            duration=self.duration_spin.value(),
            stall=self.stall_spin.value(),
            record_topics=self.record_topics_edit.text(),
            rviz=self.rviz_check.isChecked(),
            pgo=self.pgo_check.isChecked(),
            mask=mask,
        )

    def _optimize_values(self) -> OptimizeValues:
        return OptimizeValues(
            package=self.package_edit.text(),
            voxel=self.voxel_spin.value(),
            eval_voxel=self.eval_voxel_spin.value(),
            skip_loops=self.skip_loops_check.isChecked(),
            ascii=self.ascii_check.isChecked(),
            force=self.force_check.isChecked(),
        )

    # ---------- mode ----------
    def _update_mode(self):
        mode = self.current_mode()
        self.live_group.setVisible(mode == 'live')
        self.bag_group.setVisible(mode == 'bag')
        self.optimize_group.setVisible(mode == 'optimize')
        self.mask_group.setVisible(mode in ('live', 'bag'))
        self.output_group.setVisible(mode in ('live', 'bag'))
        self.rviz_check.setVisible(mode in ('live', 'bag'))
        self.pgo_check.setVisible(mode in ('live', 'bag'))
        self.preview_button.setVisible(mode in ('live', 'bag'))
        self.start_button.setVisible(mode in ('live', 'bag'))
        self.stop_button.setVisible(mode in ('live', 'bag'))
        self.finish_button.setVisible(mode == 'live')
        self.finish_button.setEnabled(mode == 'live' and self.process is not None)
        self.open_output_button.setVisible(mode in ('live', 'bag'))
        self.preview_button.setText('预览计划（dry-run）')
        self._update_status_bar()

    # ---------- 选择器 ----------
    def _choose_output(self):
        path = QFileDialog.getExistingDirectory(self, '选择建图输出（保存）位置')
        if path:
            self.output_edit.setText(path)

    def _choose_livox(self):
        path, _ = QFileDialog.getOpenFileName(self, '选择 Livox MID360 配置', '',
                                              'JSON (*.json)')
        if path:
            self.livox_edit.setText(path)

    def _default_livox_config(self) -> str:
        """预选第一个 host IP 属于本机网卡的配置；都没有时留空（P3-3）。"""
        directory = livox_default_templates(self.root)
        try:
            candidates = sorted(directory.glob('*.json'))
        except OSError:
            return ''
        module = _load_live_source_module()
        for candidate in candidates:
            try:
                config = module.read_sensor_config(candidate)
            except (OSError, ValueError, json.JSONDecodeError):
                continue
            if config['host_ip'] and module.host_ip_owned(config['host_ip']):
                return str(candidate)
        return ''

    def _probe_sensor_ip(self):
        """传感器 IP 自诊断：host IP 归属 → 网卡 → ARP 邻居 → 线索（P1-10）。"""
        config = self.livox_edit.text().strip()
        if not config or not Path(config).is_file():
            QMessageBox.warning(self, '提示', '检测前需要先选择 Livox 配置 JSON'
                                              '（项目内默认样例见 configs/livox/）。')
            return
        module = _load_live_source_module()
        report = module.probe_sensor_ip(config)
        text = module.format_probe_report(report)
        self.log.append(f'\n检测传感器 IP：{config}\n{text}')
        if report['ok']:
            QMessageBox.information(self, '检测通过', text)
        else:
            QMessageBox.warning(self, '检测发现问题', text)

    def _choose_bag(self):
        path = QFileDialog.getExistingDirectory(self, '选择 rosbag2 数据集目录')
        if path:
            self.bag_edit.setText(path)

    def _choose_package(self):
        path = QFileDialog.getExistingDirectory(self, '选择 export_genz 导出目录')
        if path:
            self.package_edit.setText(path)

    def _open_output(self):
        text = self.output_edit.text().strip() or self._detected_output()
        if not text:
            QMessageBox.information(self, '提示', '尚未设置输出目录；留空时由 CLI 自动生成时间戳目录。')
            return
        if not Path(text).is_dir():
            QMessageBox.information(self, '提示', f'输出目录不存在：{text}（尚未开始建图或路径有误）。')
            return
        QDesktopServices.openUrl(QUrl.fromLocalFile(text))

    def _detected_output(self) -> str:
        """输出框留空时从会话日志 `Output: <dir>` 反查自动生成的时间戳目录（P1-6）。"""
        text = self.output_edit.text().strip()
        if text:
            return text
        match = re.search(r'^Output: (.+)$', self.log.toPlainText(), re.M)
        if match:
            candidate = Path(match.group(1).strip())
            if (candidate / 'session.json').is_file():
                return str(candidate)
        return ''

    def _output_dir_problem(self) -> str | None:
        """与后端 preflight.check_output 同规则的提前拦截（P0-6）。

        拒绝：引号/反斜杠/换行、输出落在只读输入内、已存在且非目录、非空、父路径不是目录。
        """
        text = self.output_edit.text().strip()
        if not text:
            return None  # 留空由 CLI 自动生成时间戳目录
        if any(character in text for character in ('"', "'", '\\', '\n', '\r')):
            return ('输出路径不能包含引号、反斜杠或换行符'
                    '（后端 PGO 状态协议限制）。')
        path = Path(text).expanduser().resolve()
        source = self._input_path()
        if source is not None and (path == source or path.is_relative_to(source)):
            return (f'输出不能落在只读输入目录内（{source}）；'
                    '请选择其外的目录或留空自动生成。')
        if path.exists():
            if not path.is_dir():
                return f'输出位置已存在且不是目录：{text}；请选择新的目录或留空自动生成。'
            if any(path.iterdir()):
                return (f'输出目录已存在且非空：{text}\n'
                        '后端 preflight 会拒绝覆盖已有内容。请留空（自动生成时间戳目录），'
                        '或选择一个新目录。')
            return None
        ancestor = path.parent
        while not ancestor.exists() and ancestor != ancestor.parent:
            ancestor = ancestor.parent
        if ancestor.exists() and not ancestor.is_dir():
            return f'输出父路径不是目录：{ancestor}；请检查上级路径。'
        return None

    def _input_path(self) -> Path | None:
        """当前模式的只读输入目录（bag），用于「输出不得落在输入内」拦截。"""
        if self.current_mode() == 'bag':
            bag = self.bag_edit.text().strip()
            if bag:
                candidate = Path(bag).expanduser()
                if candidate.exists():
                    return candidate.resolve()
        return None

    def _bundle_dir(self) -> Path | None:
        package = self.package_edit.text().strip()
        if not package:
            return None
        return Path(package) / 'agt_opt'

    def _open_bundle(self):
        bundle = self._bundle_dir()
        if bundle is None or not bundle.is_dir():
            QMessageBox.information(self, '提示', '尚未运行优化：证据包目录不存在。')
            return
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(bundle)))

    # ---------- 产物 ----------
    def _show_metrics(self):
        bundle = self._bundle_dir()
        metrics_path = bundle / 'eval' / 'metrics.json' if bundle else None
        if metrics_path is None or not metrics_path.is_file():
            QMessageBox.information(self, '提示', '尚未生成 eval/metrics.json；先运行优化。')
            return
        try:
            metrics = json.loads(metrics_path.read_text(encoding='utf-8'))
            text = json.dumps(metrics, ensure_ascii=False, indent=2)
            summary: list[str] = []
            manifest_path = bundle / 'manifest.json'
            if manifest_path.is_file():
                manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
                loops = manifest.get('loops') or {}
                pgo = manifest.get('pgo') or {}
                summary.append(f'loops: accepted={loops.get("accepted")} '
                               f'verified={loops.get("verified")}')
                if pgo:
                    summary.append(f'error_before: {pgo.get("error_before")}')
                    summary.append(f'error_after: {pgo.get("error_after")}')
                if manifest.get('total_seconds') is not None:
                    summary.append(f'total_seconds: {manifest.get("total_seconds")}')
        except (OSError, json.JSONDecodeError) as exc:
            QMessageBox.critical(self, '错误', f'读取指标失败：{exc}')
            return
        box = QMessageBox(self)
        box.setWindowTitle('优化指标（eval/metrics.json）')
        box.setText('三图同口径 MME / 厚度 / planar（含 loops/PGO 摘要）：')
        box.setDetailedText(('\n'.join(summary) + '\n\n' if summary else '') + text)
        box.exec_()

    def _verify_bundle(self):
        bundle = self._bundle_dir()
        checksums = bundle / 'checksums.sha256' if bundle else None
        if checksums is None or not checksums.is_file():
            QMessageBox.information(self, '提示', '证据包不存在或缺少 checksums.sha256。')
            return
        self.log.append(f'$ (cd {shlex.quote(str(bundle))} && sha256sum -c checksums.sha256 --quiet)')
        try:
            result = subprocess.run(['sha256sum', '-c', 'checksums.sha256', '--quiet'],
                                    cwd=str(bundle), capture_output=True, text=True,
                                    timeout=600)
        except (OSError, subprocess.TimeoutExpired) as exc:
            QMessageBox.critical(self, '错误', f'校验失败：{exc}')
            return
        if result.returncode == 0:
            QMessageBox.information(self, '校验通过',
                                    'checksums.sha256 全部校验通过（SHA-256 一致）。')
        else:
            QMessageBox.critical(self, '校验失败',
                                 (result.stdout + '\n' + result.stderr).strip() or
                                 f'sha256sum 退出码 {result.returncode}')

    # ---------- 话题 ----------
    def _refresh_topics(self):
        self.topic_list.clear()
        self.topics_label.setText('查询中…')
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        env = QProcessEnvironment.systemEnvironment()
        env.insert('ROS_DOMAIN_ID', str(ROS_DOMAIN))
        env.insert('ROS_LOCALHOST_ONLY', '1')
        proc.setProcessEnvironment(env)
        overlay = sensor_overlay(self.root)
        source_overlay = (f'source "{overlay}" && ' if overlay.is_file() else '')
        command = (f'set +u && source /opt/ros/humble/setup.bash && {source_overlay}'
                   f'source "{setup_script(self.root)}" && ros2 topic list -t')
        self.log.append(f'$ {command}')
        proc.start('bash', ['-lc', command])
        proc.finished.connect(lambda code, status: self._fill_topics(proc))
        self._topic_proc = proc

    def _fill_topics(self, proc: QProcess):
        output = bytes(proc.readAllStandardOutput()).decode(errors='replace')
        count = 0
        for line in output.splitlines():
            line = line.strip()
            if not line or ' ' not in line:
                continue
            name, topic_type = line.split(' ', 1)
            if not name.startswith('/'):
                continue
            item = QListWidgetItem(f'{name}   [{topic_type.strip("[] ")}]')
            item.setData(Qt.UserRole, name)
            self.topic_list.addItem(item)
            count += 1
        self.topics_label.setText(f'{count} 个话题（建图会话在 domain {ROS_DOMAIN} 中运行时可见）')

    # ---------- 参数构建（窗口包装；纯函数见模块级 build_*） ----------
    def _build_mapping_arguments(self, dry_run: bool = False) -> list[str] | None:
        problem = self._output_dir_problem()
        if problem is not None:
            QMessageBox.warning(self, '提示', problem)
            return None
        result = build_mapping_arguments(self._mapping_values(), root=self.root,
                                         domain=ROS_DOMAIN, dry_run=dry_run)
        if result.args is None:
            (QMessageBox.critical if result.fatal else QMessageBox.warning)(
                self, '错误' if result.fatal else '提示', result.error)
            return None
        return result.args

    def _build_optimize_arguments(self) -> list[str] | None:
        result = build_optimize_arguments(self._optimize_values(), root=self.root)
        if result.args is None:
            (QMessageBox.critical if result.fatal else QMessageBox.warning)(
                self, '错误' if result.fatal else '提示', result.error)
            return None
        return result.args

    # ---------- 预览计划（dry-run） ----------
    def _preview_plan(self):
        args = self._build_mapping_arguments(dry_run=True)
        if args is None:
            return
        self.log.append(f'$ {shlex.join(args)}')
        try:
            result = subprocess.run(args, capture_output=True, text=True, timeout=120)
        except (OSError, subprocess.TimeoutExpired) as exc:
            QMessageBox.critical(self, '错误', f'dry-run 执行失败：{exc}')
            return
        if result.returncode != 0:
            self.log.append(f'[dry-run 结束，退出码 {result.returncode}]')
            QMessageBox.critical(self, 'dry-run 失败',
                                 (result.stderr or '').strip() or f'退出码 {result.returncode}')
            return
        mode_title = {'live': '在线建图计划', 'bag': '数据集建图计划'}.get(
            self.current_mode(), '建图计划')
        box = QMessageBox(self)
        box.setWindowTitle(f'{mode_title}（dry-run，不启动任何节点）')
        box.setText('命令：' + shlex.join(args))
        box.setDetailedText(result.stdout)
        box.exec_()

    # ---------- 建图进程 ----------
    @staticmethod
    def _interrupt_process(process: QProcess) -> None:
        """优先 SIGINT（优雅收尾）；pid 不可用时回退 terminate（P1-1/P1-2）。"""
        pid = process.processId() if hasattr(process, 'processId') else 0
        if pid and pid > 0:
            try:
                os.kill(pid, signal.SIGINT)
                return
            except (OSError, ValueError, ProcessLookupError):
                pass
        terminate = getattr(process, 'terminate', None)
        if callable(terminate):
            terminate()

    def _start(self):
        if self.process is not None:
            return
        if self.optimize_process is not None:
            QMessageBox.warning(self, '提示', '优化进程进行中：请先停止优化，再开始建图。')
            return
        args = self._build_mapping_arguments()
        if args is None:
            return
        self.log.append(f'\n$ {shlex.join(args)}')
        self.state_label.setText('启动中')
        self._stage('等待会话状态文件')
        self.process = QProcess(self)
        self.process.setProcessChannelMode(QProcess.MergedChannels)
        self.process.readyReadStandardOutput.connect(self._read_output)
        self.process.finished.connect(self._finished)
        self.process.start('bash', ['-lc', 'exec ' + shlex.join(args)])
        self.start_button.setEnabled(False)
        self.stop_button.setEnabled(True)
        self.finish_button.setEnabled(self.current_mode() == 'live')
        self.mode_combo.setEnabled(False)
        self._update_status_bar()

    def _stop(self):
        if self.process is not None:
            # SIGINT（等同 Ctrl+C）让 ros2 launch/session 优雅收尾；
            # SIGTERM 会直接杀掉包装器，可能留下孤儿节点。
            self._interrupt_process(self.process)
            self.state_label.setText('正在停止')

    def _finish_live(self):
        command = (f'set +u && source /opt/ros/humble/setup.bash && '
                   f'source "{setup_script(self.root)}" && '
                   f'ros2 service call {FINISH_SERVICE} std_srvs/srv/Trigger "{{}}"')
        self.log.append(f'$ {command}')
        self.log.append(f'请求结束在线录制（{FINISH_SERVICE}，domain {ROS_DOMAIN}）…')
        proc = QProcess(self)
        proc.setProcessChannelMode(QProcess.MergedChannels)
        env = QProcessEnvironment.systemEnvironment()
        env.insert('ROS_DOMAIN_ID', str(ROS_DOMAIN))
        env.insert('ROS_LOCALHOST_ONLY', '1')
        proc.setProcessEnvironment(env)
        proc.start('bash', ['-lc', command])
        proc.finished.connect(lambda code, status: self.log.append(
            f'\n[结束录制服务] exit={code}\n'
            + bytes(proc.readAllStandardOutput()).decode(errors='replace')))

    def _rviz_command(self) -> str:
        """RViz 直连本体（不经过 `ros2 run` 包装器）；回放模式追加 sim time（P0-4/P1-2）。"""
        config = rviz_config(self.root)
        extra = (' --ros-args -p use_sim_time:=true'
                 if self.current_mode() == 'bag' else '')
        return ('set +u && '
                f'source /opt/ros/humble/setup.bash && '
                f'source "{setup_script(self.root)}" && '
                f'exec rviz2 -d "{config}"{extra}')

    def _toggle_rviz(self):
        if self.rviz_process is not None and self.rviz_process.state() != QProcess.NotRunning:
            self.rviz_process.terminate()
            self.rviz_process = None
            self.rviz_button.setText('打开 RViz')
            self.log.append('已关闭 RViz')
            self._update_status_bar()
            return
        command = self._rviz_command()
        self.rviz_process = QProcess(self)
        self.rviz_process.setProcessChannelMode(QProcess.MergedChannels)
        env = QProcessEnvironment.systemEnvironment()
        env.insert('ROS_DOMAIN_ID', str(ROS_DOMAIN))
        env.insert('ROS_LOCALHOST_ONLY', '1')
        for key in ('SNAP', 'SNAP_LIBRARY_PATH', 'GTK_PATH', 'GTK_EXE_PREFIX',
                    'GIO_MODULE_DIR', 'GTK_IM_MODULE_FILE'):
            env.remove(key)
        self.rviz_process.setProcessEnvironment(env)
        self.log.append(f'$ {command}')
        self.rviz_process.start('bash', ['-lc', command])
        self.rviz_button.setText('关闭 RViz')
        self.log.append(f'已启动 RViz（ROS domain {ROS_DOMAIN}，显示建图话题）')
        self._update_status_bar()

    def _kill_ros_nodes(self):
        if QMessageBox.question(self, '确认', '将结束本机所有映射相关 ROS 节点/回放进程，'
                                              '正在运行的建图会被取消。继续？') != QMessageBox.Yes:
            return
        if self.process is not None:
            self._interrupt_process(self.process)
            self.process = None
        if self.optimize_process is not None:
            self._optimize_cancelled = True
            terminate = getattr(self.optimize_process, 'terminate', None)
            if callable(terminate):
                terminate()
            self.optimize_process = None
        if self.rviz_process is not None:
            terminate = getattr(self.rviz_process, 'terminate', None)
            if callable(terminate):
                terminate()
            self.rviz_process = None
        for pattern in ROS_NODE_PATTERNS:
            QProcess.execute('pkill', ['-f', pattern])
        self.log.append('已清理本机映射相关 ROS 节点')
        self._reset_controls()

    def _reset_controls(self):
        """清理后把 UI 控件状态全部复位（P1-1）。"""
        self.rviz_button.setText('打开 RViz')
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.finish_button.setEnabled(False)
        self.optimize_start_button.setEnabled(True)
        self.optimize_stop_button.setEnabled(False)
        self.mode_combo.setEnabled(True)
        self._reset_session_view()
        self._update_mode()

    def _read_output(self):
        data = bytes(self.process.readAllStandardOutput()).decode(errors='replace')
        self.log.moveCursor(self.log.textCursor().End)
        self.log.insertPlainText(data)
        self.log.moveCursor(self.log.textCursor().End)

    def _finished(self, code, _status):
        self.log.append(f'\n[进程结束，退出码 {code}]')
        self.process = None
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.finish_button.setEnabled(False)
        self.mode_combo.setEnabled(True)
        status = self._terminal_session_status()
        if status == 'completed':
            self.state_label.setText('建图完成')
        elif status == 'cancelled':
            self.state_label.setText('已取消')
            self._stage('会话已取消（未导出/未验证部分结果）')
        elif status == 'failed':
            self.state_label.setText('建图失败')
        elif code == 0:
            self.state_label.setText('空闲')
        else:
            self.state_label.setText('建图失败')
        self._update_mode()

    # ---------- 优化进程 ----------
    def _start_optimize(self):
        if self.optimize_process is not None:
            return
        if self.process is not None:
            QMessageBox.warning(self, '提示', '建图会话进行中：请先停止会话，再运行优化。')
            return
        args = self._build_optimize_arguments()
        if args is None:
            return
        self._optimize_cancelled = False
        self.log.append(f'\n$ {shlex.join(args)}')
        self.state_label.setText('优化中')
        self.optimize_process = QProcess(self)
        self.optimize_process.setProcessChannelMode(QProcess.MergedChannels)
        self.optimize_process.readyReadStandardOutput.connect(self._read_optimize_output)
        self.optimize_process.finished.connect(self._optimize_finished)
        self.optimize_process.start('bash', ['-lc', 'exec ' + shlex.join(args)])
        self.optimize_start_button.setEnabled(False)
        self.optimize_stop_button.setEnabled(True)
        self.mode_combo.setEnabled(False)

    def _stop_optimize(self):
        if self.optimize_process is not None:
            self._optimize_cancelled = True
            self.optimize_process.terminate()
            self.state_label.setText('正在停止优化')

    def _read_optimize_output(self):
        data = bytes(self.optimize_process.readAllStandardOutput()).decode(errors='replace')
        self.log.moveCursor(self.log.textCursor().End)
        self.log.insertPlainText(data)
        self.log.moveCursor(self.log.textCursor().End)

    def _optimize_finished(self, code, _status):
        self.log.append(f'\n[优化进程结束，退出码 {code}]')
        self.optimize_process = None
        self.optimize_start_button.setEnabled(True)
        self.optimize_stop_button.setEnabled(False)
        self.mode_combo.setEnabled(True)
        bundle = self._bundle_dir()
        metrics = bundle / 'eval' / 'metrics.json' if bundle else None
        if code == 0 and metrics is not None and metrics.is_file():
            self.state_label.setText('优化完成')
            self.stage_label.setText(f'优化完成 · {metrics}')
        elif self._optimize_cancelled:
            self.state_label.setText('已停止优化')
            self.stage_label.setText('已停止优化（用户取消）')
        else:
            self.state_label.setText('优化失败' if code != 0 else '空闲')
        self._optimize_cancelled = False

    # ---------- 共享状态 ----------
    def _update_status_bar(self):
        mode = {'live': '在线建图', 'bag': '数据集建图', 'optimize': '离线优化'}[self.current_mode()]
        output = self.output_edit.text().strip() or '自动时间戳目录'
        pgo = 'PGO 开' if self.pgo_check.isChecked() else 'PGO 关'
        rviz = ('RViz 开' if self.rviz_process is not None
                and self.rviz_process.state() != QProcess.NotRunning else 'RViz 关')
        mask = ('屏蔽开' if self.mask_check.isChecked() else '屏蔽关')
        if self.current_mode() == 'optimize':
            package = self.package_edit.text().strip() or '未选择包'
            self.statusBar().showMessage(f'{mode} | 包: {package}')
        else:
            self.statusBar().showMessage(
                f'{mode} | {pgo} | {rviz} | {mask} | 输出: {output}')

    def _terminal_session_status(self) -> str | None:
        output = self.output_edit.text().strip()
        if not output or self.current_mode() == 'optimize':
            return None
        session = Path(output) / 'session.json'
        if not session.is_file():
            return None
        try:
            record = json.loads(session.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError):
            return None
        status = record.get('status')
        return status if status in ('completed', 'failed', 'cancelled') else None

    def _reset_session_view(self):
        self.state_label.setText('空闲')
        self.stage_label.setText('等待启动')

    def _poll_session(self):
        if self.current_mode() == 'optimize':
            return
        output = self._detected_output()
        if not output:
            if self.process is None:
                self._reset_session_view()
            return
        session = Path(output) / 'session.json'
        if not session.is_file():
            if self.process is None:
                self._reset_session_view()
            return
        try:
            record = json.loads(session.read_text(encoding='utf-8'))
        except (OSError, json.JSONDecodeError):
            return
        status = record.get('status', '?')
        message = record.get('message', '')
        pid = record.get('pid')
        if status not in TERMINAL_SESSION_STATUSES and isinstance(pid, int) and pid > 0 \
                and not _pid_alive(pid) and not self._session_stale:
            self._session_stale = True
            self.log.append(f'\n[control] 会话进程 {pid} 已退出，但状态仍是 {status}'
                            '（可能被强制结束/窗口关闭）')
            self.state_label.setText('会话中断')
            self._stage(f'会话进程已退出（最近状态 {status}）· 可重新开始建图')
            self.statusBar().showMessage('会话中断：会话进程已退出')
            self._reset_controls_after_exit()
            return
        self.state_label.setText(status)
        self.stage_label.setText(f'{status} · {message}' if message else status)
        self.statusBar().showMessage(f'会话状态: {status} · {message[:60]}')

    def _reset_controls_after_exit(self):
        self._interrupt_process(self.process) if self.process is not None else None
        self.process = None
        self.start_button.setEnabled(True)
        self.stop_button.setEnabled(False)
        self.finish_button.setEnabled(False)
        self.mode_combo.setEnabled(True)
        self._update_mode()


def main(args=None) -> int:
    argv = sys.argv if args is None else args
    if any(a in ('-h', '--help') for a in argv[1:]):
        print('usage: genz_console.sh\n'
              'GenZ-LIO 建图/优化控制台（在线传感器 / 数据集回放 / 离线优化）')
        return 0
    app = QApplication(argv)
    app.setStyle('Fusion')
    app.setStyleSheet(STYLE)
    window = Console()
    window.showMaximized()
    return app.exec_()


if __name__ == '__main__':
    raise SystemExit(main())
