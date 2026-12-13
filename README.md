# agt_genz：GenZ-LIO（genicp）建图 → 导出 → 关键帧选择 → 离线优化 独立部署

按 `~/aicode/AGT_GENZLIO_REBUILD_SPEC.md` 落地的独立项目，全流程适配 **Livox MID360**
（PointCloud2 基线 `configs/mid360_pcl.yaml`；CustomMsg 变体 `configs/mid360.yaml`）。
不改 genicp / HBA 源码；重算法全部复用外部锁定依赖。

## 流程

```
rosbag(MID360: /livox/lidar_pc2 + /livox/imu)
  │ scripts/map_bag.sh          （GENZ_EXPORT_DIR 导出，1× 回放，taskset 0-5）
  ▼
<export>/frames/*.pcd + pose.jsonl + stamps.txt + frames_stamps.txt   （全帧）
  │ scripts/select_keyframes.sh （A4：0.5 s 时间阈值 = 每 5 帧取 1）
  ▼
<export>/ks/{pcd/,pose.jsonl,stamps.txt}
  │ scripts/optimize_export.sh  （loops 必须 → PGO → BA → 重建 → 评估）
  ▼
<export>/agt_opt/  证据包（raw / refined / refined+loops 三图同口径）
```

一键：`scripts/run_complete_mapping.sh <bag> <export_dir>`

## 目录

```
contracts/    export_contract.py（5.1 布局校验）/ keyframe_select.py（5.2 ks）/ evidence.py
pipeline/     mapping/run_genz.sh（参数化建图）/ optimization/（agt_map_optimization 零修改复用
              + ks_to_package.py 适配器）
external/     内置 genicp / hba_toolkit / livox_ros_driver2（含已编译 install/，换机免重编；详见 external/README.md）
configs/      mid360_pcl.yaml（基线）、mid360.yaml（CustomMsg 变体）
scripts/      map_bag.sh / select_keyframes.sh / optimize_export.sh / run_complete_mapping.sh
              / run_mapping.sh / genz_console.sh / setup_external.sh
tests/        unit / contract / e2e
docs/         REBUILD_REPORT.md（验收报告）/ UI_CONSOLE_ADAPTATION.md / UI_CONSOLE_USAGE.md
```

## 换机器部署（不在本机部署）

三个外部依赖已整包内置（源码 + 已编译 `install/` + HBA 二进制，排除 `.git`、
`build/` 中间产物与文档图片），不再依赖指向 `~/aicode/*` 的软链：

```bash
git clone git@github.com:ningwei5120/genz-lio.git
cd genz-lio
bash scripts/genz_console.sh    # 直接可用（目标机器仅需 ROS 2 Humble 于 /opt/ros/humble）
```

- 内置 `install/` 中指向本机其它工作区（tk_mid_panel / FW-mid-ros2 / aurora_ws）的
  外链前缀已清理，`setup.bash` 按脚本自身位置动态解析路径。
- 若目标机器路径/ROS 版本不同，重建外部工作区（livox → genicp 顺序，约数分钟）：

```bash
bash scripts/setup_external.sh all
```

- 数据（rosbag2 录制）不入库，换机后需拷贝数据集；`install/` 重定位仅保证
  `bash` 的 `setup.bash`，`.sh/.zsh` 变体不保证。

## 快速开始

```bash
bash scripts/map_bag.sh "/media/hong/My Passport/data/2/bag" /home/hong/data2/export_genz_3
bash scripts/select_keyframes.sh /home/hong/data2/export_genz_3
bash scripts/optimize_export.sh /home/hong/data2/export_genz_3
# 或一键
bash scripts/run_complete_mapping.sh <bag> <export_dir>
# 30 s 冒烟
bash scripts/map_bag.sh <bag> /tmp/smoke --duration 30
```

## 控制台 UI（三模式薄前端）

```bash
bash scripts/genz_console.sh           # 打开窗口（在线传感器 / 数据集回放 / 离线优化）
bash scripts/genz_console.sh --help    # 打印用法后退出码 0
QT_QPA_PLATFORM=offscreen python3 -m pytest tests/unit/test_console_ui.py -p no:anyio -p no:cacheprovider
```

- 源码：`apps/console/agt_genz_console/app.py`（PyQt5，只调 `scripts/run_mapping.sh` / `scripts/optimize_export.sh`，不实现算法）。
- 后端适配表（附录 A 已填）：`docs/UI_CONSOLE_ADAPTATION.md`；操作说明：`docs/UI_CONSOLE_USAGE.md`。

## 测试

```bash
python3 -m pytest -p no:anyio -p no:cacheprovider tests/
```

## 关键契约（规格第 5、9 节）

- `pose.jsonl` / `stamps.txt` / `frames_stamps.txt` 行数 == `frames/` 云数；idx 0..N-1；
- 位姿为 `T_map_body`（body=IMU）；四元数单位模长误差 < 1e-3；
- ks 策略确定性：0.5 s 时间阈值（10 Hz 下每 5 帧取 1；A4 实测 12945→2589）；
- `loops.jsonl` / `pose_final*.json` 位于 `ks/` 内而非导出根（重跑时重新生成）；
- GenZ 无内建回环：`hba loops` 为必需阶段，`--skip-loops` 仅回归对照；
- 资源策略：taskset 0-5 + nice 10 + read-ahead 100；编译限定 `--parallel-workers 2`。
