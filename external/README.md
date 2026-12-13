# external/：外部锁定依赖（已随仓库内置，换机可直接用）

> 2026-12 起不再使用指向 `~/aicode/*` 的软链：三个依赖已整包内置进仓库
> （排除 `.git`、`build/` 中间产物与文档图片，保留源码 + 已编译 `install/` 与
> HBA 二进制），目的：**以后不在本机部署**时 clone 即用。

| 路径 | 来源 | 内容 |
|---|---|---|
| `genicp/` | 原 `~/aicode/genicp`（HEAD `51527d0`，含未提交的导出钩子改动） | GenZ-ICP / GenZ-LIO（ROS 2 Humble）；含 `install/`（已清理本机外链前缀） |
| `hba_toolkit/` | 原 `~/aicode/HBA`（非 git 仓库，二进制交付） | `src/`、`scripts/`、`build/hba`（`optimize_export.sh` 依赖的可执行） |
| `livox_ros_driver2/` | 原 `~/aicode/livox`（Livox 官方驱动 + MID360 bringup） | `src/`（含 Livox-SDK2）与 `install/`（`livox_ros_driver2`、`livox_sdk2`、`mid360_bringup`） |

## genicp 导出钩子（必须存在，P0 验收）

- `ros/src/OdometryServer.cpp`：读取环境变量 `GENZ_EXPORT_DIR`，启用逐帧导出
  （`frames/%06d.pcd`、`pose.jsonl`、`stamps.txt`、`frames_stamps.txt`）。
- `ros/src/OdometryServer.hpp`：`exportFrame()` 声明与 "BA / dense-map
  post-processing" 注释。
- `ros/config/default/mid360_pcl.yaml`：MID360 PointCloud2 验证基线（本项目
  `configs/mid360_pcl.yaml` 为其副本）。

## 换机器部署

内置的 `install/` 已按 TE 路径无关方式清理（`setup.bash`/`setup.zsh` 动态解析
自身位置；`setup.sh` 仅剩 bash 不使用的构建期前缀守卫）。

- 目标机器只需 **ROS 2 Humble 位于 `/opt/ros/humble`**，clone 后即可
  `source external/genicp/install/setup.bash` 运行。
- 若路径/ROS 版本不同，重建外部工作区（livox → genicp 顺序）：

```bash
bash scripts/setup_external.sh all
```

- 重建命令本身（手动等价）：

```bash
source /opt/ros/humble/setup.bash
cd external/livox_ros_driver2 && colcon build
cd ../genicp && MAKEFLAGS="-j2" colcon build --packages-select genz_lio \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
```

（12 核机器重编 genicp 建议限资源：`taskset -c 0-5 nice -n 10`，防死机。）

## 外部依赖约束（规格第 9 节）

- 内置副本中的源码不做修改（导出钩子改动除外，见上）；
- HBA 的 `build/hba` 为二进制交付，`loops/pgo/ba` 子命令由
  `pipeline/optimization` 编排器调用；
- 数据（rosbag2 录制）不入库：外置盘 `/media/hong/My Passport` 未挂载时，
  真实数据测试一律 BLOCKED。
