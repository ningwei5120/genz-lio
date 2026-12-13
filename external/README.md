# external/：外部锁定依赖（只读，不修改源码）

| 路径 | 指向 | 记录 |
|---|---|---|
| `genicp/` | 软链 → `~/aicode/genicp` | GenZ-ICP / GenZ-LIO（ROS 2 Humble）。HEAD `51527d09e7826ba6280e027506f04b67e9e61b0a`（"Revise citations in README.md"），工作区另有未提交的导出钩子改动（见下） |
| `hba_toolkit/` | 软链 → `~/aicode/HBA` | 外部 HBA 工具链（`build/hba` + `scripts/`）。非 git 仓库（unversioned），以二进制/脚本实际文件为准：`build/hba` SHA-256 前缀 `8288a857e044d29b`（2026-12-11 验收时） |

## genicp 导出钩子（必须存在，P0 验收）

- `ros/src/OdometryServer.cpp`：读取环境变量 `GENZ_EXPORT_DIR`，启用逐帧导出
  （`frames/%06d.pcd`、`pose.jsonl`、`stamps.txt`、`frames_stamps.txt`）。
- `ros/src/OdometryServer.hpp`：`exportFrame()` 声明与 "BA / dense-map
  post-processing" 注释。
- `ros/config/default/mid360_pcl.yaml`：MID360 PointCloud2 验证基线（本项目
  `configs/mid360_pcl.yaml` 为其副本）。

## 编译

genicp 已编译（`install/setup.bash` 存在且产物新于源码）。如需重编译，务必限资源：

```bash
cd ~/aicode/genicp
taskset -c 0-5 nice -n 10 colcon build --parallel-workers 2 \
    --cmake-args -DCMAKE_BUILD_TYPE=Release
```

（12 核机器只占 6 核 + 低优先级，防死机；勿用默认 -j 全核。）

## 外部依赖约束（规格第 9 节）

- 不修改本目录两个依赖的源码与 git 状态；
- HBA 的 `build/hba` 为二进制交付，`loops/pgo/ba` 子命令由
  `pipeline/optimization` 编排器调用；
- 外置盘 `/media/hong/My Passport` 未挂载时，真实数据测试一律 BLOCKED。
