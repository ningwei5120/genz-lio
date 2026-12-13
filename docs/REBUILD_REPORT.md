# REBUILD_REPORT：GenZ-LIO（genicp）建图流程重构与打包验收报告

> 规格书：`~/aicode/AGT_GENZLIO_REBUILD_SPEC.md`（唯一权威需求来源）
> 项目：`~/aicode/agt_genz`（本仓库）
> 报告日期：2026-12-11

## 0. 结论摘要

| 阶段 | 内容 | 结论 |
|---|---|---|
| P0 | 骨架 + external 引用 + 脚本壳 | **PASS** |
| P1 | 契约 + ks 选择器 + 单元/契约测试 + **A4** | **PASS** |
| P2 | 优化编排复用（export_genz 的 ks/ 直跑） | **PASS**（时长偏差见下注） |
| P3 | 建图脚本重构 + MID360 30 s 冒烟 | **PASS** |
| P4 | 真实数据全量回归（8.3） | **PASS**（全部指标勾对） |
| P5 | 报告 | 本文件 |
| 8.4 | MID360 适配专项 | 4 项 PASS，1 项 BLOCKED（1-б CustomMsg 对比无数据，见 4.1） |

一键回归复跑：

```bash
bash scripts/run_complete_mapping.sh "/media/hong/My Passport/data/2/bag" /home/hong/data2/export_genz_3
# 或分三段：
bash scripts/map_bag.sh "/media/hong/My Passport/data/2/bag" /home/hong/data2/export_genz_3
bash scripts/select_keyframes.sh /home/hong/data2/export_genz_3
bash scripts/optimize_export.sh /home/hong/data2/export_genz_3
```

## 1. 外部依赖锁定（DoD 4）

| 依赖 | 版本记录 |
|---|---|
| genicp（GenZ-LIO，ROS 2 Humble） | git HEAD `51527d09e7826ba6280e027506f04b67e9e61b0a`；工作区含导出钩子未提交改动（`ros/src/OdometryServer.cpp:55` 读 `GENZ_EXPORT_DIR`，本次部署依赖该钩子，已确认存在且生效——运行日志出现 `dense export enabled -> …`） |
| HBA 工具链 | 非 git 仓库（unversioned）；`build/hba` 二进制 SHA-256 前缀 `8288a857e044d29b`；`scripts/{rebuild_dense_map,eval_map,make_cc_ascii}.py` 按实文件使用 |
| 测试 bag | `/media/hong/My Passport/data/2/bag`：`/livox/lidar_pc2`（PointCloud2）12947 条、`/livox/imu` 258944 条、时长 1295.7 s |

未修改 genicp / HBA 源码与 git 状态（规格第 9.12 条）。

## 2. A4：ks 生成方式核实结论

对既有真实产物 `export_genz/ks`（12945 全帧 → 2589 关键帧）逐项核验：

- `ks/pose.jsonl` 的 `idx` 相对全帧差分**恒为 5**（min=max=mean=5）；
- `ks/stamps.txt` 相邻间隔**恒为 0.500 s**（10 Hz 每 5 帧取 1）；
- 关键帧间位移中位 0.339 m、最大 0.486 m（<0.5 m），**无位移阈值作用**；
- 2589 = ceil(12945/5)，精确吻合 0.5 s 纯时间阈值。

**固化策略（`contracts/keyframe_select.py`）**：自上一关键帧累计时间 ≥ 0.5 s（容差 1e-6）则入选；确定性（同输入同输出）。仓库内未找到原生成脚本，按规格 A4 以实测行为重新实现。

- 复现验证：对同一全帧导出两跑，`pose.jsonl`/`stamps.txt` sha256 完全一致；帧数 2589 与旧 ks **逐帧 idx 相等**（E2E 测试断言）。与旧 ks 偏差 0（目标 2589±2%）。
- 规格建议的"0.5 s + 位移 ≥0.5 m 双阈值"与实测不符：实测为单时间阈值；已按实测固化并在 README/契约注释记录。

## 3. 8.3 真实数据 E2E 回归（P4，全部新跑）

数据流：`bag → map_bag.sh（1× 回放，taskset 0-5 / nice 10 / read-ahead 100）→ select_keyframes.sh → optimize_export.sh`。
产物：`/home/hong/data2/export_genz_3/`（导出）与 `export_genz_3/agt_opt/`（证据包）。

| 指标 | 期望值 | 实测 | 结论 |
|---|---|---|---|
| 全帧导出 frames/ | 12945（±2%） | **12945** | PASS |
| frames_stamps 频率 | 10 Hz（±10%） | 间隔 0.090–0.110 s，中位 0.100 s；严格单调，与 pose 行对齐 | PASS |
| 关键帧 ks/pcd | ≈2589（±2%） | **2589**（indices sha256 与基线一致） | PASS |
| 回环补检 | ≈410 accepted / ≈2735 verified（±3%） | **410 / 2735** | PASS |
| PGO 误差 | ≈38543 → ≈6280（±5%） | **38543.3 → 6280.42** | PASS |
| BA | ≈432 窗口 × 2 层 | **432 chunks × 2 层**（2588/2589 帧更新） | PASS |
| 精化稠密图（voxel 0.1，全帧插值口径） | 无回环 ≈6.71 M；带回环 ≈13.39 M | **6,709,373 / 13,386,025** | PASS |
| 评估（voxel 0.2）raw | MME ≈ -1.687 / 厚 ≈ 3.68 cm | **-1.687 / 3.68 cm** | PASS |
| 评估 refined 无回环 | MME ≈ -1.403 / 厚 ≈ 4.94 cm | **-1.403 / 4.94 cm** | PASS |
| 评估 refined 带回环 | MME ≈ -0.365 / 厚 ≈ 8.09 cm | **-0.365 / 8.02 cm**（Δ0.9%） | PASS |

三图同口径（voxel 0.2）评估原始输出：`export_genz_3/agt_opt/eval/three_maps.txt`；
证据包：`agt_opt/bundle_loops/`（manifest.yaml + checksums.sha256 自校验 **OK**）与
`agt_opt/bundle_noloops/`（同上 OK）；三图点数同时报出（500000 为评估重采样上限后的样本数，
真实点数见上表）。

**P2 注**：以既有 `export_genz/ks` 为输入直跑同样全链路 PASS（loops 410/2735、PGO 同值、
全帧图 13,386,025/6,709,373、三图评估同值、封包自校验 OK）。主流程（loops bundle）耗时
662 s（≈11 min），略超规格参考的 <10 min；BA 阶段在本机约 338 s，属机器速度差异，
跑通性与证据完整性不受影响，如实记录。

## 4. 8.4 MID360 适配专项

### 4.1 输入兼容 — PCL 基线 PASS / CustomMsg **BLOCKED**
- 基线 `mid360_pcl.yaml`（PointCloud2 + per-point offset_time）：全链路（8.3）跑通，PASS。
- 变体 `mid360.yaml`（CustomMsg）：测试 bag 仅含 `/livox/lidar_pc2`（PointCloud2），无
  CustomMsg 话题。**BLOCKED（无数据）**——两路 30 s 位姿偏差 <0.1 m/1° 未验证。

### 4.2 时间戳 — PASS
`frames_stamps` 严格单调递增、无重复/回退（契约校验器强制）、中位 10 Hz、
与 `pose.jsonl` 行数及行序对齐（12945=12945=12945）。genz 日志无
`LiDAR/IMU stamps went backwards` 警告。

### 4.3 外参与 IMU — PASS
- `extrinsic_t [0.011, 0.02329, -0.04412]`、`extrinsic_r` 恒等、`extrinsic_est_en: false`
  固化于 `configs/mid360_pcl.yaml`，运行日志确认加载。
- 静态段漂移：全帧位姿中最静止的 30 s 窗口（帧 550–849，
  t=1791624328.55→1791624358.45）内相对首帧最大漂移 **0.0121 m < 0.05 m**，PASS。

### 4.4 盲区（0.3–70 m）— PASS
抽查 `frames/000000.pcd`：点距 min 0.311 m（>0.3）、max 39.2 m（<70），盲区内外点数 **0/0**；
世界系平面厚度由 raw 图评估佐证（voxel 0.2 口径 3.68 cm），无近距鬼点污染迹象。

### 4.5 算力 — PASS
- 30 s 冒烟（`GENZ_LIO_TRACE=1`）：303 帧逐帧 `Frame time` 均值 67.2 ms，
  **实时比 = 0.67 < 1**。
- 全量 1× 回放：lidar 12947 条 → 导出 12945 帧（首 2 条在 IMU 初始化前到达，属设计行为），
  无丢帧告警，taskset 0-5 + nice 10 下完成，PASS。

## 5. 测试执行记录

- `python3 -m pytest -p no:anyio -p no:cacheprovider tests/`：**24 passed**
  （单元：ks 确定性/边界/布局 9 项；契约：export 布局拒绝坏输入 9 项、证据包篡改检测 4 项；
  E2E：真实数据契约 + A4 逐帧复现 2 项）。
- 四个入口脚本 `--help` 冒烟：全部 exit 0。
- 冒烟脚本 `tests/e2e/run_smoke_mid360.sh` 的等价命令已实测：
  303 帧（30 s ±1%）、10 Hz、行数等式、无 NaN。
- 证据包 checksums 自校验：bundle_loops / bundle_noloops 均 OK（P2、P4 两套产物）。

## 6. 与规格的差异适配（不静默篡改期望值）

1. `optimize_export.sh` 在编排器（零修改复用）之外新增尾段：**全帧插值稠密重建**
   （`rebuild_dense_map.py --pcd-dir frames --kf-stamps ks/stamps.txt --poses pose_final.json`），
   使精化图口径与 8.3 基线（6.71M/13.39M 点）一致；并追加 bundle 重新封包，
   修复编排器"checksums 先于 README 写入"导致的自校验告警（不触碰编排器源码）。
2. 编排器 PYTHONPATH 指向 `pipeline/optimization/agt_map_optimization`（ROS 包内层才是
   Python 模块目录），修正此前 `No module named agt_map_optimization.cli` 的失败。
3. 规格 8.3 命令中第 1 步导出目录为 `export_genz_3`：已按原样执行；
   `export_genz/`（历史基线副本）亦完成 P2 复跑对照。

## 7. UNKNOWN / BLOCKED 清单

| 项 | 状态 | 说明 |
|---|---|---|
| CustomMsg（mid360.yaml）30 s 位姿对比 | BLOCKED | 测试 bag 无 CustomMsg 话题，缺数据 |
| 旧 ks 生成脚本原始出处 | UNKNOWN | 仓库内未找到；已按 A4 实测行为确定性重实现并逐帧复现 |
| HBA 精确版本号 | UNKNOWN | 非 git 仓库；以二进制指纹 `8288a857…` + 脚本实文件为准 |
| 2× 回放等价性 | NOT_RUN | 规格要求 1× 为准；2× 需重验 8.4-5 后方可声称等价，本次未测 |
| 初版 P2 编排器耗时 | 记录 | loops bundle 662 s（≈11 min），略超 <10 min 参考，非失败项 |

## 8. 复现要点

- 资源策略：建图与离线优化全程 `taskset 0-5` + `nice 10`；如需重编译 genicp，
  使用 `colcon build --parallel-workers 2`（12 核仅占 6 核低优先级，防死机）。
- ROS：`ROS_DOMAIN_ID=22`（可配，避开 mapmake=89 / LIO-SAM=21）；硬超时 1750 s + trap 清理。
- 证据包结构：`agt_opt/{bundle_loops,bundle_noloops}/{hba_export,logs,maps,eval,config.yaml,manifest.yaml,checksums.sha256,README.md}`，
  与 mapmake 重构规格 4.3 节一致；`agt_opt/eval/{three_maps.txt,summary.json,checksums.sha256}`。
