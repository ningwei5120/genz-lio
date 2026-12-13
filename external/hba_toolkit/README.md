# HBA — 离线全局地图优化（位姿 + 点云联合精化）

把 LiDAR-inertial 里程计（LIO-SAM / GenZ-LIO 等）导出的"关键帧稠密点云 + 位姿"
做全局后端优化，产出**全局一致的稠密点云地图**。

```
export (pcd/ or frames/ + pose.json* + loops.jsonl)
  └─ pgo   批量位姿图优化（GTSAM, 里程计边+回环边+鲁棒核）      → pose_pgo.json
     └─ ba  分层窗口点面 BA（Ceres, 位姿+点云联合优化）          → pose_final.json
        └─ rebuild  全帧稠密重建（精化位姿插值 + 流式体素融合）   → global_map_refined.pcd
```

## 算法

1. **PGO**（`src/pgo.cpp`）：以导出位姿构造里程计边（相邻帧相对位姿），
   回环边来自导出器的 `loops.jsonl`（LIO-SAM 的 BetweenFactor 约定：
   rel = T_from⁻¹·T_to），Huber 鲁棒核 + Levenberg-Marquardt 批量优化。
   没有回环的导出（如 GenZ-LIO）可先用 `hba loops` 检测。
2. **回环检测**（`src/loops.cpp`）：Scan Context 描述子（20×60，max-height）
   + 位姿距离门限候选 + GICP 几何验证（fitness 阈值），输出与 LIO-SAM 相同
   格式的 `loops.jsonl`，供 PGO 使用。
3. **分层窗口点面 BA**（`src/ba.cpp`，"HBA-lite"）：
   轨迹切成重叠窗口（默认 12 帧、步长 6），每窗口内对每帧的降采样点做
   point-to-plane 残差（kNN=5 拟合局部平面，排除自身帧的点），Ceres 联合优化
   窗口内各帧位姿（窗口首帧固定）；重叠窗口产生的单帧修正量（平移均值 +
   四元数平均）全局平均后应用。两级金字塔（体素 0.6→0.3 m）由粗到精。
   点云的"联合优化"通过位姿沿局部平面法向的自由度实现：墙面点位被拉回
   同一平面，双墙/重影消解。
3. **稠密重建**（`scripts/rebuild_dense_map.py`）：把精化位姿按时间戳做 SE(3)
   插值（平移线性 + 四元数 Slerp）到每一帧，变换全部帧点云，流式体素
   （开放地址哈希网格）融合后输出单张 PCD。

## 构建

```bash
source /opt/ros/humble/setup.bash     # 提供 GTSAM（ros-humble-gtsam）
mkdir -p build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release
make -j$(nproc)
```

依赖：Eigen3、PCL、Ceres（apt libceres-dev）、GTSAM（ROS humble 包）。
稠密重建脚本只依赖 numpy。

## 用法

> 留出验证后（见下文"测试记录"开头的验收口径更正）：推荐**只跑 BA**（`--poses`
> 指向原始位姿 `pose.jsonl`/`pose.json`），PGO 默认不启用。`hba run`、`hba loops`、
> `hba pgo` 仍可用，但 PGO 结果需以留出重访对内点率验收，不能以图残差下降验收。

```bash
# 一键：PGO + BA + 稠密重建
scripts/run_pipeline.sh /home/hong/data2/export_liosam

# 分步
build/hba loops --dir <export>           # 无回环的导出先做回环检测 -> loops.jsonl
build/hba pgo  --dir <export>            # -> <export>/pose_pgo.json
build/hba ba   --dir <export> --poses <export>/pose_pgo.json   # -> pose_ba.json
build/hba run  --dir <export> --out <export>/pose_final.json   # pgo+ba
python3 scripts/rebuild_dense_map.py \
    --pcd-dir <export>/frames --stamps <export>/frames_stamps.txt \
    --kf-stamps <export>/stamps.txt --poses <export>/pose_final.json \
    --voxel 0.1 --out <export>/hba/global_map_refined.ply

# 地图质量评估（MME / 平面厚度）
python3 scripts/eval_map.py <map1.ply|.pcd> [<map2> ...]

# 格式转换（CloudCompare 老版本/无 PCL 插件时用 PLY）
python3 scripts/convert_map_format.py --dir <export>/hba
```

`--out` 以 `.ply` 结尾时输出 PLY（CloudCompare 原生可读），否则输出 binary PCD。

导出目录格式（与 liosam `config/params_export.yaml`、genz-lio `GENZ_EXPORT_DIR`
一致）：

| 文件 | 内容 |
|---|---|
| `pcd/XXXXXX.pcd` | 关键帧稠密去畸变云（lidar 系），与 `pose.json*` 一一对应 |
| `frames/*.pcd` | 每帧稠密去畸变云（可选，稠密重建用；liosam 由 `kfExportAllFrames` 开启） |
| `pose.jsonl` / `pose.json` | 位姿，`{"idx":..,"tx":..,"ty":..,"tz":..,"qw":..,"qx":..,"qy":..,"qz":..}` |
| `stamps.txt` | 关键帧/每帧时间戳（秒） |
| `frames_stamps.txt` | 每帧时间戳（与 frames/ 对应） |
| `loops.jsonl` | 回环 `[from,to,tx,ty,tz,qx,qy,qz,qw]`（可选） |

## 输出

- `hba/pose_final.json` — 精化后的关键帧位姿（HBA 格式，可用于回灌任何建图流程）
- `hba/global_map_refined.ply`（或 `.pcd`）— **最终优化后稠密点云地图**
  （PLY 用 CloudCompare 直接打开；PCD 需要 CloudCompare 带 PCL 插件）

## 参数建议

- `--voxel`（BA 体素）：默认 0.3；稠密雷达/小场景 0.2，稀疏 0.4。
- `--window/--stride`：窗口越大越稳但越慢；默认 12/6。
- `--points`：每帧参与 BA 的点数上限（默认 1500），越大越精细越慢。
- `--plane-ratio`：平面接受阈值 λ0/λ1（默认 0.15），噪声大时放宽。
- 地图体素 `--voxel 0.1`（重建脚本参数）：0.05 更稠密但文件更大。

## 测试记录：数据集 data/2（`/media/hong/My Passport/data/2/bag`，livox mid360 pc2 + imu，21.6 min）

> **验收口径更正（2026-12，留出验证后；以下记录的解读以此为准）**
>
> - 留出验证（时间间隔 ≥20 s 的重访关键帧对，排除所有回环约束对及其 ±2 邻居，15 cm 内点率）表明：在 data/2 上 **PGO 没有带来改善**——30 余种配置（回环阈值 0.3→0.02、与里程计一致性门禁、Huber k、里程计 σ）下改善对数均为 0%，默认配置使 GenZ 31–51% 的重访对变差；**BA 为中性**（位姿位移 1–2 cm，改善 0%、变差 0%）。
> - 因此表中"PGO 误差"只是**位姿图残差**，不是地图质量证据；"点数/覆盖面积翻倍"来自轨迹被回环推开（平均 1.7 m、最大 6.6 m），不能解释为真实覆盖增大。
> - 使用建议：**默认只跑 BA，PGO 关闭**；启用 PGO 必须先加回环一致性门禁（与里程计比较 dt ≤0.5 m、dθ ≤2°）并收紧里程计 σ（≤2 mm），且以留出重访对内点率作为验收指标。
> - 验证脚本与中间结果：`/home/hong/data2/{heldout_symmetric,gate_sweep,loop_sweep,traj_crosscheck}.py`、`/media/hong/My Passport/data/2/loopfix/`。

| 指标 | LIO-SAM 管线 | GenZ-LIO 管线 |
|---|---|---|
| 导出帧数 | 11044（QoS 背压丢弃约 15%） | 12945（基本全量） |
| 关键帧数 | 1177（1 m 间隔） | 2589（全帧 1/5 抽稀） |
| 回环约束（未门禁的原始检出数） | 563 条（SLAM 自带回环；38 条与里程计偏差 >0.2 m） | 410 条（`hba loops`：Scan Context + GICP，2735 次验证；236 条与里程计偏差 >0.2 m） |
| PGO 图残差（非质量指标） | 2004 → 916 | 38543 → 6280 |
| BA | 2 层，196 窗口 × 2 迭代 | 2 层，432 窗口 × 2 迭代 |
| 优化后稠密图（voxel 0.1） | 8.42 M 点 / 129 MB | 13.39 M 点 / 205 MB（带回环修正） |
| 优化前基线同分辨率 | 7.70 M 点 | 5.61 M 点 |

GenZ-LIO 未开回环时中间结果 6.71 M 点，开回环后 13.39 M 点。留出验证表明这
一翻倍来自轨迹被回环推开（平均 1.7 m、最大 6.6 m），**不能解释为真实覆盖面积
增大或漂移收敛**；此前"点数增加是漂移叠加的虚假密度被还原"的说法已被否定。

### 地图一致性指标（统一 0.2 m 体素后 kNN 采样，MME 越低越好）

| map | MME | 平面厚度 cm |
|---|---|---|
| liosam raw | -1.196 | 5.64 |
| liosam refined | -1.076 | 5.99 |
| genz raw | -1.687 | 3.68 |
| genz refined (no loops) | -1.403 | 4.94 |
| genz refined + loops | -0.365 | 8.09 |

注意：该指标对采样密度敏感，漂移叠加的地图会因"体素去重"人为变"锐"，
不能单独作质量判据；建议结合 CloudCompare 截面目视对比。更可靠的验收指标是
**留出重访对内点率**（见本节开头的验收口径更正）。留出验证表明：LIO-SAM 最终
轨迹与 GenZ 原始里程计在重访对上的内点率同档（82–85%），外部 PGO 未带来改善，
GenZ 的外部回环修复亦未带来改善。

### mapmake（AGT LIO–PGO Mapping，FAST-LIVO2 LIO-only）管线测试

- 运行方式：`bash scripts/run_mid360_mapping.sh` 自带 preflight 在无 Livox CustomMsg
  的 bag 上自动识别为 `lio_odom` 模式（`/livox/lidar_pc2` + 录制里程计
  `/fastlio2/lio_odom`），跳过 FAST-LIVO2 前端、直接走归一化适配器 + 关键帧导出。
- 本机适配：原 profile 固定了原开发机路径（`/home/yangxuan/...`）。新增本地 profile
  `data/2/backends/fast_livo2_lio_local.yaml`（指向本机 `~/aicode/fastlivo2` 的
  可执行与 `setup_path`，因本机无 git 历史改用 `source_files_sha256` 固定来源），
  通过 `--backend-profile` 传入，未修改仓库原配置。
- 运行结果：2× 回放 21.6 min bag，捕获 **1433 个关键帧**，产出 `map_package`
  （`patches/` 1433 个 PCD + `poses.txt/poses_timed.txt` + `map.pcd` 28.66 M 点）。
- **仓库自带校验 FAILED（属容差问题，非几何错误）**：`map/patch/pose geometry
  differs by more than 5e-06 m at keyframe 328`。实测全包重投影最大偏差
  **1.47e-05 m（≈15 μm）**，正是 float32 在 280 m 坐标尺度下的正常舍入
  （该尺度 float32 分辨率约 34 μm），仓库 5 μm 容差对本数据范围过严。
- HBA 管线（同一流程）：`hba loops` 检出 **39 条**回环（663 次 GICP 验证）；
  PGO 图残差（非质量指标）**5924 → 585**；BA 239 窗口 × 2 层；精化位姿重建稠密图
  **4.58 M 点**（voxel 0.1，`patches` 模式）；包内 `map.pcd` 同分辨率基线 4.31 M 点。
- 评估（voxel 0.2 统一口径）：基线 MME -1.561 / 厚度 4.27 cm；
  精化后 -1.358 / 4.43 cm（密度口径差异见上文注意事项）。
- 产出于 `data/2/mapmake_run2/map_package/hba/`（`global_map_refined.ply`、
  `pose_final.json`）与 `map_raw_voxel01.ply`（CloudCompare 可直接打开）。

### 官方 HKU HBA（RA-L 2023）对照实验

脚本：`scripts/run_official_hba_docker.sh`（ROS1 Noetic docker 内自动
clone → catkin_make → 连续 3 轮 `roslaunch hba hba.launch`）。

- 构建：成功（与本地镜像 `ros1_backup` 配合，需移除依赖 Ceres 的
  `visualize_map` 可视化目标）。
- 运行：**在本机（15 GB RAM）无法完成**——`hba` 节点即使输入降采样到
  0.2 m、`thread_num=1`、300 关键帧子集，RSS 仍涨至 ~8–11.8 GB 被内核
  OOM 杀死（`journalctl -k` 可见 `Out of memory: Killed process ... (hba)`），
  位姿输出与输入完全一致（未产生优化）。scripts 已保留完整复现流程，
  换更大内存的机器（或加 swap）即可直接复测。

### 产物（CloudCompare 直接可开）

- `export_liosam/hba/global_map_refined.ply`（8.42 M 点）
- `export_liosam/hba/global_map_slam_raw.ply`（对照）
- `export_genz/hba/global_map_refined_loops.ply`（13.39 M 点，最终版）
- `export_genz/hba/global_map_refined.ply`（未开回环版）
- `export_genz/hba/global_map_odom_raw.ply`（对照）
- 同目录仍有同名 `.pcd`（binary PCD，需要 CloudCompare 带 PCL 插件才能读；
  读不了请用 `.ply` 或 `scripts/convert_map_format.py --dir <dir>` 转换）

### CloudCompare 兼容（qPCL 插件问题）

若 CloudCompare 读 `.pcd`/`.ply` 报 "the third-party library ... has failed"，
说明其 qPCL 插件（PCL/VTK）加载失败，而非文件损坏（已用 PCL 官方读取器验证
全部文件 `rc=0` 可读）。对策：

- 使用 `scripts/make_cc_ascii.py` 生成的 `*_ascii.ply`（ASCII PLY，任何 CC 构建
  都能读）或 `*.xyz`（CloudCompare "ASCII cloud" 向导导入，完全绕开插件）；
  已为全部交付地图生成。
- 或在 CC 安装目录 `plugins/` 中禁用 `libqPCL.so` / `qPCL_plugin.dll`，让原生
  过滤器接管；重装官方完整安装包也可修复插件。
