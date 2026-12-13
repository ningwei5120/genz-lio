# 附录 A 后端适配表（已填写：AGT GenZ Console）

> 对应需求书 `mapmakefastlio/docs/UI_CONSOLE_REQUIREMENTS.md` 附录 A。
> 实现：`apps/console/agt_genz_console/app.py`（PyQt5 薄前端）；入口：`scripts/genz_console.sh`。
> 本表所有值为本仓库（`~/aicode/agt_genz`，GenZ-LIO / genicp 全流程）实际值。

## 1. 占位符 → 本项目值

| 占位符 | 本项目值 |
|---|---|
| `{{MAPPING_CLI}}` | `scripts/run_mapping.sh`（实现 `pipeline/mapping/session_cli.py`，`exec` 传递 PID） |
| `{{MAPPING_CLI}}` 参数 | bag：`<bag> [--out <dir>]`；live：`--live [--out <dir>]`；共用：`--rate --livox-config --robot mid360_pcl\|mid360_custom --publish-freq 5/10/20/50 --frame-id --duration --sensor-stall-seconds --record-topics --setup --domain-id --rviz/--no-rviz --pgo/--no-pgo --lidar-mask=a,b,c,d,e,f --dry-run`。UI 一律传 `--out`（等价于位置参数）。 |
| `{{OPTIMIZE_CLI}}` | `scripts/optimize_export.sh`（`run` 子命令形式，实现复用 `agt_map_optimization` 编排器） |
| `{{OPTIMIZE_CLI}}` 参数 | `run --package <导出目录> --voxel <v> --eval-voxel <e> [--skip-loops] [--ascii] [--force]` |
| `{{SETUP_SCRIPT}}` | `external/genicp/install/setup.bash`（软链 `~/aicode/genicp/install/setup.bash`） |
| `{{SENSOR_OVERLAY}}` | `external/livox_ros_driver2/install/setup.bash`（软链 `~/aicode/livox`；话题查询时存在才 source） |
| `{{ROS_DOMAIN}}` | `22`（且 `ROS_LOCALHOST_ONLY=1`；可用 `AGT_GENZ_ROS_DOMAIN` 覆盖，UI 以 `--domain-id` 传给后端） |
| `{{FINISH_SERVICE}}` | `/mapping/session/finish`（`std_srvs/srv/Trigger`） |
| `{{SESSION_FILE}}` | `<输出>/session.json`（状态：`preparing`→`ready`→`replaying`/`recording`→`finishing`→`raw_bag_closed`→`draining`→`exporting`→`verifying`→`completed`；异常 `failed`、`cancelled`，`completed` 带 `artifact_path`、`artifact_verified`、`keyframe_count` 等） |
| `{{PACKAGE_DIR}}` | `<导出目录>/`（export_genz 布局：`frames/`、`pose.jsonl`、`stamps.txt`、`frames_stamps.txt`；优化另需 `<导出目录>/ks/pcd/`，由会话收尾或 `select_keyframes.sh` 生成）。**与参考实现的差异**：本项目"包"即导出目录本身，证据包在其下的 `agt_opt/`。 |
| `{{RAW_BAG_DIR}}` | `<输出>/raw_bag` |
| `{{BUNDLE_DIR}}` | `<导出目录>/agt_opt` |
| `{{METRICS_FILE}}` | `<导出目录>/agt_opt/eval/metrics.json`（三图同口径 MME/厚度/planar + loops/pgo 摘要） |
| `{{CHECKSUM_FILE}}` | `<导出目录>/agt_opt/checksums.sha256`（行格式 `{sha256}  {相对路径}`，覆盖包内全部文件，不含自身） |
| `{{RVIZ_CONFIG}}` | `pipeline/mapping/rviz/genz_lio_ros2.rviz` |
| `{{TOPIC_LIST_CMD}}` | `ros2 topic list -t` |
| `{{SENSOR_CONFIG_FILE}}` | Livox `MID360_config.json`（校验 `MID360.host_net_info.cmd_data_ip` 与 `MID360.lidar_configs[0].ip` 为合法 IPv4，且 host IP 须在本机地址列表） |
| `{{NODE_PATTERNS}}` | `run_mapping.sh`、`pipeline.mapping.session_cli`、`run_genz.sh`、`genz_lio_node`、`ros2 launch genz_lio`、`lidar_mask_node.py`、`live_supervisor.py`、`livox_ros_driver2_node`、`ros2 launch mid360_bringup`、`rosbag2_player`、`ros2 bag play`、`ros2 bag record`、`rviz2` |

## 2. 后端契约确认（需求书 §附录 A 的后端义务）

| 契约 | 本仓库实现 |
|---|---|
| 建图入口支持 `--dry-run`：只输出 JSON 计划，不启动节点、不写文件；前置检查失败退出码非 0 并在 stderr 说明 | ✅ `session_cli.build_plan` + `--dry-run` 分支；失败 `exit 2`、stderr `Mapping preflight failed: {原因}`；AC-10 测试断言输出目录未被创建 |
| 建图入口对非空输出目录直接拒绝 | ✅ `build_plan`：`输出目录非空，拒绝覆盖`（退出码 2） |
| 优化入口成功退出码 0 且产出 `eval/metrics.json` 与 `checksums.sha256`；失败退出码非 0 并在 stderr 说明 | ✅ `optimize_export.sh`：封包阶段写两文件并 `sha256sum -c` 自校验；失败 `die()` → `exit 2`、stderr `[optimize_export] FAILED: {原因}`（终止信号 `exit 143` 且不封包） |
| 会话运行在 `{{ROS_DOMAIN}}`，结束后写 `{{SESSION_FILE}}` | ✅ 环境注入 `ROS_DOMAIN_ID=22`、`ROS_LOCALHOST_ONLY=1`；`Session.mark()` 原子写 `session.json` |
| 取消或失败时不得把产物声明为已验证/已完成 | ✅ 取消 → `cancelled` + `artifact_verified=False` + 不导出；失败 → `failed`；优化入口对非 `completed` 会话直接拒绝 |
| 「停止」信号能到达真正的算法进程 | ✅ 入口链全程 `exec`；会话以独立进程组启动子进程，`SIGINT` 传送进程组，并有 `GENZ_EXPORT_DIR` 兜底清扫 |

## 3. 已知限制（如实记录）

1. 输出目录留空时后端自动生成时间戳目录，UI 无法定位 `session.json`，只展示进程日志（FR-SESSION-02 已按此处理）。
2. 雷达屏蔽 `min < max`、`mid360_custom` 不支持屏蔽等规则由后端预检，UI 不重复预检，违规时日志可见退出码 2 的原因。
3. 在线路径依赖实机 MID360；dry-run / 单测已覆盖参数与计划，实机全链路按 README 冒烟命令验证。
