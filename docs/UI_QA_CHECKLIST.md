# UI 检测清单（对照 `mapmakefastlio/docs/UI_QA_CHECKLIST.md`）

> 本项目（agt_genz）逐项核对 P0–P3 的结果与修改记录。
> 测试基线：`QT_QPA_PLATFORM=offscreen python3 -m pytest tests/unit tests/contract -p no:anyio -p no:cacheprovider`。

## 结论汇总

| 级别 | 条目 | 本项目状态 |
|---|---|---|
| P0 | 6 | ✅ 6/6（P0-1 通用归一化、P0-2 Fixed Frame=world 契约、P0-3 静态外参 TF、P0-4 sim time、P0-5 host IP 校验、P0-6 输出预检） |
| P1 | 10 | ✅ 10/10 |
| P2 | 3 | ✅ 3/3 |
| P3 | 4 | ✅ 3/4；P3-1（独立录制模式）N/A：本需求书为三模式（live/bag/optimize），live 已全程录制 raw_bag |

## P0

| 条目 | 本项目落点 | 测试 |
|---|---|---|
| P0-1 负值参数 | `session_cli._normalize_argv` / `_is_negative_value`（通用规则：任意 `--opt` 后的负数值改写成 `--opt=值与`；不误伤 `-h`/`-n`）；UI 用 `--lidar-mask=` 等号形式 | `test_backend_rules.TestNormalizeNegativeValues`（8 例） |
| P0-2 Fixed Frame | `pipeline/mapping/rviz/genz_lio_ros2.rviz` → `Fixed Frame: world`；与 `OdometryServer.hpp` 的 `world_frame="world"` / `odom_frame="camera_init"` / `body_frame="body"` 对齐；契约测试断言 RViz 话题都在节点发布列表中 | `test_backend_rules.TestRvizAndSimTime` |
| P0-3 静态外参 TF | 新增 `pipeline/mapping/frame_tf.py`（`matrix_to_quaternion` / `load_extrinsic` / 节点 `genz_sensor_extrinsic_tf`）；`build_plan` 生成 `processes['extrinsic_tf']`（恒等外参不发布）；bag/live 两条路径都启动 | `test_backend_rules.TestStaticExtrinsicTf` |
| P0-4 sim time | `run_genz.sh` 回放模式传 `use_sim_time:=true` 并给 `ros2 bag play` 加 `--clock`；`odometry.launch.py` 增加 `use_sim_time` 参数（genz 节点与 RViz 同源），install 副本已同步；控制台 `_rviz_command` 仅 bag 模式追加 `--ros-args -p use_sim_time:=true` | `test_bag_mode_uses_sim_time_and_publishes_clock`、`test_rviz_command_direct_and_sim_time` |
| P0-5 host IP 归属 | 新增 `pipeline/mapping/live_source.py`（`host_ip_owned` UDP bind 探测、`require_host_ip_owned` 可操作错误、`probe_sensor_ip` / `arp_neighbors` / `format_probe_report`）；**dry-run 保持纯静态**，非 dry-run 在创建目录/进程前以退出码 2 拒绝 | `test_session_cli.test_live_host_ip_not_local_rejected`、`test_backend_rules.TestHostIpOwnership`、`test_probe_sensor_ip_*` |
| P0-6 输出预检 | 后端 `check_output` + `output_inside_input`（单引号/换行/非目录/非空/父路径非目录/落在读入输入内）；UI `_output_dir_problem` + `_input_path` 与后端全规则对齐，预览与开始两处都拦截 | `test_backend_rules.TestOutputPreflight`、`test_output_dir_problem_rules`、`test_output_problem_blocks_preview_and_start` |

## P1

| 条目 | 本项目落点 | 测试 |
|---|---|---|
| P1-1 清理复位 | `_kill_ros_nodes` → `_reset_controls`（进程引用置空、RViz 按钮文案、开始/停止/结束/优化按钮、模式下拉、状态/阶段标签全部复位）；SIGINT 优先 | `test_kill_ros_nodes_resets_ui_state` |
| P1-2 包装器 | `_start` / `_start_optimize` 一律 `exec`；`_rviz_command` 直连 `exec rviz2`（不经 `ros2 run`） | `test_start_and_optimize_use_exec_direct`、`test_rviz_command_direct_and_sim_time` |
| P1-3 互斥/锁定模式 | `_start` 检查 `optimize_process`、`_start_optimize` 检查 `process` 并警告；运行中 `mode_combo.setEnabled(False)`，完成/停止/清理后解锁 | `test_start_blocked_while_optimize_running`、`test_optimize_blocked_while_mapping_running`、`test_mode_combo_locked_while_running` |
| P1-4 取消≠失败 | `_optimize_cancelled` 标记；`_stop_optimize` 置位；`_optimize_finished` 先判取消再判退出码 → 「已停止优化」 | `test_optimize_locks_mode_and_stop_resets_with_flag`、`test_optimize_finished_cancelled_not_failed` |
| P1-5 隐藏控件不泄漏 | `build_mapping_arguments` 仅在 `live/bag` 模式附加 `--lidar-mask=`；优化参数保留在 optimize 分支 | `test_hidden_optimize_checkboxes_do_not_leak` |
| P1-6 自动路径反查 | `_detected_output()` 从日志 `Output: <dir>` 解析（要求 `session.json` 存在）；`_open_output` 与 `_poll_session` 均回退使用 | `test_open_output_falls_back_to_detected_timestamp_dir` |
| P1-7 模式分支完整 | `_update_mode` / `_update_status_bar` 枚举 live/bag/optimize；`_start` 按模式集合启用 `finish_button` | `test_mode_switch_visibility` |
| P1-8 显式分支 | `build_mapping_arguments` 显式 `live` / `bag` / `optimize`(拒绝) / 未知(报错)，无 `else` 兜底 | `test_unknown_mode_rejected_not_treated_as_bag` |
| P1-9 shell 选项污染 | `run_genz.sh`、`session_cli.load_ros_env`、控制台命令链（`_rviz_command` / `_refresh_topics` / `_finish_live`）在 source 前 `set +u` | 源码/命令链断言 |
| P1-10 错误可执行 | 警告/错误给出「打开哪个文件 → 改哪个字段 → 改成什么」；新增「检测传感器 IP」按钮（`_probe_sensor_ip` + `live_source.probe_sensor_ip`） | `test_warning_messages_are_actionable`、`test_probe_sensor_ip_reports_host_ownership` |

## P2

| 条目 | 本项目落点 | 测试 |
|---|---|---|
| P2-1 测试按语义选控件 + 确定性 | 新增 `select_mode(window, mode)` 用 `mode_combo.findData()`；modal 弹窗用 `patched_dialogs` fixture 全屏蔽（offscreen 不挂起） | 全量 `tests/unit/test_console_ui.py` |
| P2-2 默认配置不混现场值 | 新增 `configs/livox/MID360_config.json`（官方 IP `192.168.1.5`/`192.168.1.12`）与 `MID360_lab_config.json`（实机 `192.168.1.50`/`192.168.1.117`）分离 | `test_default_livox_template_uses_official_ips` |
| P2-3 清理名单 | `ROS_NODE_PATTERNS` 增补 `frame_tf.py`、`genz_sensor_extrinsic_tf` | `test_cleanup_patterns_cover_new_nodes` |

## P3

| 条目 | 本项目落点 | 测试 |
|---|---|---|
| P3-1 独立录制模式 | N/A：需求书三模式；live 模式全程录制 `<output>/raw_bag` 并可回放 | — |
| P3-2 文案随模式 | `_preview_plan` 标题按模式（在线建图计划 / 数据集建图计划）；状态栏按模式显示 | `test_preview_title_mentions_mode` |
| P3-3 默认输入预选 | `_default_livox_config()` 遍历 `configs/livox/*.json`，选第一个 `host_ip_owned` 为真的 | `test_default_livox_config_preselects_owned_host` |
| P3-4 已知退出码说明 | `session_cli.describe_exit_code`：驱动 11/-11 追加「已知退出崩溃，不影响录制/建图」说明并输出 WARN | `test_exit_code_11_friendly_description` |

## 实测

- `QT_QPA_PLATFORM=offscreen python3 -m pytest tests/unit tests/contract -p no:anyio -p no:cacheprovider` → **117 passed**（改动后含新增 60 项）。
- 真实数据冒烟（`run_mapping.sh <bag> --out /tmp/agt_smoke_qa --duration 12 --no-rviz --no-pgo`）：`COMPLETED`、135 帧 / 27 关键帧；`genz_sensor_extrinsic_tf` 已启动并发布 `body -> livox_frame` 静态 TF；`bag play --clock` 与 `use_sim_time:=true` 生效。
