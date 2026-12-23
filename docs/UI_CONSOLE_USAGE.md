# AGT GenZ Console 使用说明（一页）

> 启动：`bash scripts/genz_console.sh`（`--help` 打印用法后退出码 0；需图形环境，Wayland 下可加 `QT_QPA_PLATFORM=xcb`）。
> 窗口 = 后端 CLI 管线的薄前端：不实现算法、不绕过后端校验、失败如实显示。

## 三种模式怎么用

### 1) 在线传感器建图（默认模式）
1. 「选择配置」选 Livox `MID360_config.json`（必填；host/lidar IP 需与实机一致）。
2. 设置设备/消息格式（`mid360_pcl` 基线 / `mid360_custom` 变体）、频率（5/10/20/50）、frame_id；自动结束秒数（0=手动）、IMU 停摆超时（0=关闭）、附加录制话题（雷达/IMU 必录）。
3. 输出目录可留空（后端自动生成时间戳目录），或「选择位置」指定新/空目录。
4. 可先点「预览计划（dry-run）」确认计划 JSON，再点「开始建图」。
5. 结束时三选一：点「结束录制（在线）」（后台调 `/mapping/session/finish`，自动收尾导出，**无需再点停止**）；自动结束秒数到点；或点「停止」（取消会话，**不导出**部分结果）。

### 2) 数据集建图（rosbag2 回放）
1. 「选择数据集」选含 `metadata.yaml` 的 bag 目录；设回放速率（0.1–4.0）。
2. 勾选/取消 RViz、PGO（PGO＝导出后串行执行离线优化），需要时打开雷达遮挡屏蔽并调方位/俯仰/距离。
3. 「预览计划」看参数与计划 →「开始建图」等待进入 `completed`（`session.json` 与状态徽标同步）。

> 高帧率数据集（如 MID360 50 Hz，`data7/raw_bag`）：回放默认自动使用
> `best_effort + depth 10` 的订阅 QoS（允许丢旧帧、内存有界）和 `--read-ahead 200`；
> 若机器仍跟不上可把速率降到 0.5、关闭 RViz。回放停滞超过 60 s（无新导出帧）会
> 直接报错退出，不会无限停在“回放中”。收尾会额外产出全帧聚合 `<输出>/map.pcd`。

### 3) 离线优化（导出目录 → 证据包）
1. 「选择包」选建图产出的导出目录（含 `frames/`、`pose.jsonl`，且 `ks/` 已生成）。
2. 按需调 voxel（默认 0.1/0.2）、勾选 `--skip-loops`（仅回归对照）/`--ascii`/`--force`（覆盖已有证据包，必须显式勾选）。
3. 「运行优化」→ 结束后退出码 0 且 `agt_opt/eval/metrics.json` 存在才显示「优化完成」。
4. 「查看指标」展示 MME/厚度/planar 与 loops/pgo 摘要；「校验证据包」在 `agt_opt/` 执行 `sha256sum -c`；「打开证据包」用文件管理器打开 `agt_opt/`。

## 按钮一览（17 个）

| 按钮 | 作用 |
|---|---|
| 预览计划（dry-run） | 用与正式运行完全相同的参数加 `--dry-run` 调 `run_mapping.sh`，弹窗显示命令与计划 JSON；不启动节点、不写文件 |
| 开始建图 / 停止 | 启动/终止建图会话（SIGTERM → 会话取消，不导出部分结果） |
| 结束录制（在线） | 仅 live 运行中可用；调 `/mapping/session/finish`（domain 22），自动收尾导出 |
| 打开输出目录 | 文件管理器打开输出目录（为空或不存在时给提示） |
| 刷新话题 | 在 domain 22 内 `ros2 topic list -t`，只读列出名称+类型 |
| 打开/关闭 RViz | 在 domain 22 启动 RViz 并加载 `pipeline/mapping/rviz/genz_lio_ros2.rviz`，按钮文字随状态切换 |
| 关闭所有 ROS 节点 | 二次确认后按进程名列表 `pkill -f` 清理并终止本窗口启动的子进程；取消无副作用 |
| 选择位置 / 选择配置 / 选择数据集 / 选择包 | 目录/文件对话框；路径也可手输 |
| 运行优化 / 停止优化 | 启动/终止离线优化（互斥） |
| 查看指标 | 展示 `agt_opt/eval/metrics.json`；不存在时提示先运行优化 |
| 校验证据包 | `sha256sum -c checksums.sha256 --quiet`（超时 600 s）；失败显示校验输出 |
| 打开证据包 | 打开 `agt_opt/`；不存在时提示 |

## 常见失败原因（日志与 `session.json` 为准）

| 现象 | 原因 |
|---|---|
| 「开始建图」弹警告框 | 未选 Livox 配置 / 数据集目录不存在（缺 `metadata.yaml`）/ 导出目录缺 `ks/pcd` |
| 状态 `failed` + 日志「传感器就绪超时」 | 传感器不可达或 `MID360_config.json` 的 host/lidar IP 错误（快速失败，不会空转） |
| 状态 `failed` + 「输出目录非空，拒绝覆盖」 | 换新的输出目录（UI 不会隐式覆盖） |
| 状态 `cancelled` | 点了「停止」或收到终止信号；不导出、不声明验证 |
| 优化显示「优化失败」 | 退出码非 0（见日志 `[optimize_export] FAILED:` 行）或无 `agt_opt/eval/metrics.json` |
| 「校验失败」并指出文件 | 证据包被篡改/损坏（SHA-256 不一致或未被清单覆盖） |

## 验证（无显示器可跑）

```bash
QT_QPA_PLATFORM=offscreen python3 -m pytest tests/unit/test_console_ui.py -p no:anyio -p no:cacheprovider
```

覆盖需求书 AC-01~AC-10（按钮齐全、三模式可见性、参数构建、缺输入/缺脚本、注入用例、dry-run 无副作用）。后端适配值见 `docs/UI_CONSOLE_ADAPTATION.md`。
