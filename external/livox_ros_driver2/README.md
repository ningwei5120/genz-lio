# MID360 ROS 2 Bringup Workspace

这个工作区是 `MID360` 的独立传感器 bringup 工作区，定位和
[`APP_WORKFLOW_GUIDE.md`](/home/hong/aicode/fastlivo2/APP_WORKFLOW_GUIDE.md:1)
保持一致：

- `App` 是主操作界面
- `RViz` 是标准兜底检查入口
- `/home/hong/aicode/livox` 负责提供稳定、最小化的 `MID360` 驱动与点云可视化入口

也就是说，当 `fastlivo2` 的 App 需要“连接传感器 / 数据源”时，在线 `MID360`
模式对应的底层入口，就是这里的 `mid360_driver.launch.py`。

## 1. 当前工作区包含什么

```text
/home/hong/aicode/livox
├── README.md
└── src
    ├── Livox-SDK2
    ├── livox_ros_driver2
    └── mid360_bringup
```

- `src/Livox-SDK2`
  Livox 官方 SDK2 源码
- `src/livox_ros_driver2`
  Livox 官方 ROS 2 驱动
- `src/mid360_bringup`
  当前工作区新增的轻量 bringup 包，负责：
  - `MID360` JSON 配置
  - 驱动 launch
  - RViz launch

## 2. 和 App 文档的对应关系

按
[`APP_WORKFLOW_GUIDE.md`](/home/hong/aicode/fastlivo2/APP_WORKFLOW_GUIDE.md:198)
里的在线 `MID360` 模式，这个工作区主要对应下面两步：

1. `连接传感器 / 数据源`
2. `打开 RViz2`

映射关系如下：

- `连接传感器 / 数据源`
  对应 `ros2 launch mid360_bringup mid360_driver.launch.py`
- `打开 RViz2`
  对应 `ros2 launch mid360_bringup mid360_rviz.launch.py`
- 如果你不想分两步，也可以直接用
  `ros2 launch mid360_bringup mid360_driver_rviz.launch.py`

这和 App 文档里的原则一致：

- 在线模式按步骤联动
- 不做一键把整条建图/重定位/Nav2 链路全部自动补起
- 先确认传感器数据是通的，再继续 FAST-LIVO2、重定位和导航

## 3. 安装依赖

推荐环境：

- Ubuntu 22.04
- ROS 2 Humble

安装基础依赖：

```bash
sudo apt update
sudo apt install -y \
  build-essential \
  cmake \
  git \
  python3-colcon-common-extensions \
  python3-rosdep \
  libapr1-dev \
  libpcl-dev \
  ros-humble-pcl-conversions \
  ros-humble-rviz2
```

如果机器还没初始化 `rosdep`：

```bash
sudo rosdep init
rosdep update
```

## 4. 构建工作区

```bash
cd /home/hong/aicode/livox
source /opt/ros/humble/setup.bash
colcon build --symlink-install --packages-select livox_sdk2 livox_ros_driver2 mid360_bringup
source install/setup.bash
```

## 5. 配置 MID360 网络

默认配置文件：

- [mid360_livox_config.json](/home/hong/aicode/livox/src/mid360_bringup/config/mid360_livox_config.json:1)

当前默认值已经和你这台设备对齐：

- 主机网口 IP：`192.168.1.50`
- MID360 IP：`192.168.1.117`

重点注意：

- 连接 `MID360` 的电脑网口必须配置到同网段
- 推荐明确配置成 `192.168.1.50/24`
- 不要把网卡留在异常掩码，比如 `/0`

推荐临时配置命令：

```bash
sudo ip addr flush dev <你的MID360网口名>
sudo ip addr add 192.168.1.50/24 dev <你的MID360网口名>
sudo ip link set <你的MID360网口名> up
```

常见网口名可能是：

- `enx6c1ff7654cc5`
- `enp3s0`
- `eth0`

如果要检查连通性：

```bash
ping -c 3 -I <你的MID360网口名> 192.168.1.117
```

## 6. 标准启动顺序

这部分按 `APP_WORKFLOW_GUIDE.md` 的在线 `MID360` 思路整理。

### 6.1 只启动驱动

用于先确认 `/livox/lidar`、`/livox/imu` 是否正常：

```bash
cd /home/hong/aicode/livox
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mid360_bringup mid360_driver.launch.py
```

### 6.2 只打开 RViz

当驱动已经在跑，只想单独看点云：

```bash
cd /home/hong/aicode/livox
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mid360_bringup mid360_rviz.launch.py
```

### 6.3 驱动和 RViz 一起启动

```bash
cd /home/hong/aicode/livox
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch mid360_bringup mid360_driver_rviz.launch.py
```

## 7. RViz 默认配置

当前 RViz 配置和驱动输出对齐：

- Fixed Frame: `livox_frame`
- PointCloud2 Topic: `/livox/lidar`

相关文件：

- [mid360_rviz.launch.py](/home/hong/aicode/livox/src/mid360_bringup/launch/mid360_rviz.launch.py:1)
- [display_point_cloud_ROS2.rviz](/home/hong/aicode/livox/src/livox_ros_driver2/config/display_point_cloud_ROS2.rviz:1)

如果图形环境下 RViz 打不开，可以试：

```bash
QT_QPA_PLATFORM=xcb ros2 launch mid360_bringup mid360_rviz.launch.py
```

## 8. 验证顺序

推荐按这个顺序排查，不要一上来就怀疑 RViz：

1. 先确认 `MID360` 能 ping 通
2. 再启动 `mid360_driver.launch.py`
3. 再确认 ROS 话题里是否真的有 `/livox/lidar` 和 `/livox/imu`
4. 最后再开 RViz 看点云

常用命令：

```bash
ros2 node list
ros2 topic list | grep livox
ros2 topic hz /livox/lidar
ros2 topic echo /livox/imu --once
```

如果是给 `FAST-LIVO2` 用，保持：

- `xfer_format:=0`

这样会发布 `/livox/lidar` 的 `sensor_msgs/msg/PointCloud2`，和
`fastlivo2` 当前的 `MID360` 配置一致。

## 9. 常用 launch

### 9.1 驱动 launch

- [mid360_driver.launch.py](/home/hong/aicode/livox/src/mid360_bringup/launch/mid360_driver.launch.py:1)

常用参数：

```bash
ros2 launch mid360_bringup mid360_driver.launch.py \
  config_path:=/home/hong/aicode/livox/src/mid360_bringup/config/mid360_livox_config.json \
  frame_id:=livox_frame \
  publish_freq:=10.0 \
  xfer_format:=0 \
  multi_topic:=0
```

参数说明：

- `xfer_format:=0`
  输出 `PointCloud2`
- `xfer_format:=1`
  输出 Livox 自定义 `CustomMsg`
- `multi_topic:=0`
  所有设备共用一个点云 topic

### 9.2 一体化 launch

- [mid360_driver_rviz.launch.py](/home/hong/aicode/livox/src/mid360_bringup/launch/mid360_driver_rviz.launch.py:1)

这个入口适合你平时手工联调时直接使用。

## 10. 常见问题

### 10.1 驱动启动了，但看不到点云

先分清是“RViz 问题”还是“驱动根本没发布”：

- 看 `/livox/lidar` 是否有发布者
- 看 `/livox/imu` 是否能收到数据
- 如果这两个都没有，问题在驱动或网络，不在 RViz

重点检查：

- `MID360` 是否能 ping 通 `192.168.1.117`
- 主机网口是否真的是 `192.168.1.50/24`
- 是否误配成了异常掩码，比如 `/0`
- `mid360_livox_config.json` 里的主机 IP 和雷达 IP 是否正确

### 10.2 能 ping 通，但 ROS 里没有 `/livox/lidar`

这通常说明：

- 雷达在线
- 驱动端口已经打开
- 但 SDK 没完成正常的数据流建立

优先处理顺序：

1. 重新确认网口掩码是 `/24`
2. 重新上电 `MID360`
3. 重启 `livox_ros_driver2`
4. 再看 `/livox/lidar` 和 `/livox/imu`

### 10.3 找不到 SDK 动态库

重新 source：

```bash
cd /home/hong/aicode/livox
source /opt/ros/humble/setup.bash
source install/setup.bash
```

如果还是不行，再重新构建：

```bash
colcon build --symlink-install --packages-select livox_sdk2 livox_ros_driver2 mid360_bringup
```

### 10.4 App 和这个工作区怎么配合

推荐职责分工：

- `App`
  主流程控制、地图交互、导航任务、报警
- `/home/hong/aicode/livox`
  在线 `MID360` 传感器 bringup
- `RViz`
  点云、TF、定位状态的标准兜底检查

如果 App 端在线 `MID360` 模式有问题，先回到这个工作区把传感器链路单独跑通，再回 App 继续联调。
