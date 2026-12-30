# Alpha · 巡检机器人命令速查

[建图](#mapping) · [保存地图](#save) · [PCD 转 PGM](#bundle) · [导航](#simulation) · [场景](#worlds) · [首次构建](#build) · [排错](#troubleshooting) · [专项文档](#data)

## 终端初始化

在项目根目录执行。首次使用先[构建工作区](#build)。每个新终端都执行以下命令，确保 ROS 域一致。已有配对地图可直接跳到[导航](#simulation)。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROBOT_ID=robot-001 ROS_DOMAIN_ID=0 ROBOT_MODE=simulation
```

<a id="mapping"></a>
## 1. 建图

终端 1 先关闭已有的导航和 Gazebo，再启动建图。以下以工厂场景为例。

```bash
bash scripts/run_mapping.sh factory
```

等待 IMU 初始化。方向键驾驶，`+` / `-` 调速，空格停车。**保存前不要关闭建图进程。**

<a id="save"></a>
## 2. 保存地图和位姿

终端 2 完成[终端初始化](#终端初始化)后执行。默认创建带时间戳的新目录，直接退出建图不会保存点云。

```bash
source install/setup.bash
MAP_DIR="maps/factory_$(date +%Y%m%d_%H%M%S)"
echo "$MAP_DIR"
ros2 service call /save_map better_fastlio2/srv/SaveMap "{resolution: 0.2, destination: '$PWD/$MAP_DIR'}"
ros2 service call /save_pose better_fastlio2/srv/SavePose "{resolution: 0.0, destination: '$PWD/$MAP_DIR'}"
```

两个服务都返回 `success=True` 后，在终端 1 按 `Ctrl+C` 关闭建图。

<a id="bundle"></a>
## 3. PCD 转 PGM

终端 2 继续执行。脚本读取 `GlobalMap.pcd`，在同一目录生成或覆盖 `map.pgm`、`map.yaml` 和 `map.bundle.json`。

```bash
bash scripts/pcd_to_map.sh "$MAP_DIR"
```

转换已有地图时，直接指定包含 PCD 的相对目录。例如：

```bash
bash scripts/pcd_to_map.sh maps/factory
```

<a id="simulation"></a>
<a id="maps"></a>
## 4. 启动导航

在三个已初始化的终端依次启动。Git 仓库不含 PCD，请确认地图目录内有上述四个文件。

**导航终端 1**　启动 Gazebo、定位、全局规划和任务管理。刚完成转换时，在保留 `MAP_DIR` 的终端执行：

```bash
bash scripts/nav_fastlio2_neupan.sh "$MAP_DIR" factory
```

使用已有地图时，按地图目录和对应场景选择一条命令：

```bash
bash scripts/nav_fastlio2_neupan.sh maps/factory factory
# 或
bash scripts/nav_fastlio2_neupan.sh maps/mini mini
```

**导航终端 2**　启动 NeuPAN 局部避障。

```bash
bash scripts/run_neupan.sh
```

**导航终端 3**　启动 RobotPilot。

```bash
bash scripts/run_robotpilot.sh
```

打开 [RobotPilot 驾驶舱](http://localhost:3000/onboard)，加载对应地图并设置初始位姿。确认定位稳定、地图配对就绪后再下发任务。退出前先取消任务，停稳后在各终端按 `Ctrl+C`。关闭网页不会取消任务。

<a id="worlds"></a>
## 查看仿真场景

```bash
bash scripts/run_mapping.sh --help
bash scripts/nav_fastlio2_neupan.sh --help
```

场景可用 `mini`、`factory` 或自定义 `.world` 路径。切换场景前先停止导航和 Gazebo。

<a id="build"></a>
## 首次构建

准备 ROS 2 Humble、colcon、已初始化的 rosdep、GTSAM、Gazebo Classic、RViz 2 和 GNOME Terminal。前端需要 Node.js 20.19+ 或 22.12+ 和 npm，NeuPAN 使用 Conda 和 Python 3.10。

在未激活 Conda 环境的终端执行。已有可用的 `neupan` 环境时跳过两条 Conda 命令。

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src third_party/RobotPilot/ros2/src --ignore-src -r -y
sudo apt install python3-paho-mqtt ros-humble-tf2-ros-py python3-psutil tzdata
(cd third_party/RobotPilot/web && npm ci)
conda create -n neupan python=3.10 pip -y
conda run -n neupan python -m pip install -r third_party/NeuPAN/requirements.txt
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential
cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build
cmake --build third_party/pcd2pgm/build -j2
```

导航默认启动本体日志服务。首次运行或更换机器人编号时，为运行账号创建日志目录。

```bash
export ROBOT_ID=robot-001
sudo install -d -m 0750 -o "$(id -un)" -g "$(id -gn)" "/var/log/robot/$ROBOT_ID"
```

<a id="troubleshooting"></a>
## 常见问题

| 现象 | 检查方法 |
|---|---|
| 服务类型无效 | 执行 `source install/setup.bash`，再用 `ros2 pkg prefix better_fastlio2` 检查 |
| 等待保存服务 | 比较两个终端的 `echo "$ROS_DOMAIN_ID"`，执行 `ros2 service list -t \| grep save` |
| 地图配对失败 | 运行 `ros2 topic echo /localization/map_bundle --once`，根据 `reason` 核对文件来源和地图 ID |
| 初始定位后没有位姿 | 检查 `/points_filtered`、`/livox/imu` 和 `/fastlio2/base_odom`，确认初始位姿与场景一致 |
| 任务无法启动 | 查看 `/mission/state`、`/safety/software_stop/state`、`/battery/state` 和 `/area_rules/control` |

<a id="data"></a>
## 专项文档

- **机器人与仿真**　[差速底盘](docs/differential_drive.md) · [车辆参数](docs/vehicle_parameters.md) · [MID-360](src/simulation/MID360.md) · [ROS 话题](docs/topic_info.md)
- **导航与任务**　[NeuPAN 配置](src/control/neupan_ros2/config/robots/turtlebot4/README.md) · [区域规则](src/extension/area_rules/README.md) · [任务管理](src/extension/mission_manager/README.md)
- **平台与运维**　[RobotPilot](third_party/RobotPilot/README.md) · [RCS 接入](src/extension/rcs_bridge/README.md) · [本体日志](src/extension/robot_log_manager/README.md) · [巡检接口](docs/巡检机器人接口设计说明.md)
