# AckermannRobot-3D-ROS2 — Real Vehicle Integration

本分支只保留实车部署链路，不包含 Gazebo、ros2_control 仿真控制器或仿真地图/启动脚本。

## 1. 主要组件

- `config/vehicle.yaml`：项目级车辆几何、硬限制、规划限制、导航用 MID-360s/LPMS 外参的配置源（不是 ROS package）
- `src/mapping/better_fastlio2`：建图
- `src/localization/liorf_localization`：先验地图定位
- `src/planning/nav2_smac_planner`、`src/planning/smac_neupan_bridge`：Smac 全局规划及目标/路径桥接
- `src/control/neupan_ros2`、`src/control/motion_interface`：局部规划、命令安全门及 STM32 UDP 实车接口
- `src/bringup/nav_neupan_bringup`：Smac + NeuPAN 导航栈启动包
- `src/bringup/vehicle_bringup`：共用实车传感器、运动接口和定位启动
- `src/extension/nav_status`：导航状态监控
- `src/sensors/lidar`、`src/sensors/imu`：MID-360s 启动包与 LPMS 驱动
- `src/sensors/ultrasonic_radar`：WHEELTEC S21C 六路超声波驱动（`s21c_ultrasonic`）
- `src/extension/nav_pointcloud_filter`：导航点云车体过滤
- `src/extension/area_rules`、`src/extension/mission_manager`、`src/extension/inspection_adapter` 负责区域规则、任务调度和巡检对接
- `src/RobotPilot` 提供管理界面、车载点云视图和可选的 Agent 网关

上述分类目录不是 ROS 功能包；各包名称以其 `package.xml` 为准。

## 2. 编译

建图需要 GTSAM 4.2、GeographicLib、PCL 和 OpenCV 开发包。需要先安装 Livox SDK2 和支持 MID-360s 的完整 ROS 2 驱动，并在构建前加载驱动工作区。切换自仿真分支时使用干净的构建与安装目录，避免旧的同名消息包遮蔽实车驱动。

```bash
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash  # 按实际驱动工作区路径调整
ros2 pkg executables livox_ros_driver2  # 须包含 livox_ros_driver2_node
git submodule sync --recursive
git submodule update --init --recursive
MAKEFLAGS=-j2 colcon build --base-paths src --symlink-install --allow-overriding nav2_smac_planner
source install/setup.bash
```

## 3. 项目级车辆参数

车辆物理、运动和传感器安装参数统一放在仓库根目录：

```text
config/vehicle.yaml
```

它不是 ROS package。实车启动链路把它的绝对路径传给各模块，再分别映射到 `motion_interface`、Smac + NeuPAN 导航栈、LIORF。

主要职责：

- `geometry`：车长、车宽、轴距、轮距、轮胎尺寸、前后悬
- `control_limits`：STM32 执行侧硬限制
- `planning`：Smac、NeuPAN 共用的规划/运动约束和 footprint
- `sensor_extrinsics.lidar_to_imu`：LIORF 导航用 MID-360s/LPMS 外参

当前车辆几何和 footprint 已标记为 `VERIFIED`；底盘速度/转角硬限制和 LiDAR/IMU 外参仍需要实车确认。设备 IP、端口、串口等部署参数继续留在各自驱动/接口配置中。

LIORF 使用下列外参。MID-360s 建图单独读取建图包中的实车配置。

```yaml
vehicle:
  sensor_extrinsics:
    lidar_to_imu:
      status: "VERIFIED"
      translation_xyz: [x, y, z]
      rotation_matrix: [r00, r01, r02, r10, r11, r12, r20, r21, r22]
      orientation_matrix: [r00, r01, r02, r10, r11, r12, r20, r21, r22]
```

外参未标记为 `VERIFIED` 时，LIORF 会拒绝启动。

## 4. 实车启动入口

```bash
# 终端一，保持运行。启动 MID-360s 和 S21C，不启动底盘控制。
./scripts/start_sensors.sh
# 终端二，启动建图
./scripts/start_mapping.sh
```

保持传感器运行，停止建图后可启动 Smac Hybrid-A* + NeuPAN 导航（含外置 LPMS 和底盘控制）：

```bash
./scripts/start_navigation.sh maps/my_map
```

## 5. 统一实车控制接口

最终 STM32 接口始终使用：

```text
/ackermann_cmd
  linear.x  = longitudinal speed [m/s]
  angular.z = front-wheel steering angle [rad]
```

### Smac + NeuPAN

```text
Smac Hybrid-A*
  -> /plan
  -> NeuPAN
  -> /neupan_cmd_vel_raw        (speed + steering angle)
  -> motion_interface/command_gate
  -> /ackermann_cmd
  -> motion_interface/stm32_bridge
  -> STM32
```

### S21C 六路超声波

单独运行 `ros2 run s21c_ultrasonic s21c_ultrasonic_node`，默认使用 `/dev/ttyACM0`、115200 8N1。
可在命令后添加 `--ros-args -p port:=/dev/ttyACM1` 切换串口。距离按通道顺序发布至 `/ultrasonic/distances_mm`，单位毫米。建图和导航不会自动启动该节点。

## 6. 导航车辆参数

Smac + NeuPAN 从根目录 `config/vehicle.yaml` 获取最小转弯半径、车体几何、footprint 和规划速度。

## 7. 定位与建图

导航栈使用 LIORF 先验地图定位。**实车导航前请重新测量 MID-360s 的安装位姿和相对 LPMS 的外参。** `config/vehicle.yaml` 中 `sensor_mounting.lidar` 和 `sensor_extrinsics.lidar_to_imu` 暂存旧禾赛数值，状态为 `NOT VERIFIED`，会阻止使用旧参数启动导航。单独查看雷达和建图不依赖这些参数。

### 7.1 启动建图（先在另一终端运行 `./scripts/start_sensors.sh`）

建图使用 **MID-360s + 内置 IMU**，复用已运行的 Livox 驱动，启动 Better FAST-LIO2 和 RViz，不启动底盘控制。主机雷达网口 IP 为 `192.168.1.5`，雷达 IP 为 `192.168.1.180`。启动时保持静止，IMU 初始化完成后再推车。

```bash
cd ~/AckermannRobot
./scripts/start_mapping.sh
# 可选，外置 LPMS-IG1（仅适用于参考工程中的安装关系）
MAPPING_IMU=lpms ./scripts/start_mapping.sh
```

第一条命令检测到已有建图节点时只打开 RViz。详细参数、外参和测试见 [MID-360s 实车建图](src/mapping/better_fastlio2/MID360_MAPPING.md)。导航通过 `mid360_nav_cloud` 生成带 ring/time 的 `/lidar_points`，定位仍使用外置 LPMS。

### 7.2 保存点云地图（终端二）

完成采集后停稳车辆，**保持建图节点运行，先保存地图，再按 Ctrl+C**。另开一个终端执行以下命令。每次使用新的时间戳目录，避免覆盖已有地图。

```bash
cd ~/AckermannRobot
source /opt/ros/humble/setup.bash
source install/setup.bash
map_dir="maps/$(date +%Y%m%d_%H%M%S)"
ros2 service call /save_map better_fastlio2/srv/SaveMap \
  "{resolution: 0.2, destination: '$PWD/$map_dir'}"
ls -lh "$map_dir/GlobalMap.pcd"
```

确认服务返回 `success=True` 且 `GlobalMap.pcd` 文件大小大于零后，回到启动建图节点的终端按 `Ctrl+C`。若返回 `success=False`，请保留建图进程，检查是否已生成关键帧及目标目录是否可写，再重试。

### 7.3 转换为二维导航地图（可选）

在终端二继续操作，沿用上一步的 `map_dir`。首次使用前编译转换工具。

```bash
cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build
cmake --build third_party/pcd2pgm/build
```

执行以下命令，在点云地图所在目录生成 `map.pgm` 和 `map.yaml`。

```bash
bash scripts/pcd_to_map.sh "$map_dir"
```

## 8. 地图

`maps/` 只用于存放实车地图。导航目录应包含：

```text
map.yaml
map.pgm
GlobalMap.pcd
```

## 与 main 的功能同步

本次对齐基线为 `origin/main@ae60b74`。后续移植时，RobotPilot 源码从主干的 `third_party/RobotPilot` 对应到本分支的 `src/RobotPilot`。

| 功能 | 实车接入方式 |
| --- | --- |
| 导航结果 | Smac 路径标识与 NeuPAN 控制器反馈配对，结合停车状态确认到达 |
| 区域规则 | 使用车辆轮廓与余量计算覆盖半径，以 `rear_axle_link` 为基准，速度来自 LIORF 的 `/odom` |
| 软件停车 | `motion_interface` 通过 `/safety/software_stop/request` 接收请求，状态默认保存在 `~/.ros/software_stop.json`。解除后需新速度指令。软件停车不能替代硬件急停 |
| RCS | MQTT 桥接独立启动，默认不连接调度服务器。配置及支持范围见 [任务管理说明](src/extension/mission_manager/README.md) 和 [协议设计](docs/巡检机器人接口设计说明.md) |

在已构建的 ROS 2 工作区根目录，使用 Node.js 22 环境准备管理界面。本机可用 `conda activate robotpilot`。以下命令构建前端并启动本地开发界面。

```bash
npm ci --prefix src/RobotPilot/web
npm run build --prefix src/RobotPilot/web
bash scripts/run_robotpilot.sh
```

启动脚本设置 `ACKERMANN_ROBOT_WS`，Flask 优先读取该工作区的 `src/RobotPilot/web/build`。独立部署时，先运行 `bash src/RobotPilot/scripts/sync_frontend_to_ros.sh` 再重新构建 `robotpilot_ui_package`。默认禁用电池数据源，实车任务所需电量必须由有效的硬件数据提供。

Agent 网关和 MCP 按需安装。分别运行 `npm ci --prefix src/RobotPilot/agent-gateway` 与 `uv sync --project src/RobotPilot/alpha-mcp --locked`，入口为 `scripts/run_pi_gateway.sh` 和 `scripts/run_alpha_mcp.sh`。
