# Alpha

3D LiDAR 差速底盘的 Gazebo 仿真、建图与导航项目。默认车体为 TurtleBot4 Standard，沿用项目的 MID-360、IMU 和相机。

## 项目结构

`src/` 按功能分层，ROS 包名保持不变：

```text
src/
├── mapping/lio-sam/                         # 保留的 LIO-SAM 入口
├── mapping/better_fastlio2/                  # 默认 MID-360 建图与可选回环
├── interfaces/livox_ros_driver2/             # 官方 Livox 消息定义（仿真使用，不含硬件驱动）
├── localization/liorf_localization/         # 定位
├── planning/
│   ├── nav2_smac_planner/                    # 全局规划
│   └── smac_neupan_bridge/                # 差速规划接口
├── control/
│   ├── neupan_ros2/                          # 局部避障
│   └── vehicle_control/                    # 运动控制
├── bringup/                             # 系统启动编排（robot_bringup）
├── simulation/          # 仿真、模型和传感器
└── extension/
    ├── nav_status/                         # 导航状态监控
    ├── mission_manager/                    # 机器人侧任务管理
    └── area_rules/                         # 区域规则

third_party/RobotPilot/                         # 机器人网页与后端
third_party/pcd2pgm/                            # PCD 转 2D 地图工具
```

默认导航使用 Smac2D 全局规划和 NeuPAN `turtlebot4` 差速配置，控制量为线速度与角速度。底盘外廓 0.540 × 0.520 m，轮距 0.362 m，轮半径 0.070 m，速度上限 0.31 m/s、1.90 rad/s。适配与测试记录见 [差速底盘说明](docs/differential_drive.md)。

## 1. 编译

在项目根目录执行：

```bash
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential
source install/setup.bash
```

S0 平台接口、机器人事件补传与安全门禁的当前状态见 [S0 实施记录](docs/s0/S0_IMPLEMENTATION_REPORT.md)、[架构边界](docs/s0/architecture.md) 和 [协议目录](docs/s0/contracts/api-v1.md)。可用 `bash scripts/check_s0.sh` 执行本地构建与单测；需要先在 `third_party/RobotPilot/web` 运行 `npm ci`。脚本会明确跳过需要 Gazebo 运行态与实机设备的验收。

每个新终端均需加载环境：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## MID-360 仿真接口

仿真默认提供官方风格的 `/livox/lidar`（`livox_ros_driver2/msg/CustomMsg`，10 Hz）
和 `/livox/imu`（200 Hz）。**后者加速度沿用官方驱动的 g 单位**；SI 版本为
`/livox/imu_si`。兼容点云 `/points_raw` 及底盘 `/imu/data` 保持兼容。
消息包不含硬件驱动或 SDK；实机部署时需替换为官方完整驱动包。
参数依据、时间戳、内置 IMU 外参和测试方法见 [MID-360 仿真说明](src/simulation/MID360.md)。

## 2. 建图

**退出前先停车，在另一个终端保存地图和位姿。** 启动时创建的会话目录用于记录运行数据，关闭程序不会自动导出最终地图。

### 2.1 启动工厂仿真

先关闭同一 ROS 域内的旧仿真和建图实例。在终端 1 执行：

```bash
cd ~/Project/AckermannRobot
bash scripts/mapping_mini.sh
```

脚本默认加载 `factory1.world`，依次打开 Gazebo、RViz 和独立的 GNOME 键盘终端。建图使用 better_fastlio2（FAST-LIO2），输入为 MID-360 点云和雷达内置 IMU。初始化时保持车辆静止。看到 `IMU Initial Done` 后，键盘节点会等到首帧 `/Odometry` 才显示控制菜单。

以下启动方式任选一种，不要同时运行：

```bash
# 开启回环（默认关闭）
bash scripts/mapping_mini.sh loop_closure:=true

# 改用 mini 场景
bash scripts/mapping_mini.sh world:="$PWD/src/simulation/gazebo/worlds/mini/mini.world"

# 无界面运行，键盘默认跟随 gui，也可单独传 keyboard:=true 或 false
bash scripts/mapping_mini.sh gui:=false use_rviz:=false

# 已加载 ROS 工作区时，也可以直接启动
ros2 launch robot_bringup mapping.launch.py
```

建图时 `map → odom` 为恒等变换，FAST-LIO 发布 `odom → base_link`，轮速 EKF 不发布 TF。回环可能修正车辆位姿。建图期间不要同时启动自主导航。

### 2.2 键盘驾驶

点击独立键盘窗口，按住运动键。界面中的 `SET` 是当前设定值，`CMD` 是发出的指令，`Limits` 是上限。

| 按键 | 功能 |
|---|---|
| ↑ / W、↓ / S | 前进、倒车 |
| ← / A、→ / D | 原地左旋、右旋 |
| U / O、J / L | 前进转弯、倒车转弯 |
| + 或 =、- | 增减线速度，每次 0.1 m/s。默认 0.3，前进上限 1.0，倒车上限 0.5 m/s |
| ]、[ | 增减角速度，每次 0.2 rad/s。默认 0.8，上限 2.0 rad/s |
| 空格 | 立即发送零速指令 |
| Q | 仅退出键盘控制，建图继续运行 |

终端依赖按键自动重复。连续 0.4 秒没有运动按键时发送零速指令，底盘仍需减速。满速行驶时请预留制动距离。

如果已关闭键盘窗口，可在加载工作区环境后运行 `ros2 run vehicle_control arrow_key_control.py`。同一时刻只运行一个键盘节点。

### 2.3 保存地图和位姿

按空格，等机器人停稳。保持终端 1 运行，**新开终端 2**，确保两个终端使用相同的 `ROS_DOMAIN_ID`。以下命令用保存时刻创建目录，两个服务共用同一个绝对路径。

```bash
cd ~/Project/AckermannRobot
source /opt/ros/humble/setup.bash
source install/setup.bash

MAP_DIR="$PWD/maps/$(date +%Y%m%d_%H%M%S)"
echo "$MAP_DIR"

ros2 service call /save_map better_fastlio2/srv/SaveMap \
  "{resolution: 0.2, destination: '$MAP_DIR'}"

ros2 service call /save_pose better_fastlio2/srv/SavePose \
  "{resolution: 0.0, destination: '$MAP_DIR'}"
```

两个服务都会创建目标目录。短暂出现 `waiting for service to become available...` 时先等待。确认两个响应均为 `success=True`，再在终端 2 检查文件大小和点数：

```bash
ls -lh "$MAP_DIR"
grep -a -m 1 '^POINTS ' "$MAP_DIR/GlobalMap.pcd"
wc -l "$MAP_DIR/optimized_pose.txt" "$MAP_DIR/without_optimized_pose.txt"
```

| 文件 | 内容 |
|---|---|
| `GlobalMap.pcd` | 稠密关键帧地图，用于三维定位和生成二维地图 |
| `filterGlobalMap.pcd`、`SurfMap.pcd` | 按指定分辨率降采样的地图，上例为 0.2 m |
| `trajectory.pcd`、`transformations.pcd` | 关键帧轨迹和位姿 |
| `optimized_pose.txt`、`without_optimized_pose.txt` | 优化后和原始位姿记录 |

确认文件非空且地图点数大于零后，在键盘窗口按 `Q`，然后在终端 1 按 `Ctrl+C` 关闭建图。若继续驾驶并采集了新区域，退出前请重新导出。

### 2.4 查看三维点云

在项目根目录运行 `pcl_viewer maps/factory/GlobalMap.pcd`。若出现 `BadValue` 和 `X_GLXCreateContext`，可仅为查看器启用 Mesa 软件渲染：

```bash
LIBGL_ALWAYS_SOFTWARE=1 __GLX_VENDOR_LIBRARY_NAME=mesa pcl_viewer maps/factory/GlobalMap.pcd
```

若旋转或缩放卡顿，可将文件名换成降采样后的 `filterGlobalMap.pcd`。在查看器窗口中按 `H` 查看操作帮助。

### 2.5 启动与保存排查

在已加载环境的终端执行以下检查。使用 `--no-daemon` 可绕过 ROS 2 CLI 后台服务异常引起的 `!rclpy.ok()`。

```bash
echo "${ROS_DOMAIN_ID:-0}"
ros2 service list -t --no-daemon --spin-time 2 | grep -E '^/save_(map|pose) '
ros2 topic echo --no-daemon /Odometry nav_msgs/msg/Odometry --once --field header
ros2 topic echo --no-daemon /cloud_registered sensor_msgs/msg/PointCloud2 --once --field width
```

- 初始化期间短暂的 `No point, skip this scan!` 可以出现。若持续出现，检查里程计和配准点云是否有输出。
- 找不到 RViz 时，先检查其他显示器和 Gazebo 窗口后方。若 Gazebo 显示了错误场景，检查 `pgrep -a gzserver` 列出的世界文件以及各终端的 `GAZEBO_MASTER_URI`。
- 如果出现 `X_GLXCreateContext` 错误，脚本在 NVIDIA 检查失败时会尝试软件渲染。也可在关闭旧仿真后运行 `LIBGL_ALWAYS_SOFTWARE=1 __GLX_VENDOR_LIBRARY_NAME=mesa bash scripts/mapping_mini.sh`。

更多说明见 [MID-360 建图说明](src/mapping/better_fastlio2/MID360_MAPPING.md)。

## 3. 生成 2D 地图

首次使用时，在项目根目录编译转换工具：

```bash
cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build
cmake --build third_party/pcd2pgm/build -j2
```

转换脚本要求传入项目内的相对路径。在保存地图的终端 2 中运行：

```bash
bash scripts/pcd_to_map.sh "maps/$(basename "$MAP_DIR")"
```

也可以直接指定已保存的工厂地图目录：

```bash
bash scripts/pcd_to_map.sh maps/factory
ls -lh maps/factory/{GlobalMap.pcd,map.pgm,map.yaml}
```

转换成功后，同一目录会生成 `map.pgm` 和 `map.yaml`。以下导航示例使用 mini 场景。导航脚本默认加载 `mini.world`，仅更换地图目录不会切换 Gazebo 场景。

## 4. 自主导航

本项目使用 LIORF、Smac2D 和 NeuPAN 完成自主导航。

### 4.1 LIORF + Smac + NeuPAN

确认 `maps/mini/` 内已有：

```text
GlobalMap.pcd
map.pgm
map.yaml
```

终端 1 启动 Gazebo、liorf 先验地图定位和 Smac2D：

```bash
bash scripts/nav_liorf_neupan.sh maps/mini
```

终端 2 启动 NeuPAN：

```bash
bash scripts/run_neupan.sh
```

在 `http://localhost:3000/onboard` 驾驶舱中修正机器人位置并设置目标点。导航默认不启动 RViz；如需使用 RViz，可以在直接启动导航 launch 时传入 `use_rviz:=true`。

NeuPAN 导航栈的主要链路为：

```text
/goal_pose
    -> smac_neupan_bridge
    -> Nav2 planner_server + SmacPlanner2D
    -> /plan
    -> NeuPAN
    -> cmd_vel_mux → diff_drive_controller
```

其中 `src/planning/smac_neupan_bridge` 负责接收目标点、调用
`/compute_path_to_pose`、发布 `/plan`（执行路径）、`/plan_path`（预览）和全局路径剩余距离；它不是
Smac 规划器本身，也不负责局部控制。

## 5. RobotPilot 网页

首次使用先安装前端依赖，并按第 1 节编译 ROS 工作区：

```bash
cd third_party/RobotPilot/web
npm ci
cd ../../..
bash scripts/run_robotpilot.sh
```

打开 `http://localhost:3000/`。脚本同时启动前端和 ROS 后端（`127.0.0.1:5050`），按 `Ctrl+C` 一起停止。它默认面向本机仿真；建图和导航仍需分别启动。更多说明见 [RobotPilot README](third_party/RobotPilot/README.md)。

## 脚本速查

| 脚本 | 用途 |
|---|---|
| `mapping_mini.sh` | 启动 factory1.world、FAST-LIO 建图和键盘控制 |
| `pcd_to_map.sh maps/<地图名>` | 将 `GlobalMap.pcd` 转为 `map.pgm`、`map.yaml` |
| `nav_liorf_neupan.sh maps/<地图名>` | 启动仿真导航主体：LIORF 定位和 Smac 规划 |
| `run_neupan.sh` | 在另一个终端启动 NeuPAN 局部规划 |
| `run_robotpilot.sh` | 同时启动 RobotPilot 前端和后端 |

以上脚本均从项目根目录以 `bash scripts/<脚本名>` 运行。

## 单独启动仿真

仅启动 Gazebo：

```bash
ros2 launch simulation gazebo.launch.py
```

仅预览机器人模型：

```bash
ros2 launch simulation display.launch.py
```
