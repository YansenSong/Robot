# FAST-LIO2 建图与定位

两种模式共用 `better_fastlio2` 的 `fastlio_sam_mapping`。在项目根目录运行以下脚本，每次选择一种模式。

| 模式 | 仿真入口 | 地图处理 |
| --- | --- | --- |
| 建图 | `bash scripts/run_mapping.sh mini` | 默认关闭 `localization.enabled`，增量更新地图，保存流程见 [MID-360 建图](better_fastlio2/MID360_MAPPING.md) |
| 定位 | `bash scripts/nav_fastlio2_neupan.sh maps/mini mini` | [定位启动文件](../bringup/launch/localization.launch.py) 开启 `localization.enabled`，读取固定的 `GlobalMap.pcd`，跳过增量建图 |

定位前准备同一目录下的 `GlobalMap.pcd`、`map.yaml`、`map.pgm` 和 `map.bundle.json`。启动后在 RViz 用 **2D Pose Estimate** 给出机器人在地图中的初始位姿。固定地图定位使用 [定位配置](../bringup/config/fastlio2_localization.yaml) 中的 `/points_filtered` 和 `/livox/imu`。

[fixed_map.hpp](better_fastlio2/src/fixed_map.hpp) 加载地图、接收 `/initialpose` 并执行 ICP 初始化。[laserMapping.cpp](better_fastlio2/src/laserMapping.cpp) 在固定地图上持续匹配和更新位姿。任务管理和 RobotPilot 使用 `/fastlio2/global_map`、`/fastlio2/base_odom` 和 `/cloud_registered`。更换三维地图需要重启定位。

以下命令在项目根目录执行。用 `bash scripts/run_mapping.sh --help` 查看可选场景。启动建图后等待 IMU 初始化，再开始驾驶。

## 键盘驾驶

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

## 保存地图和位姿

按空格，等机器人停稳。保持建图终端运行，**新开终端 2**，确保两个终端使用相同的 `ROS_DOMAIN_ID`。以下命令用保存时刻创建目录，两个服务共用同一个绝对路径。

```bash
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

确认文件非空且地图点数大于零后，在键盘窗口按 `Q`，然后在建图终端按 `Ctrl+C` 关闭建图。若继续驾驶并采集了新区域，退出前请重新导出。

可用 `pcl_viewer "$MAP_DIR/GlobalMap.pcd"` 查看三维点云。点数较多时可改用 `filterGlobalMap.pcd`。

## 一键生成二维地图和配对清单

首次使用时在项目根目录编译转换工具。

```bash
cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build
cmake --build third_party/pcd2pgm/build -j2
```

在保存地图的终端执行以下命令。脚本读取目录中的 `GlobalMap.pcd`，重新生成并替换 `map.pgm`、`map.yaml` 和 `map.bundle.json`。如果手动编辑过二维地图，请先备份。

```bash
bash scripts/pcd_to_map.sh "maps/$(basename "$MAP_DIR")"
```

脚本按 Nav2 的栅格顺序计算 `map_id`，并将三个地图文件的 SHA-256 写入清单。无需启动地图服务器或 RobotPilot。工厂场景示例：

```bash
bash scripts/pcd_to_map.sh maps/factory
bash scripts/nav_fastlio2_neupan.sh maps/factory factory1
```

按[导航说明](../../README.md#simulation)启动其他终端。更换三维地图后重启导航并检查 `/localization/map_bundle`。

手动编辑二维地图后，如需保留编辑结果，请先确认它与点云一致，再使用已加载地图的 `active_files.map_id` 和 `ros2 run mission_manager map_bundle_manifest --map-yaml ... --globalmap-pcd ... --map-id ...` 单独更新清单。
