# MID-360s 实车建图

在加载完整的 Livox ROS 2 驱动后构建工作区。驱动需提供
`livox_ros_driver2_node` 和 `livox_ros_driver2/msg/CustomMsg`。
仅包含消息定义的仿真包不能驱动雷达。

## 构建与离线检查

本机使用 ROS 2 Humble、Livox SDK2 1.5.2 和 livox_ros_driver2 1.2.8。
从仓库根目录运行。仅构建建图时无需编译整套导航栈。

```bash
source ~/livox_ws/install/setup.bash
ros2 pkg executables livox_ros_driver2
# 若 GTSAM、METIS 和 GeographicLib 已安装在系统路径，省略本地依赖选项。
deps="$HOME/livox_ws/mapping-deps"
export CMAKE_PREFIX_PATH="$deps:${CMAKE_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="$deps/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}"
MAKEFLAGS=-j2 colcon build --symlink-install \
  --base-paths src/mapping/better_fastlio2 src/bringup/vehicle_bringup src/sensors/imu src/sensors/lidar \
  --cmake-args -DCMAKE_MODULE_PATH="$deps/share/cmake/geographiclib" \
  -DCMAKE_INSTALL_RPATH="$deps/lib/x86_64-linux-gnu" \
  -DCMAKE_EXE_LINKER_FLAGS="-Wl,--disable-new-dtags"
source install/setup.bash
ros2 launch vehicle_bringup mapping.launch.py --show-args
```

## 启动

在仓库根目录选择一种模式。启动后静止等待 IMU 初始化。

```bash
bash scripts/start_vehicle.sh mapping
MAPPING_IMU=lpms bash scripts/start_vehicle.sh mapping
MAPPING_START_DRIVER=false MAPPING_RVIZ=false bash scripts/start_vehicle.sh mapping
```

第三条命令用于已运行传感器驱动的情况，不启动任何传感器。
只启动算法也可运行 `ros2 launch better_fastlio2 mapping_mid360.launch.py`。
默认使用系统时间，关闭软件同步，时间偏移为零。回环默认关闭，可用
`MAPPING_LOOP_CLOSURE=true` 开启。建图不启动底盘控制。

网络配置位于 `src/sensors/lidar/config/MID360s_config.json`，可用
`MID360_CONFIG` 指定绝对路径。默认主机 192.168.1.5，雷达 192.168.1.180。
驱动使用 xfer_format=1、multi_topic=0、10 Hz，直接订阅 /livox/lidar。
点内 offset_time 单位为纳秒，预处理转换为毫秒。不要接入 PointCloud2 自车过滤器。

## 参数与外参

依据实测工程 fastlio_bringup/config/mid360_internal.yaml 适配。配置文件在本包 config 目录。
FAST-LIO 使用 p_imu = R × p_lidar + T，以下两种安装均为同轴，R 为单位阵。

| 模式 | IMU 话题 | T（米） | 配置 |
|---|---|---|---|
| internal | /livox/imu | [-0.011, -0.02329, 0.04412] | mid360_internal.yaml |
| lpms | /imu/data | [0, -0.08, 0.02] | 在上述配置上叠加 mid360_lpms.yaml |

LPMS 使用实测工程的串口 by-id 路径，可用 IMU_PORT 覆盖。外置 IMU 时间偏移尚未标定。
安装位置变化后应重新测量。地图原点在启动时的 IMU 位置，TF 从 map 到
livox_imu_link 或 imu_link；未套用仿真底盘安装角或禾赛后轴外参。

| FAST-LIO ROS2 | Better FAST-LIO2 | 值 |
|---|---|---|
| filter_size_surf | mapping.mappingSurfLeafSize | 0.5 m |
| filter_size_map | ikdtree.filter_size_map_min | 0.5 m |
| cube_side_length | mapping.cube_len | 1000 m |
| max_iteration | ikdtree.max_iteration | 3 |
| point_filter_num | preprocess.point_filter_num | 3 |
| preprocess.timestamp_unit | preprocess.time_unit | 3 (ns) |

盲区 0.5 m，探测距离 100 m，视场 360°。关闭特征提取和在线外参估计。
加速度和角速度协方差均为 0.1，两项偏置协方差均为 0.0001。

## 验证与保存

在已加载工作区环境的终端中检查 /Odometry、/path、/cloud_registered。
通过 /save_map 保存到指定目录，详见[项目说明](../../../README.md)。
服务直接写入 GlobalMap.pcd，重复使用相同路径会覆盖同名文件。

无硬件测试会在本机独立 ROS 域 96 发布合成点云与 IMU，验证两种模式的里程计和存图。
运行前确保域 96 空闲。

```bash
python3 src/mapping/better_fastlio2/tests/mid360_vehicle_smoke.py
```
