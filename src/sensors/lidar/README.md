# MID-360s 实车雷达

此目录是 ROS 2 包 `mid360_bringup`。完整驱动由外部 `livox_ros_driver2` 提供。
所有启动方式共用 `config/MID360s_config.json`，默认主机 192.168.1.5，雷达 192.168.1.180。

在项目根目录加载 `source install/setup.bash` 后，按需选一条命令运行。避免同时启动多个驱动实例。

```bash
# 独立查看原生 PointCloud2 + RViz
bash scripts/start_vehicle.sh lidar
# 单独发布建图所需的 CustomMsg 和内置 IMU
ros2 launch mid360_bringup mid360.launch.py xfer_format:=1 rviz:=false
# 同时启动驱动、Better FAST-LIO2 和建图 RViz
bash scripts/start_vehicle.sh mapping
```

单独启动和建图均可设置 `MID360_CONFIG=/absolute/path/to/config.json`。
点云话题为 `/livox/lidar`，内置 IMU 话题为 `/livox/imu`。已有 CustomMsg 驱动时使用
`MAPPING_START_DRIVER=false bash scripts/start_vehicle.sh mapping`。

导航模式单独使用 `mid360_nav_cloud`，将 CustomMsg 的 line 和纳秒 offset_time
转为 LIORF 使用的 ring 和秒 time，发布到 `/lidar_points`。该节点不执行坐标旋转，
导航的雷达安装变换和 LPMS 外参需要在项目根目录的 `config/vehicle.yaml` 中实测确认。
