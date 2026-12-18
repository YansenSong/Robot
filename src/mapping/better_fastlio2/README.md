# better_fastlio2 — ROS2 Humble

本工作区 MID-360s 实车适配、建图入口、TF、保存方式与验证见 [MID360_MAPPING.md](MID360_MAPPING.md)。
以下迁移及 UrbanNav 记录来自原参考工作区，不能替代当前机器人的验证。

从 `third_party/better_fastlio2` 独立迁移，参考工作区 `src/FAST_LIO` 的 Humble 消息、时间、TF 和 QoS 接口。原参考目录和 `src/FAST_LIO` 不需要修改。

保留 FAST-LIO2 前端、ikd-Tree、GTSAM 回环、Scan Context、多会话优化、在线重定位和 TGRS 离线动态点云处理。包名为 `better_fastlio2`，可与 `fast_lio` 同时构建；运行时两者默认话题相同，请分别运行或重映射。

## 构建

依赖 ROS2 Humble、Eigen3、PCL、OpenCV、GTSAM、GeographicLib、OpenMP、`cv_bridge` 和工作区的 `livox_ros_driver2`。

```bash
source /opt/ros/humble/setup.bash
source ~/livox_ws/install/setup.bash  # 按实际驱动工作区路径调整
MAKEFLAGS=-j2 colcon build --base-paths src --packages-up-to better_fastlio2 --executor sequential
source install/setup.bash
```

大型 Eigen/FRICP 翻译单元需要较多内存；使用 `MAKEFLAGS=-j2` 限制构建并发。FRICP 使用 Release `-O1`，其余保持 Release 优化。

## 建图

```bash
ros2 launch better_fastlio2 mapping_velodyne16.launch.py
ros2 launch better_fastlio2 mapping_hap_livox.launch.py
ros2 launch better_fastlio2 mapping_hap_ros.launch.py
ros2 launch better_fastlio2 mapping_mulran.launch.py
ros2 launch better_fastlio2 mapping_velodyne64_kitti_dataset.launch.py
ros2 launch better_fastlio2 mapping_urbannav.launch.py use_sim_time:=true
```

所有建图 launch 都支持 `config:=/绝对路径/参数.yaml` 和 `use_sim_time:=true`，不自动启动 RViz。可使用 RViz2 的 `PointCloud2`、`Odometry` 和 `Path` 显示，实车 MID-360s 固定坐标系为 `map`，以下其他数据集配置使用 `camera_init`。保留 `/cloud_registered`、`/cloud_registered_body`、`/Odometry`、`/path`、`/path_imu` 以及 `fast_lio_sam/mapping/*` 等上游话题名称，数据集默认 TF 为 `camera_init -> body`。

参数使用 ROS2 `/**: ros__parameters:` 格式，旧的 `mapping/extrinsic_T` 对应 `mapping.extrinsic_T`。传感器话题、线数、时间单位、外参必须与实际数据一致。KITTI 配置是原有 KITTI64 配置的别名；原仓库空白的 NCLT 配置未作为有效预设保留。

默认输出目录 `/tmp/better_fastlio2/`；保存逐帧 PCD/SCD、完整地图默认关闭。启动仅创建目录，不递归删除已有目录。日志和同名导出仍会覆盖，正式运行请为每次运行配置独立 `common.rootDir`，并以 `/` 结尾。若后续用于多会话/重定位，启用 `common.savePCD`、`common.saveSCD`、`common.map_save_en` 并设置所需关键帧阈值。

标准点云订阅默认 SensorDataQoS；录包回放可设置 `common.reliable_lidar_qos: true`，发布端必须提供 reliable QoS。UrbanNav 预设已开启此选项。Livox 接口使用 `livox_ros_driver2/msg/CustomMsg`。

```bash
ros2 service call /save_map better_fastlio2/srv/SaveMap "{resolution: 0.2, destination: '/tmp/better_export'}"
ros2 service call /save_pose better_fastlio2/srv/SavePose "{resolution: 0.0, destination: '/tmp/better_export'}"
```

空地图返回 `success: false`。`destination` 为空时使用 `common.rootDir`；`resolution` 对保存地图有效。保存接口保留原有 PCD/位姿文本格式。

## 多会话、重定位、离线动态处理

```bash
ros2 launch better_fastlio2 multi_session.launch.py config:=/绝对路径/multi_session.yaml
ros2 launch better_fastlio2 online_relo.launch.py config:=/绝对路径/online_relo.yaml
ros2 launch better_fastlio2 object_update.launch.py \
  prior_cloud_directory:=/数据/prior/PCDs prior_poses:=/数据/prior/transformations.pcd \
  current_cloud_directory:=/数据/current/PCDs current_poses:=/数据/current/transformations.pcd \
  output_directory:=/tmp/better_update/
```

多会话和重定位需要真实上游 session 数据（位姿图、关键帧 PCD、SCD、地图等），请修改对应配置中的路径。`object_update` 保留上游离线算法及其标定常量；输入目录、位姿文件和输出目录已参数化，缺失输入会报错退出。它不订阅实时点云。

## 相机与检测

`camera.camera_en` 默认关闭。开启时需提供 16 个相机外参数值和 12 个内参数值，使用 `sensor_msgs/msg/Image` 原始图像和 `cv_bridge`。保留彩色点云投影和检测框回调。

ROS1 `darknet_ros_msgs` 发布端需另行移植或转换为本包的 `better_fastlio2/msg/BoundingBoxes`，默认话题仍是 `/darknet_ros/bounding_boxes`。框字段 `Class` 改为符合 ROS2 命名规范的 `class_id`，其余概率/坐标字段保留。原仓库检测框遮罩逻辑本身被注释，迁移保留此行为，不新增动态目标遮罩算法。

## 迁移实现与验证

`include/ros2_support.hpp` 是小型 rclcpp 适配层，供上游过程式算法调用，底层订阅、发布、服务、时钟和参数均为 ROS2，无 ROS1 runtime 或 bridge。TF 使用 tf2_ros。保留上游自定义 `Pose6D`；未使用且含 ROS2 非法字段名的 ROS1 `cloud_info.msg` 不生成。旧 `kitti2bag.py` 只生成 ROS1 bag，未纳入此 ROS2 运行包；请使用已转换的 rosbag2 数据。修复了头文件多重定义、Eigen 类型别名冲突、关闭相机时越界、重定位多线程重复 spin 和输出目录递归删除问题。

空输入启停与短回放集成检查：

```bash
ROS_DOMAIN_ID=193 /usr/bin/python3 src/better_fastlio2/tests/startup_smoke.py
ROS_DOMAIN_ID=192 /usr/bin/python3 src/better_fastlio2/tests/urbannav_smoke.py \
  --seconds 25 --output results/better_fastlio2_smoke_new
```

输出目录必须不存在。检查非空点云、有限位置、严格递增里程计时间戳、TF、两个保存服务及节点正常退出，要求至少 10 帧输出；结果写入 `summary.json`，节点和 bag 日志单独保存。UrbanNav 点云没有 `time` 字段，日志会提示缺失字段；这里沿用上游按方位角估算点时间的回退逻辑。

这是运行链路验证，不代表闭环精度、多会话配准、相机或离线动态去除效果已通过数据集评估。

UrbanNav 2 全序列评测（约 301 秒）会打开回环，录制全轨迹并每 5 帧留存一帧注册点云，然后生成 0.2 m 地图、位置 ATE/RPE 和图表。离线 `temporal_dynamic_filter.py` 按 0.2 m 体素统计不同扫描的占用次数，默认仅保留至少出现于 3 帧的体素；这是地图时序持久性过滤，不是 mapping 在线滤波，也不代表语义动态物体检测。上游 TGRS 流程在 UrbanNav 上没有产生可用的 PD 候选簇，因此评测脚本将其结果判为失败并保留诊断日志。

```bash
source install/setup.bash
ROS_DOMAIN_ID=195 /usr/bin/python3 src/better_fastlio2/tests/full_urbannav_replay.py \
  --output results/better_fastlio2_urbannav_full
/usr/bin/python3 src/better_fastlio2/tests/temporal_dynamic_filter.py \
  --run results/better_fastlio2_urbannav_full --voxel 0.2 --min-scans 3
/usr/bin/python3 src/better_fastlio2/tests/analyze_full_urbannav.py \
  --run results/better_fastlio2_urbannav_full
```

UrbanNav 全量结果（2026-10-16）：3005 帧 LiDAR、60152 条 IMU，3001 组位姿/点云输出；28 个 Scan Context 回环候选中 17 个通过 ICP。对 301 个 GNSS 真值位置进行无尺度、无时间偏移的 SE(3) 对齐后，ATE RMSE 为 3.508 m，1 秒/10 秒平移 RPE RMSE 为 0.161/0.788 m。0.2 m 原始地图有 1,558,135 个体素；时序过滤地图保留 490,955 个体素。报告和输出位于工作区 `results/better_fastlio2_full_urbannav2_loop_20261016_r3/`，包括两张 PCD 地图、轨迹、误差 CSV、`metrics.json` 和 `overview.png`。多会话与在线重定位没有在这条单序列评测中启动。

原项目介绍见 `README.upstream.md`，许可证见 `LICENSE`。

本机验证（2026-10-16）：四个程序均通过 Humble 构建；空输入启动后 SIGINT 退出码为 0。UrbanNav 25 秒回放得到 245 帧里程计、185 帧非空点云、245 条目标 TF；保存地图与位姿服务均成功，节点正常退出。记录位于工作区 `results/better_fastlio2_humble_final_20261016/summary.json`，导出文件位于同目录 `export/`。
