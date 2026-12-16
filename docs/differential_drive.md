# TurtleBot4 差速底盘适配

默认仿真、建图、定位和导航已切换到 `src/simulation/robot/turtlebot4/robot.xacro`。原阿克曼模型和 `vehicle` 配置作为历史文件保留，不再由默认脚本加载。ROS 包名、网页接口和已有地图标识保持兼容。

## 当前参数

| 项目 | 参数 |
|---|---|
| 车体 | 基于 TurtleBot4 的矩形仿真底盘，0.540 × 0.520 m，双轮差速 |
| 规划参考系 | `base_link` |
| 驱动轮距 / 半径 | 0.362 m / 0.070 m |
| DUNE 训练与运行包络 | 现有权重对应居中 0.36 × 0.36 m 矩形，新底盘需重新训练后更新局部避障包络 |
| Smac2D / 区域规则半径 | 0.39 m，覆盖 0.540 × 0.520 m 底盘 |
| 手动 /cmd_vel | −0.5～1.0 m/s，角速度 ±2.0 rad/s |
| 导航线速度 | -0.20～0.31 m/s |
| 导航角速度 | -1.90～1.90 rad/s，支持原地转向 |
| 加速度上限 | 0.5 m/s²，2.0 rad/s² |
| MID-360 光学原点 | `[0.16, 0, 0.60445]` m |
| 车体 IMU | `[0, 0, 0.18445]` m |
| 相机安装原点 | `[0.13, 0, 0.325]` m |

传感器复用原项目的 `sensors.xacro`。整机标称高度 1 m，雷达光学中心离地 0.60 m，绕 Y 轴旋转 +90°，局部 +Z 指向车头。相机和立柱可能遮挡部分扫描方向。IMU 外壳放在车体内部，避免外壳触地、驱动轮悬空。轮下落悬架在当前 ODE 仿真中锁定在标称位置，属于简化动力学模型。

## 控制和 TF

```text
/goal_pose → SmacPlanner2D → /plan → NeuPAN(diff)
→ /neupan_cmd_vel [v, ω] → cmd_vel_mux → /diff_drive_controller/cmd_vel
→ 双轮速度接口 → /odom_wheel
```

命令仲裁保留手动接管、持久化软件停止、任务保持与区域规则互锁；手动和自主命令都按新底盘限速。默认流程不再启动阿克曼转角转换节点。

导航由 LIORF 发布 `odom → base_link`，`map → odom` 为恒等变换；轮速 EKF 不重复发布 TF。车体 IMU 安装原点离地 180 mm。LIORF 中该原点在雷达系下为 [0.42, 0, -0.16] m，车体 IMU 数据绕 Y 轴旋转 −90° 转入雷达系。新安装姿态的定位效果尚未验证。FAST-LIO 使用独立的雷达内部 IMU，其安装位置为 [0.11588, 0.02329, 0.59345] m，俯仰角为 +90°。

`/simulation/ground_truth` 仅供仿真测量使用，不输入定位、规划或控制。驾驶舱三维地图中的简化机器人模型已同步为圆形车体、双轮、顶板和新传感器位置。

## 启动

先构建修改过的包并加载环境：

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select simulation vehicle_control robot_bringup \
  smac_neupan_bridge area_rules neupan_ros2 better_fastlio2 --symlink-install
source install/setup.bash
```

三个终端分别运行：

```bash
bash scripts/nav_liorf_neupan.sh maps/mini
bash scripts/run_neupan.sh
bash scripts/run_robotpilot.sh
```

打开 `http://localhost:3000/onboard`，加载与导航一致的二维地图，修正初始位姿，然后下达目标点。默认不启动 RViz。旧地图可用于同一场景的重定位，无需因为换底盘而重建；新增地图仍使用 `bash scripts/mapping_mini.sh`。

任务管理器会恢复之前任务的保持状态。如果旧任务失败后仍保持停止，需要在界面上明确释放该任务保持或开始新任务。适配过程不会清除旧任务或软件停止记录。

## 仿真验证与复现

```bash
bash scripts/test_diff_sim.sh
```

脚本启动无界面的完整导航栈和 NeuPAN，默认使用 ROS 域 187、Gazebo 端口 11347，并在 `/tmp/turtlebot4-simulation.*` 创建新的任务数据库和软件停止文件。地图上下文由测试脚本从 `maps/mini/map.bundle.json` 发布，替代测试中未启动的网页地图目录节点；地图、规则和 TF 校验仍由正式节点执行。

测试包括三次目标导航、原地旋转、前进、软件停止互锁及传感器数据检查。脚本结束时清理自己启动的进程，原任务数据库不参与测试。结果和日志写入运行时打印的临时目录。`DIFF_TEST_ROS_DOMAIN_ID` 和 `DIFF_TEST_GAZEBO_PORT` 可覆盖默认隔离设置。

测试只覆盖本机 Gazebo mini 场景与当前参数，不包含实体差速驱动硬件接入。

## 2026-10-26 验证结果

完整测试数据见 [JSON 记录](validation/turtlebot4_simulation_20261026.json)。三个目标均经过 `PLANNING → MOVING → ARRIVED`。

| 项目 | 结果 |
|---|---|
| 目标 `(1, 0)` | LIORF 终点距离误差 7.4 cm |
| 目标 `(1, 1)` | LIORF 终点距离误差 10.8 cm |
| 目标 `(0, 0)` | LIORF 终点距离误差 12.8 cm |
| 原地转向 | Gazebo 真值转角 0.864 rad，平移 3.3 mm |
| 前进 | Gazebo 真值距离 0.297 m（0.15 m/s 指令，2 s） |
| 软件停止 | 手动请求运动时输出仍为 `[0,0]`，真值位移 2.3 mm |
| FAST-LIO 建图 | 正常初始化、发布 map 点云与 odom→base_link；短程位移 0.286 m，Gazebo 真值 0.284 m |

导航位置误差按 LIORF 的 `/odom` 计算；原地旋转、前进和软件停止使用独立 Gazebo 真值。短程建图检查不代表大场景长期漂移评估。控制仲裁/停止相关 17 项单测、区域规则 7 项单测、仿真模型与 MID-360 两个 CTest 目标、驾驶舱模型 4 项前端测试及网页生产构建均通过。
