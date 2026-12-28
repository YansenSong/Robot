# TurtleBot4 MID-360 NeuPAN 配置

本配置对应 `src/simulation/robot/turtlebot4/robot.xacro` 的差速车体，规划参考点为 `base_link`。这是 `scripts/run_neupan.sh` 默认加载的配置。

## 几何与训练

DUNE 学习机器人凸包到障碍点的距离编码，不通过训练学习差速动力学。运行时的 `robot.kinematics: diff` 指定控制量是 `[线速度, 角速度]`。

当前 DUNE 权重采用以 `base_link` 为中心的 **0.54 × 0.52 米矩形包络**，对应仿真碰撞网格 `rounded_chassis.stl` 的平面极值 x ±0.27 m、y ±0.26 m。轮组、相机和雷达支架位于该包络内。实车部署前需实测包括突出部件的外廓，确认参考点、安装外参及轮廓一致。

训练入口始终导入本仓库 `third_party/NeuPAN`：

```bash
conda run --no-capture-output -n neupan python -u \
  third_party/NeuPAN/example/dune_train/train_turtlebot4.py --device cuda
```

训练参数：10 万个均匀随机点，范围 `[-6,6] × [-6,6]` 米，8192 batch，5000 epoch，seed 42。大 batch 用于加速小网络的 GPU 训练。本次训练在 CUDA 上完成，权重位于 `models/dune_model_5000.pth`，独立评估结果位于 `models/evaluation.json`。

```bash
conda run -n neupan python \
  third_party/NeuPAN/example/dune_train/evaluate_turtlebot4.py \
  src/control/neupan_ros2/config/robots/turtlebot4/models/dune_model_5000.pth
```

按解析矩形距离评估，外部 0–1 米 RMSE 为 **2.61 mm**，P95 绝对误差为 **5.28 mm**，P99 距离高估为 **6.86 mm**。6 米随机留出集 RMSE 为 **1.85 mm**。训练记录见 `models/training_summary.json`。这些指标只描述几何距离编码精度。

## 自身回波过滤

导航启动时，`body_filter.py` 从 `/points_raw` 读取点云，通过 TF 转到 `base_link` 计算掩码。它剔除车壳、上层板、相机、立柱和支架的回波，并通过射线与壳顶相交的位置识别部分遮挡回波。`/points_filtered` 供 LIORF 和二维扫描共用，保留传感器坐标、原始时间戳、ring 和逐点时间。修改车体时需同步检查过滤几何和模型包络。

只有仿真启动文件默认开启 `simulation_floor`。它对距底盘中心 1 米内、高度为 0.074–0.14 米的孤立地面噪点做邻域检查。稀疏低矮障碍也可能受到影响。实车默认关闭此选项，需独立验证低障碍物检测。

## 运行边界

`planner.yaml` 中 `ipath.arrive_threshold` 为 0.03 m。NeuPAN 在路径末段按定位估计与路径终点的平面距离判断到达，导航状态节点还会等待车辆停稳。该阈值不保证实际停车误差在 3 cm 以内，也不约束最终航向。

MID-360 保持俯仰 +90°，原始点云在 `laser_link` 下。LIORF 在去畸变前通过 TF 将点云转入同光心、与底盘平行的 `laser_level`，二维扫描也投影在这个坐标系。实车需提供上述静态 TF，并核对 `rawLidarFrame` 与点云实际 frame_id 一致。当前外参针对底盘 IMU（`/imu/data`），换用雷达内置 IMU 时需重新标定。

`robot.yaml` 采用 `base_link`、`laser_level` 和 5 米扫描范围。差速控制量 `[v, ω]` 经 `/neupan_cmd_vel`、命令仲裁器送入 `/diff_drive_controller/cmd_vel`。速度上限为 0.31 m/s、1.90 rad/s。默认导航使用 Smac2D、LIORF 与该配置。

```bash
bash scripts/nav_liorf_neupan.sh maps/mini
# 另一个终端
bash scripts/run_neupan.sh
```

在驾驶舱设置初始位姿并下达目标点。里程计、IMU 外参、扫描高度和规则半径已与本车体同步。ROS 2 驱动控制器配置见 `src/control/vehicle_control/config/diff_drive_controllers.yaml`。
