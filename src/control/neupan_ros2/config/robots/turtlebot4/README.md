# TurtleBot4 MID-360 NeuPAN 配置

本配置对应 `src/simulation/robot/turtlebot4/robot.xacro` 的差速车体，规划参考点为 `base_link`。这是 `scripts/run_neupan.sh` 默认加载的配置。

## 几何与训练

DUNE 学习机器人凸包到障碍点的距离编码，不通过训练学习差速动力学。运行时的 `robot.kinematics: diff` 指定控制量是 `[线速度, 角速度]`。

当前使用居中的 **0.36 × 0.36 米矩形包络**，覆盖约 0.342 × 0.339 米的车体及相机外壳；相对圆形车体，这个包络在角部更保守。训练和运行必须使用相同的包络、顶点顺序和参考点。若改用圆形的多边形近似，需要重新训练对应边数的模型。

训练入口始终导入本仓库 `third_party/NeuPAN`：

```bash
conda run --no-capture-output -n neupan python -u \
  third_party/NeuPAN/example/dune_train/train_turtlebot4.py --device cuda
```

训练参数：10 万个均匀随机点，范围 `[-6,6] × [-6,6]` 米，8192 batch，5000 epoch，seed 42。大 batch 用于加速小网络的 GPU 训练。本次训练在 CUDA 上完成，权重位于 `models/dune_model_5000.pth`，独立评估结果位于 `models/evaluation.json`。

```bash
conda run -n neupan python \
  third_party/NeuPAN/example/dune_train/evaluate_turtlebot4.py \
  training/neupan/turtlebot4/<run>/model_best.pth
```

评估使用独立网格及随机样本，并以解析矩形距离为真值。本次结果：外部 0–1 米范围 RMSE **2.63 mm**、P95 绝对误差 **4.38 mm**、P99 距离高估 **3.60 mm**；6 米随机留出集 RMSE **1.62 mm**。评估门槛全部通过。完整导航仿真的测试结果见 `docs/differential_drive.md`。

## 运行边界

`robot.yaml` 采用 `base_link`、`laser_link` 和 5 米扫描范围。差速控制量 `[v, ω]` 经 `/neupan_cmd_vel`、命令仲裁器送入 `/diff_drive_controller/cmd_vel`。速度上限为 0.31 m/s、1.90 rad/s。默认导航使用 Smac2D、LIORF 与该配置。

```bash
bash scripts/nav_liorf_neupan.sh maps/mini
# 另一个终端
bash scripts/run_neupan.sh
```

在驾驶舱设置初始位姿并下达目标点。里程计、IMU 外参、扫描高度和规则半径已与本车体同步。ROS 2 驱动控制器配置见 `src/control/vehicle_control/config/diff_drive_controllers.yaml`。
