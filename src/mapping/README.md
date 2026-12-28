# FAST-LIO2 建图与定位

两种模式共用 `better_fastlio2` 的 `fastlio_sam_mapping`。在项目根目录运行以下脚本，每次选择一种模式。

| 模式 | 仿真入口 | 地图处理 |
| --- | --- | --- |
| 建图 | `bash scripts/mapping_mini.sh` | 默认关闭 `localization.enabled`，增量更新地图，保存流程见 [MID-360 建图](better_fastlio2/MID360_MAPPING.md) |
| 定位 | `bash scripts/nav_fastlio2_neupan.sh maps/mini` | [定位启动文件](../bringup/launch/localization.launch.py) 开启 `localization.enabled`，读取固定的 `GlobalMap.pcd`，跳过增量建图 |

定位前准备同一目录下的 `GlobalMap.pcd`、`map.yaml`、`map.pgm` 和 `map.bundle.json`。启动后在 RViz 用 **2D Pose Estimate** 给出机器人在地图中的初始位姿。固定地图定位使用 [定位配置](../bringup/config/fastlio2_localization.yaml) 中的 `/points_filtered` 和 `/imu/data`。

[fixed_map.hpp](better_fastlio2/src/fixed_map.hpp) 加载地图、接收 `/initialpose` 并执行 ICP 初始化。[laserMapping.cpp](better_fastlio2/src/laserMapping.cpp) 在固定地图上持续匹配和更新位姿。任务管理和 RobotPilot 使用 `/fastlio2/global_map`、`/fastlio2/base_odom` 和 `/cloud_registered`。更换三维地图需要重启定位。
