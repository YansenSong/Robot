# TurtleBot4 车体 + 项目共用传感器

这里只保留 Standard 车体模型、网格和许可文件，不依赖 TurtleBot4 Jazzy/Harmonic 仿真包。

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select simulation --symlink-install
source install/setup.bash
ros2 launch simulation display_turtlebot4.launch.py
```

预览的 robot_description、joint_states 和 TF 默认发布在 `/turtlebot4_preview` 命名空间中。
关闭 RViz 会同时关闭预览节点。默认 `display.launch.py` 和 `gazebo.launch.py` 也已切换为本车体。

## 组成与挂载

- `chassis.urdf.xacro`：展开后裁剪的 Standard 车身、四根立柱、顶板、驱动轮和脚轮；保留轮关节及惯性参数，仿真将轮下落悬架锁定在标称位置。
- `robot.xacro`：直接引用 `../xacro/sensors.xacro`，复用 MID-360、内部 IMU、车体 IMU、深度相机及其 Gazebo Classic 插件和话题配置。
- 已移除上游 RPLIDAR、OAK-D 及其 IMU/光学坐标系，不重复添加原厂传感器。
- URDF 单位为米，没有缩放车体。

新车体的默认传感器安装位置（相对 `base_link`，单位米）是适配方案，非 TurtleBot4 官方标定：

| 参数 | XYZ | 说明 |
|---|---|---|
| `laser_mount_xyz` | `-0.04 0 0.397` | MID-360 光学原点，外壳底部约位于上层板面 |
| `camera_mount_xyz` | `0.13 0 0.325` | 深度相机位于上层板前缘下方，避开雷达低角度扫描区域 |
| `imu_mount_xyz` | `0 0 0.08` | 共用车体 IMU |

这些位置可以通过 Xacro 参数覆盖。共用传感器文件的默认值仍然保持原阿克曼安装位置。
`simulation:=true` 会加载 `control.xacro` 中的 ROS 2 差速控制接口。车体 IMU 高置于内部，避免原点附近的外壳碰撞把驱动轮顶离地面。LIORF 外参、FAST-LIO 内置 IMU 位姿和默认导航配置已同步，详见 `docs/differential_drive.md`。

## 上游来源与许可

- [turtlebot/turtlebot4](https://github.com/turtlebot/turtlebot4)，`jazzy` 提交 `7fd29fb420e906f3aca4a904adb54b69b11c7c00`，`turtlebot4_description`，Apache-2.0。
- [iRobotEducation/create3_sim](https://github.com/iRobotEducation/create3_sim)，`jazzy` 提交 `6c305843afcfe094bf8eb2a0c6997f531e526b9d`，`irobot_create_description`，BSD-3-Clause。

修改：展开原始 URDF、移除原厂传感器和仿真控制扩展、改用本包网格 URI，再引用项目共用传感器。网格保持上游原样，许可文本见 `licenses/`。

相机安装位置按实际 STL 包围盒检查：相机最高点约为 `z=0.34355 m`，雷达光学原点为 `z=0.397 m`。整个相机包围盒都位于最低扫描角 `-7°` 以下；镜头光学原点在板前方，降低顶板遮挡相机前向视野的可能。该检查只覆盖本机相机造成的雷达自遮挡，不代表完整环境的光线追踪验证。
