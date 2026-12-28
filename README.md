# Alpha · 巡检机器人

Alpha 是基于 ROS 2 的差速巡检机器人工作区，涵盖三维激光建图、先验地图定位、自主导航、任务执行、RCS 通信与本体运行日志。仿真使用 Gazebo Classic、TurtleBot4 差速模型和 MID-360。

**运行环境**　Ubuntu 22.04 · ROS 2 Humble · Python 3.10 · Bash

**开发环境**　Windows 可用于编辑代码。以下命令均在 Ubuntu 的项目根目录执行。

[环境与构建](#build) · [启动仿真](#simulation) · [实机接入](#hardware) · [建图与配对](#mapping) · [任务和数据](#data) · [故障排查](#troubleshooting)

| 使用场景 | 从这里开始 |
|---|---|
| 已在原 Ubuntu 机器上完成构建，使用现有 mini 地图 | [加载环境并启动](#simulation) |
| 首次克隆或更新到 RCS 拆包后的版本 | [构建工作区](#build)，再[核对地图文件](#maps) |
| 在新场景建图 | [保存点云、生成二维地图、建立配对清单](#mapping) |
| 接入真实底盘和传感器 | [核对实机输入与时钟](#hardware) |

## 系统组成

```mermaid
flowchart LR
    Sensors[点云与 IMU] --> LIORF[LIORF 定位]
    Map[二维地图] --> Smac[Smac2D 全局规划]
    Mission[任务执行器] -->|目标点| Smac
    LIORF --> Smac
    Smac -->|/plan| NeuPAN[NeuPAN 局部避障]
    NeuPAN --> Mux[速度仲裁]
    Rules[区域规则与停车信号] --> Mux
    Mux --> Base[差速底盘]
    Pilot[RobotPilot] <--> Mission
    Mission <-->|指令与实时状态| Bridge[RCS Bridge]
    Bridge <-->|MQTT| RCS[远端 RCS]
    Mission -->|业务事件| Logs[本体日志]
    Provider[外部巡检模块] --> Bridge
    Provider --> Logs
```

| 目录 | 主要职责 |
|---|---|
| [src/bringup](src/bringup) | `robot_bringup` 启动编排与参数 |
| [src/simulation](src/simulation) | Gazebo 场景、机器人模型、仿真传感器 |
| [src/mapping](src/mapping) | 默认使用 better_fastlio2 建图，保留 LIO-SAM |
| [src/localization](src/localization) | LIORF 三维先验地图定位 |
| [src/planning](src/planning) | Nav2 Smac2D 全局规划、路径发布与预览 |
| [src/control](src/control) | NeuPAN、键盘控制、速度仲裁与底盘接口 |
| [src/extension](src/extension) | 任务、区域规则、导航状态、巡检适配、RCS 和日志 |
| [src/interfaces](src/interfaces) | Livox 消息定义与[公共业务字段校验](src/interfaces/robot_contracts/README.md) |
| [third_party](third_party) | RobotPilot、NeuPAN 核心和 pcd2pgm |
| [maps](maps) · [scripts](scripts) · [docs](docs) | 地图资产、启动脚本和设计文档 |

<a id="build"></a>
## 1. 环境与构建

### 1.1 准备依赖

| 组件 | 环境要求 |
|---|---|
| ROS 工作区 | ROS 2 Humble、colcon、已初始化的 rosdep、CMake、PCL、OpenCV、GTSAM |
| 桌面仿真 | Gazebo Classic、RViz 2、GNOME Terminal 和可用的图形环境 |
| NeuPAN | Conda 环境 `neupan`，Python 3.10，依赖见 [requirements.txt](third_party/NeuPAN/requirements.txt) |
| RobotPilot | Node.js 20.19+ 或 22.12+、npm，详见 [RobotPilot 说明](third_party/RobotPilot/README.md) |
| RCS 与日志 | Paho MQTT、tf2_ros_py、psutil、时区数据 |

已配置 ROS 软件源后，在普通系统终端安装工作区依赖。若 rosdep 报告未解析的依赖，先核对对应包，特别是 GTSAM 的 CMake 配置。

```bash
source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src third_party/RobotPilot/ros2/src --ignore-src -r -y
sudo apt install python3-paho-mqtt ros-humble-tf2-ros-py python3-psutil tzdata
```

首次安装 RobotPilot 前端和 NeuPAN 环境时执行以下命令。已有可用的 `neupan` 环境时跳过创建和安装步骤。

```bash
(cd third_party/RobotPilot/web && npm ci)
conda create -n neupan python=3.10 pip -y
conda run -n neupan python -m pip install -r third_party/NeuPAN/requirements.txt
```

### 1.2 编译工作区

在未激活 NeuPAN 环境的终端执行。完整构建包含 RobotPilot 的 ROS 后端和独立的 `rcs_bridge`、`robot_log_manager`、`robot_contracts` 包。

```bash
source /opt/ros/humble/setup.bash
MAKEFLAGS=-j2 colcon build --symlink-install --executor sequential
source install/setup.bash
```

首次启动日志服务前，为实际运行导航的账号创建日志目录。下例假设当前账号运行导航，机器人编号为 `robot-001`。更换编号后需创建对应目录。

```bash
export ROBOT_ID=robot-001
sudo install -d -m 0750 -o "$(id -un)" -g "$(id -gn)" "/var/log/robot/$ROBOT_ID"
```

<a id="maps"></a>
### 1.3 核对地图文件

**原 Ubuntu 机器上已有 `maps/mini/GlobalMap.pcd`，可以沿用。** [Git 忽略规则](.gitignore)排除了 `*.pcd`，因此 Windows 工作区和新克隆的仓库不会自动获得该文件。新机器应从原 Ubuntu 机器复制同一套地图的点云，保留以下目录结构。

```text
maps/mini/
├── GlobalMap.pcd     # LIORF 三维先验地图，单独分发
├── map.pgm           # 二维占用栅格
├── map.yaml          # 二维地图参数与图像相对路径
└── map.bundle.json   # 地图 ID 与三份文件的 SHA-256
```

可在项目根目录校验现有 mini 地图。三项均应显示 `OK`。

```bash
(cd maps/mini && python3 - <<'PY' | sha256sum --check -
import json
from pathlib import Path
files = json.loads(Path("map.bundle.json").read_text())["files"]
for key, name in [("map_yaml", "map.yaml"), ("map_image", "map.pgm"), ("globalmap_pcd", "GlobalMap.pcd")]:
    print(files[key], name)
PY
)
```

校验不一致时先核对文件来源。新建地图或有意更新地图时，按[地图配对步骤](#bundle)生成新的清单。

<a id="simulation"></a>
## 2. 启动仿真

默认使用 LIORF。可用 `LOCALIZER=fastlio2 bash scripts/nav_liorf_neupan.sh maps/mini` 选择 FAST-LIO2 固定地图定位，详见[切换与精度对照](docs/fastlio2_localization.md)。

### 2.1 加载终端环境

每个终端进入项目根目录后，加载同一工作区并使用相同的 `ROBOT_ID`、`ROS_DOMAIN_ID` 和运行模式。下例使用仿真域 0，实机请按部署环境调整。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROBOT_ID=robot-001
export ROS_DOMAIN_ID=0
export ROBOT_MODE=simulation
```

### 2.2 分终端启动

下表每行使用一个独立终端。完整联调同时运行机器人本体、RobotPilot 和 RCS Bridge。

| 终端 | 命令 | 启动内容 |
|---|---|---|
| 1 | `bash scripts/nav_liorf_neupan.sh maps/mini` | Gazebo、LIORF、Smac2D、区域规则、速度仲裁、任务管理和本体日志 |
| 2 | `bash scripts/run_neupan.sh` | 自动激活 `neupan` 环境，启动局部避障 |
| 3 | `bash scripts/run_robotpilot.sh` | RobotPilot 前端、ROS 后端及配套服务 |
| 4 | `ros2 run rcs_bridge rcs_bridge` | 连接 MQTT 服务，收发 RCS 指令和业务数据 |

终端 4 启动前设置实际的 MQTT 服务地址。以下示例适用于本机 8883 端口的 Broker。需要认证或 TLS 时，按 [RCS Bridge 配置](src/extension/rcs_bridge/README.md)设置凭据和 CA 文件，端口号本身不会启用 TLS。

```bash
export RCS_MQTT_HOST=127.0.0.1
export RCS_MQTT_PORT=8883
```

打开 [RobotPilot 驾驶舱](http://localhost:3000/onboard)，确认地图和机器人初始位姿，必要时修正定位。前端默认绑定本机 3000 端口，后端为 `127.0.0.1:5050`。

### 2.3 确认导航就绪

在已加载环境的另一个终端检查以下话题。

```bash
ros2 topic echo /localization/map_bundle --once
ros2 topic echo /safety/software_stop/state --once
ros2 topic echo /battery/state --once
ros2 topic echo /area_rules/control --once
ros2 topic echo /mission/state --once
```

地图配对应为 `ready=true`。软件停车状态须已确认、持久化且未触发，电池状态须有效、未低电、未充电。定位和区域规则也要保持更新。满足条件后再下发任务。

停止时先取消任务并确认底盘停稳，再使用各终端的 `Ctrl+C` 关闭进程。关闭浏览器不会取消本体任务。

<a id="hardware"></a>
## 3. 实机接入

Ubuntu 是仿真和实机共用的运行环境。上面的 `nav_liorf_neupan.sh` 会启动 Gazebo。接入真实设备时使用 [navigation.launch.py](src/bringup/launch/navigation.launch.py)，由现场驱动提供传感器、底盘、TF 和电池状态。

- 所有终端设置 `ROBOT_MODE=hardware`，使用现场机器人编号和 ROS 域。RobotPilot 启动脚本默认采用仿真模式，实机必须显式覆盖。实机禁止使用模拟电池授权运动。
- [LIORF 配置](src/bringup/config/liorf_localization.yaml)默认使用经过车体过滤的 `/points_filtered`、`/imu/data` 和 `/odom`。核对实际话题、单位、坐标系和传感器外参。仓库内的 [Livox 包](src/interfaces/livox_ros_driver2/README.md)仅提供消息定义，实机需要完整驱动，构建时避免同名包冲突。
- **当前实机限制**：导航启动文件仍为 `nav_status` 固定启用仿真时间。实机联调前需统一到系统时钟，并核对底盘外廓、速度限制、停车信号和硬件急停。以下为接入示例，尚未经过实机验收。

```bash
# 每个实机终端都要设置
export ROBOT_MODE=hardware

# 导航终端，将 site 改为现场地图目录
MAP_DIR="$PWD/maps/site"
ros2 launch robot_bringup navigation.launch.py \
  use_sim_time:=false use_rviz:=false \
  map:="$MAP_DIR/map.yaml" map_pgm:="$MAP_DIR/map.pgm" \
  globalmap_pcd:="$MAP_DIR/GlobalMap.pcd"
```

在独立终端运行 `NEUPAN_USE_SIM_TIME=false bash scripts/run_neupan.sh`。RobotPilot 和 RCS Bridge 仍分别启动。RobotPilot 在非仿真模式下默认禁用电池来源，需接入真实电池数据。

<a id="mapping"></a>
## 4. 建图与地图配对

### 4.1 选择场景

先关闭同一 ROS 域内已有的导航和 Gazebo 实例。**建图脚本默认加载 factory1，导航脚本默认加载 mini**。要复用默认仿真导航流程，请在 mini 场景建图。

```bash
bash scripts/mapping_mini.sh world:="$PWD/src/simulation/gazebo/worlds/mini/mini.world"
```

下列入口按需任选一个。

| 场景 | 命令 |
|---|---|
| 工厂建图 | `bash scripts/mapping_mini.sh` |
| 工厂建图并启用回环 | `bash scripts/mapping_mini.sh loop_closure:=true` |
| 无界面建图 | `bash scripts/mapping_mini.sh gui:=false use_rviz:=false` |
| 仅启动 Gazebo | `ros2 launch simulation gazebo.launch.py` |
| 仅预览模型 | `ros2 launch simulation display.launch.py` |

better_fastlio2 使用 `/livox/lidar`（10 Hz）和 `/livox/imu`（200 Hz）。仿真雷达内置 IMU 的加速度单位为 g，SI 版本为 `/livox/imu_si`。初始化时保持静止，看到 `IMU Initial Done` 并收到首帧 `/Odometry` 后再驾驶。

### 4.2 键盘驾驶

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

### 4.3 保存地图和位姿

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

### 4.4 生成二维地图

首次使用时在项目根目录编译转换工具。

```bash
cmake -S third_party/pcd2pgm -B third_party/pcd2pgm/build
cmake --build third_party/pcd2pgm/build -j2
```

在保存地图的终端继续执行。转换脚本只接受 `maps/` 下的项目相对路径。

```bash
bash scripts/pcd_to_map.sh "maps/$(basename "$MAP_DIR")"
ls -lh "$MAP_DIR"/{GlobalMap.pcd,map.pgm,map.yaml}
```

<a id="bundle"></a>
### 4.5 生成二维与三维地图配对清单

仅为新增或明确更新的地图执行。先确认 PCD、PGM 和 YAML 来自同一场景，且 YAML 中的 `image` 使用相对路径。以下操作在独立的仿真 ROS 域内完成，避免与正在运行的导航系统争用 `/map`。

1. 在保存地图的终端启动地图服务器和规划组件，保持该终端运行。

   ```bash
   echo "$MAP_DIR"
   ros2 launch robot_bringup planning.launch.py map:="$MAP_DIR/map.yaml" use_sim_time:=false
   ```

2. 在另一终端运行 `bash scripts/run_robotpilot.sh`。再开一个同域终端，执行以下命令，读取 `active_files.map_id`。等待当前地图的 12 位十六进制 ID 出现，排除 `Null` 或旧地图 ID。

   ```bash
   ros2 topic echo /ackermann/routes/catalog --once
   ```

3. 在读取 ID 的终端输入上面得到的地图目录和 ID。生成命令会写入或替换同目录下的 `map.bundle.json`。

   ```bash
   read -r -p "地图目录的绝对路径 " MAP_DIR
   read -r -p "当前地图 ID " MAP_ID
   ros2 run mission_manager map_bundle_manifest \
     --map-yaml "$MAP_DIR/map.yaml" \
     --globalmap-pcd "$MAP_DIR/GlobalMap.pcd" \
     --map-id "$MAP_ID"
   ```

4. 停止临时规划和 RobotPilot 进程。mini 场景可执行 `bash scripts/nav_liorf_neupan.sh "maps/$(basename "$MAP_DIR")"`。工厂场景用下面的命令替换第 2 节终端 1 的命令，再依次启动其他终端。

```bash
ros2 launch robot_bringup navigation_sim.launch.py \
  world:="$PWD/src/simulation/gazebo/worlds/factory/factory1.world" \
  map:="$MAP_DIR/map.yaml" map_pgm:="$MAP_DIR/map.pgm" \
  globalmap_pcd:="$MAP_DIR/GlobalMap.pcd"
```

切换 RobotPilot 中的二维地图不会替换 LIORF 的三维点云。更换地图组合后需重新启动导航并检查 `/localization/map_bundle`。

<a id="data"></a>
## 5. 任务、通信与数据保存

### 5.1 进程边界

| 组件 | 接口和职责 |
|---|---|
| [Mission Manager](src/extension/mission_manager/README.md) | 执行任务链、优先级调度、抢占与恢复、跳过、取消和终止。维护运行状态和恢复点 |
| [RCS Bridge](src/extension/rcs_bridge/README.md) | 订阅 `/rcs/mission/runtime` 和 `/rcs/upstream`，处理 MQTT 收发、业务反馈、风险闭环及遥控 |
| [RobotPilot](third_party/RobotPilot/README.md) | 通过 `/mission/state` 展示任务，通过 `/robot/events/outbox` 和 `/robot/events/ack` 完成业务事件交接 |
| [本体日志](src/extension/robot_log_manager/README.md) | 独立接收 `/robot/mission/events`、`/robot/log/events` 和已处理的上行业务结果 |
| [巡检适配器](src/extension/inspection_adapter) | 对接外部巡检模块。图像采集、相机姿态调整和识别算法由对应模块负责 |

RCS 实时上报和日志采集均不回查任务历史表。日志节点离线期间可能漏记实时事件。任务数据库出现故障时执行器请求停车，桥接器仍可独立发送遥测和第三方结果。

遥控默认关闭。启用前请阅读 [遥控接管与超时规则](src/extension/rcs_bridge/README.md#scheduling-and-takeover)。接管会取消当前和排队任务。普通导航无需开启此功能。

### 5.2 巡检联调

默认导航不启动巡检适配器。需要对接第三方执行模块时，使用以下命令替换第 2 节终端 1 的命令。

```bash
bash scripts/nav_liorf_neupan.sh maps/mini --inspection-adapter=external
```

仅在仿真中使用 `--inspection-adapter=fixture`，并显式设置 `ROBOT_MODE=simulation`。外部模块按[巡检机器人接口设计说明](docs/巡检机器人接口设计说明.md)提供业务结论、测量结果和文件引用。

### 5.3 持久化与日志保留

| 数据 | 默认位置 | 管理方式 |
|---|---|---|
| 任务运行库 | `~/.ros/ackermann_missions.sqlite3` | 保存任务、计划、恢复点和去重状态。v8 停止新增独立的任务与调度历史表 |
| RCS 桥接库 | `~/.ros/rcs_bridge_<编号哈希>.sqlite3` | 保存请求关联、待发送消息、风险状态和上传交接记录 |
| 本体运行日志 | `/var/log/robot/<ROBOT_ID>/` | 按本地自然日分片，生成日报、清单和压缩包 |
| 地图资产 | `maps/<地图目录>/` | 与运行日志分别管理，点云单独分发 |

日志随导航默认启动，仅记录系统、任务、告警、配置和巡检五类数据。排除 ROS 2 原始日志、传感器原始数据、导航过程、运动控制、设备遥测及 RCS 通信报文。

默认按上海时区每日 00:00 归档前一天的日志。正常保留当天及此前 14 天。**默认上传地址为空，未完成上传和交接的归档超过 15 天仍保留**，部署时需监控磁盘。文件走 HTTPS，MQTT 发送文件元数据。上传协议待与文件服务联调。

- [日志参数](src/extension/robot_log_manager/config/log_config.yaml) · [本体运行日志设计](docs/机器人本体运行日志设计说明.md)
- [任务数据库历史数据清理方案](docs/任务数据库历史数据清理方案.md) · [区域规则](src/extension/area_rules/README.md)

<a id="troubleshooting"></a>
## 6. 故障排查

| 现象 | 优先检查 |
|---|---|
| 找不到 `rcs_bridge` 或 `robot_contracts` | 重新构建工作区，在新终端加载 `install/setup.bash`，执行 `ros2 pkg prefix rcs_bridge` |
| 导航启动前提示缺少地图 | 核对相对路径、大小写、四个地图文件及点云来源，参见[地图核对](#maps) |
| 地图配对失败 | 查看 `/localization/map_bundle` 的 `reason`，比较清单、当前栅格 ID 和 LIORF 点云来源 |
| 任务被拒绝或车辆保持停车 | 检查定位、电池、软件停车、区域规则、关键故障和 RobotPilot 事件积压。不要跳过安全检查 |
| 有全局路径但没有局部控制 | 检查 `/plan`、`/scan` 和 NeuPAN 终端输出，核对 Conda 环境及仿真时钟 |
| RobotPilot 无法打开 | 检查 `npm ci`、`robotpilot_ui_package` 和本机 3000、5050 端口占用 |
| RCS 无业务反馈 | 核对机器人编号、主机时间、MQTT 地址、凭据、TLS 及 `/rcs/mission/runtime` |
| 日志未生成或磁盘持续增长 | 检查目录权限、`/robot/log/health`、上传配置及未确认归档 |
| Gazebo 或点云查看器出现 GLX 错误 | 检查图形驱动。可在命令前临时添加 `LIBGL_ALWAYS_SOFTWARE=1 __GLX_VENDOR_LIBRARY_NAME=mesa` |

### 专项资料

[差速底盘](docs/differential_drive.md) · [MID-360 仿真](src/simulation/MID360.md) · [MID-360 建图](src/mapping/better_fastlio2/MID360_MAPPING.md) · [NeuPAN 车辆配置](src/control/neupan_ros2/config/robots/turtlebot4/robot.yaml) · [ROS 话题说明](docs/topic_info.md)
