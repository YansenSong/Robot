# Web 前端

本目录包含 React 应用和 Vite 配置。ROS 启动流程见[仓库 README](../README.md)。

## 本地开发

使用 Node.js `20.19+` 或 `22.12+`（支持 Node 24）：

```bash
npm ci
npm run dev
```

Vite 在 `http://localhost:3000/` 提供服务，并绑定到 `0.0.0.0`。要查看实时
ROS 数据，必须能通过配置的主机和端口访问 rosbridge。

Vite 服务器不提供 Flask `/api/*` endpoint。要使用相关功能，需单独运行 ROS UI 后端。ROS 连接使用
页面主机名和默认端口；本地开发时主机名来自
[`src/shared/constants/index.js`](src/shared/constants/index.js)。浏览器侧的速度限制与通知偏好保存在本地运行配置中。

开发时如需显示 inspection 导航配置：

```bash
VITE_UI_PROFILE=inspection_demo npm run dev
```

也接受 `REACT_APP_UI_PROFILE=inspection_demo`。如需在生产构建中使用相同配置，请在运行
`npm run build` 前设置该变量。

## 前端生产构建

From the repository root, run:

```bash
bash scripts/build_frontend.sh
bash scripts/sync_frontend_to_ros.sh
```

第一个脚本会安装 lockfile 锁定的 npm 依赖，并将构建结果放到 `web/build/`；第二个脚本会将结果复制到
ROS 软件包的 `static/app/` 目录。之后请构建 ROS 工作区，以便已安装的软件包提供更新后的前端。

## 源码目录

- `src/app/` — 应用框架、共享 ROS 连接和 providers。
- `src/components/` — 共用面板和控件。
- `src/features/` — 设备、录制等功能模块。
- `src/pages/` — 路由页面和 `registry.js` 导航注册表。
- `src/shared/` — 常量、hooks、样式和共用辅助工具。
- `public/ros/` — 应用构建时包含的浏览器端 ROS 库。

Topic 名称集中定义在 `src/shared/constants/index.js`；消息类型和订阅在各组件中声明。
使用实时数据前，请对照机器人侧 ROS graph 核实 topic 契约。

## 机载屏幕

在导航栏选择“机载屏幕”，或直接打开 `/onboard`。该页面独立于管理平台侧栏，横屏并排显示二维导航地图和三维点云，窄屏自动上下排列，可通过“管理平台”返回原界面。

- 二维地图复用现有 `/ui/map`、定位和 TF 显示逻辑。
- 三维视图直接订阅 `sensor_msgs/PointCloud2`，默认 `/liorf_localization/mapping/cloud_registered_raw`。右上角提供俯视、自由视角、跟随机器人三种模式。俯视采用固定方向的正交投影；自由视角可拖动旋转，采用透视投影。跟随模式参考 Autoware `psim_test_map.rviz` 的 `ThirdPersonFollower`（目标 `base_link`、距离 18 米），使用车后上方透视视角，随位置和航向更新，保持世界 Z 轴朝上。
  跟随位姿来自 LIORF 融合输出 `/odom`（`nav_msgs/Odometry`，`child_frame_id=base_link`），要求与点云的 `header.frame_id` 一致，不将未变换的位姿用于跟随。超过 1.5 秒无位姿时暂停跟随并提示；拖动退出跟随进入自由视角。机器人必须实际发布此话题。
- 三维视图使用消息的原始 `header.frame_id`，不跨坐标系叠加；拖动旋转，滚轮/按钮缩放和复位，颜色表示相对高度。实时扫描默认保留最近 3 秒，可选择仅当前帧或保留 5 秒；这是有上限的显示缓存，不是建图。
- 点云订阅限速为 2 Hz，浏览器最多抽样显示 80,000 点；这只限制浏览器处理与绘制，不减少原始消息的网络体积。大地图建议机器人侧先降采样。
- 状态栏显示未连接、等待数据及超过 5 秒未更新的过期状态（低频全局地图也可能显示过期）；无 WebGL 时会显示错误提示。

`npm run build` 后按上述生产构建流程同步到 ROS 包。机载浏览器直接访问 UI 服务的 `/onboard`，点击“全屏显示”使用。

三维视图叠加按底盘尺寸绘制的轻量模型（车身、四轮、雷达），使用 `/odom` 的完整姿态四元数。车轮不展示实时转向和转动。橙色圈是便于远距离识别的定位标记，圈上的方向线和车身箭头指向车头；车体自身保持实际尺寸。位姿超时或坐标系不匹配时隐藏模型。滚轮向前放大、向后缩小，缩放不会退出跟随模式。

点云使用约 2.5 CSS 像素的方点（适配屏幕 DPR），颜色参考 RViz AxisColor 的 Z 轴自动范围和彩虹映射：低处红色，经黄、绿、青、蓝，到高处紫色。高度范围取当前显示点云的 Z 极值，与相机中心无关。左键拖动旋转，中键拖动按屏幕平面平移，滚轮缩放；俯视中平移保持俯视，跟随中平移退出跟随。

三维规划路径与二维地图共用 `/plan`（`nav_msgs/Path`）。前端通过 `/tf` 和 `/ui/tf_static` 将路径转换到点云坐标系，显示为浅绿色线管；保持原始路径高度并抬高 6 厘米以减少与地面的重叠。坐标变换缺失或动态 TF 超过 2 秒未更新时隐藏路径并提示等待；新 `/goal_pose` 会清除旧线，空路径消息也会清除显示。切换点云保留时间后可从缓存恢复当前路径。
