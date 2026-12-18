# RobotPilot 上层管理接口对接文档

> 范围：当前工作区 `third_party/RobotPilot` 的实际实现；整理日期：2026-11-14。
> 本文是现状清单，不代表新增接口或未来承诺。REST 路由由源码逐项核对，ROS 外部依赖按当前项目实现说明；未启动实车做在线联调。
> 新增远程业务接口：[REST操作、操作SSE与地图/点云业务WebSocket](remote-management.md)。公司前端优先使用这些入口，旧ROS协议保留用于兼容。
> 阅读顺序：第一部分看功能清单，第二部分看逐接口数据格式，第三部分看共享数据结构，最后看 WebSocket / ROS / Agent 协议及现有限制。

## 一、接口作用概览

### 1.1 对接入口

|入口|用途|地址/协议|
|---|---|---|
|版本化管理 API|机器人状态、模板、运行、排程、故障、资产和巡检|`/api/v1/robots/{robot_id}/...`，HTTP JSON|
|认证与用户|登录、会话、权限、用户管理|`/api/auth/status`、`/api/v1/auth/*`、`/api/v1/users`|
|辅助 API|相机、录制、旧版积木和文本计划|`/api/camera/*`、`/api/recordings*` 等|
|ROS 数据与操作|地图栅格、传感器、TF、地图/路线编辑、软件停止|rosbridge WebSocket；local模式通过同源 `/rosbridge` 反向代理|
|Agent 网关（可选）|自然语言助手会话和流式工具结果|`/agent-api/health`、`/agent-api/ws`；默认 `127.0.0.1:8769`|
|Alpha MCP（可选）|供 Agent 使用的机器人业务工具|MCP stdio；不是 HTTP REST|

Flask 开发默认地址 `http://127.0.0.1:5050`；生产 `AUTH_MODE=local` 使用 HTTPS，实际主机和端口由部署决定。默认 robot_id 为 `robot-001`，应先查询认证状态或当前用户，不能把示例 ID 当作所有设备通用 ID。当前服务是单机器人实例，不提供车队列表、分配机器人或跨设备调度 API。

下表中 `R` 代表 `/api/v1/robots/{robot_id}`。权限为最低角色，高角色包含低角色能力：Viewer < Operator < Engineer < Admin。`公开`仅指无需登录。自动 HEAD/OPTIONS 不作为独立业务接口列出。

|方法|路径|作用|最低权限|
|---|---|---|---|
|POST|`/api/v1/auth/login`|登录并设置会话 Cookie|公开|
|GET|`/api/v1/auth/me`|查询当前用户|Viewer|
|GET|`/api/v1/auth/csrf`|获取当前会话 CSRF token|Viewer|
|POST|`/api/v1/auth/logout`|退出并删除会话|Viewer|
|GET|`/api/v1/users`|列出用户|Admin|
|POST|`/api/v1/users`|创建用户|Admin|
|PATCH|`/api/v1/users/<username>`|修改角色、机器人归属、启用状态|Admin|
|GET|`R/maps/saved/<group_name>/<map_name>`|读取离线地图尺寸和坐标信息|Viewer|
|GET|`R/maps/saved/<group_name>/<map_name>/image`|获取离线地图图片|Viewer|
|GET|`R/maps/saved/<group_name>/<map_name>/rules`|读取离线地图区域规则|Viewer|
|POST|`R/maps/saved/<group_name>/<map_name>/rules`|修改离线地图规则|Engineer|
|GET|`R/maps/saved/by-id/<map_id>/rules`|按地图内容 ID 查找离线规则|Viewer|
|GET|`R/maps/catalog`|列出地图目录及版本摘要|Viewer|
|GET|`R/maps/catalog/<group_name>/<map_name>`|读取地图元数据和版本|Viewer|
|PATCH|`R/maps/catalog/<group_name>/<map_name>`|修改园区、楼宇、楼层等元数据|Engineer|
|GET|`R/maps/catalog/<group_name>/<map_name>/versions`|列出已记录地图版本|Viewer|
|POST|`R/maps/catalog/<group_name>/<map_name>/versions`|为当前地图文件记录版本清单|Engineer|
|GET|`R/status`|读取机器人综合状态及自主运行条件|Viewer|
|GET|`R/inspection/capabilities`|查询巡检执行器能力与在线状态|Viewer|
|POST|`R/battery/scenario`|设置仿真电池情景|Engineer|
|GET|`R/health`|读取健康诊断、存储与在线状态|Viewer|
|GET|`R/build`|查询构建版本和数据库 schema|Viewer|
|GET|`R/events`|订阅机器人实时事件|Viewer|
|GET|`R/events/history`|检索持久化机器人事件|Viewer|
|GET|`R/missions`|列出任务模板|Viewer|
|GET|`R/routes`|列出已保存路线|Viewer|
|POST|`R/routes/<map_id>/<route_name>/mission`|把路线快照保存为任务模板|Operator|
|GET|`R/missions/<mission_id>`|读取单个任务模板|Viewer|
|GET|`R/waypoints`|列出指定地图的命名点位|Viewer|
|POST|`R/waypoints`|创建命名点位|Engineer|
|GET|`R/waypoints/<waypoint_id>`|读取命名点位|Viewer|
|PATCH|`R/waypoints/<waypoint_id>`|修改命名点位|Engineer|
|DELETE|`R/waypoints/<waypoint_id>`|删除命名点位|Engineer|
|POST|`R/missions`|保存任务模板|Operator|
|PUT|`R/missions/<mission_id>`|更新任务模板|Operator|
|DELETE|`R/missions/<mission_id>`|删除任务模板|Operator|
|POST|`R/tasks`|启动一次任务运行|Operator|
|GET|`R/tasks`|获取当前运行及近期历史|Viewer|
|GET|`R/tasks/<task_id>`|查询一次任务执行状态|Viewer|
|POST|`R/tasks/<task_id>/commands`|暂停、恢复、取消、重试、跳步或解除保持|Operator|
|GET|`R/schedules`|列出排程|Viewer|
|GET|`R/schedules/<schedule_id>/runs`|查询某排程的触发记录|Viewer|
|POST|`R/schedules`|创建定时排程|Operator|
|PATCH|`R/schedules/<schedule_id>`|修改定时排程|Operator|
|DELETE|`R/schedules/<schedule_id>`|删除定时排程|Operator|
|GET|`R/commands/<command_id>`|查询异步命令确认结果|Viewer|
|GET|`R/audit`|查询 API 写操作审计|Engineer|
|GET|`R/faults`|按模块、级别、时间筛选故障|Viewer|
|GET|`R/faults/<fault_id>`|读取单个故障|Viewer|
|POST|`R/faults/<fault_id>/ack`|确认已知晓故障|Operator|
|POST|`R/faults/<fault_id>/clear`|清理已恢复的故障记录|Engineer|
|GET|`R/config`|读取平台当前配置|Viewer|
|GET|`R/config/versions`|列出平台配置版本|Viewer|
|PUT|`R/config`|创建并发布低电量阈值配置|Engineer|
|POST|`R/config/versions/<int:version>/activate`|激活某配置版本并发布|Engineer|
|GET|`R/logs`|检索每日日志文件|Viewer|
|GET|`R/logs/<log_id>/download`|下载日志文件|Operator|
|GET|`R/assets`|列出巡检对象资产|Viewer|
|POST|`R/assets`|创建巡检对象资产|Engineer|
|PATCH|`R/assets/<asset_id>`|修改资产信息或启停|Engineer|
|GET|`R/assets/<asset_id>/waypoints`|查询资产关联的点位|Viewer|
|PUT|`R/assets/<asset_id>/waypoints/<waypoint_id>`|关联资产和点位|Engineer|
|DELETE|`R/assets/<asset_id>/waypoints/<waypoint_id>`|解除资产与点位关联|Engineer|
|GET|`R/inspection/results`|检索巡检结果|Viewer|
|GET|`R/inspection/results/<result_id>`|读取巡检结果与证据元数据|Viewer|
|GET|`R/inspection/tasks`|检索近期巡检运行|Viewer|
|GET|`R/inspection/evidence/<evidence_id>`|读取证据元数据|Viewer|
|GET|`R/waypoints/<waypoint_id>/action-plan`|读取点位动作计划|Viewer|
|PUT|`R/waypoints/<waypoint_id>/action-plan`|保存点位动作计划|Engineer|
|POST|`R/inspection/tasks`|编译巡检模板或编译后启动|Operator|
|GET|`R/inspection/alerts`|列出巡检异常告警|Viewer|
|GET|`R/inspection/alerts/<alert_id>`|读取异常告警和证据|Viewer|
|PATCH|`R/inspection/alerts/<alert_id>`|推进异常告警处理状态并写备注|Operator|
|GET|`/api/auth/status`|查询认证模式与机器人标识|Viewer|
|GET|`/api/camera/stream`|代理相机实时视频|Viewer|
|GET|`/api/block-programs`|列出旧版积木程序|Viewer|
|GET|`/api/block-programs/<path:name>`|读取旧版积木程序|Viewer|
|POST|`/api/block-programs/<path:name>`|保存旧版积木程序|Operator|
|DELETE|`/api/block-programs/<path:name>`|删除旧版积木程序|Operator|
|GET|`/api/block-locations`|读取旧版命名位置|Viewer|
|POST|`/api/block-locations/<path:name>`|保存旧版命名位置|Engineer|
|DELETE|`/api/block-locations/<path:name>`|删除旧版命名位置|Engineer|
|GET|`/api/block-run-history`|读取旧版程序运行历史|Viewer|
|POST|`/api/block-run-history`|写入旧版程序运行历史|Operator|
|DELETE|`/api/block-run-history`|清空旧版程序历史|Engineer|
|POST|`/api/voice-plan`|把文本指令转换为动作计划|Operator|
|GET|`/api/devices/serial-ports`|枚举后端主机串口|Engineer|
|GET|`/api/recordings`|列出录制文件|Viewer|
|GET|`/api/recordings/status`|查询当前录制和回放|Viewer|
|POST|`/api/recordings/start`|开始 rosbag 录制|Engineer|
|POST|`/api/recordings/stop`|停止当前录制|Engineer|
|DELETE|`/api/recordings/<recording_id>`|删除录制及磁盘文件|Engineer|
|GET|`/api/recordings/<recording_id>/download`|下载录制压缩包|Engineer|
|POST|`/api/recordings/<recording_id>/replay/start`|开始回放录制|Engineer|
|POST|`/api/recordings/replay/stop`|停止当前回放|Engineer|
|POST|`/api/recordings/replay/pause`|暂停当前回放|Engineer|
|POST|`/api/recordings/replay/resume`|继续当前回放|Engineer|

|POST|`R/map-operations`|提交地图操作|Engineer|
|POST|`R/route-operations`|提交路线操作|Engineer|
|POST|`R/software-stop/commands`|提交软件停止或释放|Operator|
|GET|`R/operations/<operation_id>`|查询地图/路线/停止操作|Viewer|
|POST|`R/operations/<operation_id>/reconcile`|人工核实并关闭未知结果|Engineer|
|GET|`R/operations/events`|订阅持久化操作事件|Viewer|
|GET|`R/routes/current`|读取当前路线草稿|Viewer|
|GET|`R/telemetry`|查询业务遥测能力|Viewer|

原有 **97 个 HTTP 业务操作**（按方法+路径计数；其中包含一个 SSE 流和一个相机流），新增8个远程业务HTTP操作后共105个，见[远程管理接入](remote-management.md)；另有Agent健康HTTP、Agent WebSocket、业务遥测WebSocket、ROS WebSocket和MCP工具。

## 二、HTTP 通用规则与逐接口格式

### 2.1 认证、请求头与错误

- Flask请求体上限2 MiB，超限返回413。
- `Content-Type: application/json`：有 JSON 请求体时使用。路径占位符在实际请求中替换为 URL 编码后的值，不保留尖括号。
- `AUTH_MODE=local`：登录后携带 `robotpilot_session` Cookie，`HttpOnly; Secure; SameSite=Strict; Path=/`，有效期12小时。非 GET/HEAD/OPTIONS 的 API 请求还须带 `X-CSRF-Token`，登录接口除外。当前没有 Bearer token / OAuth / 公司 SSO 接口。
- `X-Request-ID`：可传8–128位 `[A-Za-z0-9._:-]` 请求关联 ID；不合法或省略则服务端生成 UUID。API 响应带 `X-Request-Id`。
- `Idempotency-Key`：下文标注的命令必填，8–128字符；同一操作重试复用同一 key，同 key 不同命令内容返回409。当前命令表 key 全局唯一，建议每个业务操作使用 UUID。
- `If-Match: "3"`：乐观锁，数字来自资源的 `revision`；平台配置使用 `version`。这里使用数字版本，不是文件摘要。首次动作计划、地图元数据使用0；其他资源通常从1开始。
- `AUTH_MODE=open`：仅允许回环监听，请求被赋予本地 Admin；用户管理和登录不可用。logout实现依赖本地会话存储，open模式不要调用。open模式不适合作为公司远程接入方式。
- Flask CORS默认放行localhost/127.0.0.1:3000，可通过ROBOTPILOT_ALLOWED_ORIGINS配置完整来源；现已允许If-Match与Last-Event-ID，并暴露X-Request-Id、Location响应头。公司前端仍优先使用同源TLS反向代理，以满足Secure、SameSite=Strict会话要求。

常规 API HTTP 错误响应：

```json
{"code":409,"message":"具体错误说明","request_id":"请求关联ID"}
```

|HTTP状态|含义|
|---|---|
|200 / 201 / 204|成功 / 创建成功 / 成功且无响应体|
|202|命令 accepted 或 pending；必须继续查命令和任务|
|400|参数/枚举/格式不合法|
|401 / 403|未登录 / 权限、机器人归属或CSRF不通过|
|404|资源不存在或该模式未提供能力|
|409|业务状态冲突、机器人拒绝命令或幂等冲突|
|412 / 428|版本已改变 / 缺少必需版本头（部分接口缺失头直接412）|
|503|ROS、数据库、上游或能力不可用|

数据库故障可能返回字符串 `code:"DATABASE_UNAVAILABLE"`。写操作审计失败可能把已执行请求改为503并返回 `code:"AUDIT_UNAVAILABLE",status:"unknown"`；此时先查询状态再决定后续动作。业务命令拒绝使用 `CommandResult.error`，与通用 HTTP 错误对象不同。不要假定所有失败都有同一种结构。

### 2.2 逐接口请求与响应

以下 JSON 简写中 `?` 表示可选，`[]` 表示数组；未写 body 表示无需请求体。字段类型及约束见第三部分；非特殊说明时成功状态200。每条都给出实现位置，方便后续维护。

#### H001 登录并设置会话 Cookie

`POST /api/v1/auth/login`

- 权限：公开。
- 请求：{username:string,password:string}。
- 响应：200 {csrf_token:string,expires_at:integer}；同时 Set-Cookie。
- 实现：[`auth.py:316`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L316)。

#### H002 查询当前用户

`GET /api/v1/auth/me`

- 权限：Viewer。
- 请求：无。
- 响应：{username:string,role:Role,robot_id:string}。
- 实现：[`auth.py:337`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L337)。

#### H003 获取当前会话 CSRF token

`GET /api/v1/auth/csrf`

- 权限：Viewer。
- 请求：无。
- 响应：{csrf_token:string或null}。
- 实现：[`auth.py:342`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L342)。

#### H004 退出并删除会话

`POST /api/v1/auth/logout`

- 权限：Viewer。
- 请求：无。
- 响应：{ok:true}；清除 Cookie；仅 local 模式可正常使用。
- 实现：[`auth.py:347`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L347)。

#### H005 列出用户

`GET /api/v1/users`

- 权限：Admin。
- 请求：无。
- 响应：{users:[{username,role,robot_id,enabled:0或1}]}。
- 实现：[`auth.py:355`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L355)。

#### H006 创建用户

`POST /api/v1/users`

- 权限：Admin。
- 请求：{username,password,role,robot_id?}；密码 12–1024 字符；robot_id 默认本站机器人。
- 响应：201 {created:true}。
- 实现：[`auth.py:362`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L362)。

#### H007 修改角色、机器人归属、启用状态

`PATCH /api/v1/users/<username>`

- 权限：Admin。
- 请求：{role?:Role,robot_id?:string,enabled?:boolean}；未提供字段保留。
- 响应：{updated:true}。
- 实现：[`auth.py:379`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py#L379)。

#### H008 读取离线地图尺寸和坐标信息

`GET /api/v1/robots/<robot_id>/maps/saved/<group_name>/<map_name>`

- 权限：Viewer。
- 请求：query source?:ui或project，默认 ui。
- 响应：SavedMap。
- 实现：[`platform_api.py:1867`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1867)。

#### H009 获取离线地图图片

`GET /api/v1/robots/<robot_id>/maps/saved/<group_name>/<map_name>/image`

- 权限：Viewer。
- 请求：query source?:ui或project。
- 响应：image/png 二进制。
- 实现：[`platform_api.py:1873`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1873)。

#### H010 读取离线地图区域规则

`GET /api/v1/robots/<robot_id>/maps/saved/<group_name>/<map_name>/rules`

- 权限：Viewer。
- 请求：query source?:ui或project。
- 响应：{map_key,map_id,version,rules:Rule[]}。
- 实现：[`platform_api.py:1880`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1880)。

#### H011 修改离线地图规则

`POST /api/v1/robots/<robot_id>/maps/saved/<group_name>/<map_name>/rules`

- 权限：Engineer。
- 请求：query source?；body {map_key,expected_version:integer,action:RuleAction,rule:object}。
- 响应：{map_key,version,rules:Rule[]}；冲突 409。
- 实现：[`platform_api.py:1888`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1888)。

#### H012 按地图内容 ID 查找离线规则

`GET /api/v1/robots/<robot_id>/maps/saved/by-id/<map_id>/rules`

- 权限：Viewer。
- 请求：path map_id:12 位小写十六进制。
- 响应：{map_id,map_key,source,group,map,version,rules:Rule[]}。
- 实现：[`platform_api.py:1904`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1904)。

#### H013 列出地图目录及版本摘要

`GET /api/v1/robots/<robot_id>/maps/catalog`

- 权限：Viewer。
- 请求：无。
- 响应：{robot_id,maps:[{group,map,metadata:MapMetadata或null,checksum,version_id,asset_count,version_count}],project_maps:[{name,loadable:boolean}]}。
- 实现：[`platform_api.py:1936`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1936)。

#### H014 读取地图元数据和版本

`GET /api/v1/robots/<robot_id>/maps/catalog/<group_name>/<map_name>`

- 权限：Viewer。
- 请求：path group_name,map_name。
- 响应：{metadata:MapMetadata,current_checksum,current_version_id,asset_count,versions:MapVersion[]}。
- 实现：[`platform_api.py:1977`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1977)。

#### H015 修改园区、楼宇、楼层等元数据

`PATCH /api/v1/robots/<robot_id>/maps/catalog/<group_name>/<map_name>`

- 权限：Engineer。
- 请求：If-Match 当前 revision（首次 0）；body MapMetadataPatch。
- 响应：MapMetadata。
- 实现：[`platform_api.py:1997`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L1997)。

#### H016 列出已记录地图版本

`GET /api/v1/robots/<robot_id>/maps/catalog/<group_name>/<map_name>/versions`

- 权限：Viewer。
- 请求：无。
- 响应：{versions:MapVersion[]}。
- 实现：[`platform_api.py:2019`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2019)。

#### H017 为当前地图文件记录版本清单

`POST /api/v1/robots/<robot_id>/maps/catalog/<group_name>/<map_name>/versions`

- 权限：Engineer。
- 请求：无；按文件 checksum 去重。
- 响应：201 {version:MapVersion,created:true}；已存在 200、created:false。
- 实现：[`platform_api.py:2025`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2025)。

#### H018 读取机器人综合状态及自主运行条件

`GET /api/v1/robots/<robot_id>/status`

- 权限：Viewer。
- 请求：无。
- 响应：RobotStatus，见共享结构。
- 实现：[`platform_api.py:2040`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2040)。

#### H019 查询巡检执行器能力与在线状态

`GET /api/v1/robots/<robot_id>/inspection/capabilities`

- 权限：Viewer。
- 请求：无。
- 响应：InspectionCapabilities；MissionManager 离线返回 503 {online:false,stale:true,actions:[],reason}。
- 实现：[`platform_api.py:2108`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2108)。

#### H020 设置仿真电池情景

`POST /api/v1/robots/<robot_id>/battery/scenario`

- 权限：Engineer。
- 请求：{scenario:string}；枚举见电池说明。
- 响应：202 {status:"accepted",scenario,simulated:true}。
- 实现：[`platform_api.py:2120`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2120)。

#### H021 读取健康诊断、存储与在线状态

`GET /api/v1/robots/<robot_id>/health`

- 权限：Viewer。
- 请求：无。
- 响应：Health，见共享结构。
- 实现：[`platform_api.py:2142`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2142)。

#### H022 查询构建版本和数据库 schema

`GET /api/v1/robots/<robot_id>/build`

- 权限：Viewer。
- 请求：无。
- 响应：{robot_id,package,version,package_version,commit,built_at,ros_distro,frontend_build,robot_mode,battery_source,schema_versions:{platform:integer,auth:integer或null}}。
- 实现：[`platform_api.py:2189`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2189)。

#### H023 订阅机器人实时事件

`GET /api/v1/robots/<robot_id>/events`

- 权限：Viewer。
- 请求：header Last-Event-ID?:integer，默认 0。
- 响应：text/event-stream；见 SSE 协议。
- 实现：[`platform_api.py:2209`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2209)。

#### H024 检索持久化机器人事件

`GET /api/v1/robots/<robot_id>/events/history`

- 权限：Viewer。
- 请求：query limit?:1–200 默认50,before?:正整数,type?,severity?,task_id?,request_id?,from?,to?；时间带时区。
- 响应：{events:RobotEvent[],next_before:integer或null}。
- 实现：[`platform_api.py:2269`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2269)。

#### H025 列出任务模板

`GET /api/v1/robots/<robot_id>/missions`

- 权限：Viewer。
- 请求：无。
- 响应：{missions:Mission[]}。
- 实现：[`platform_api.py:2304`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2304)。

#### H026 列出已保存路线

`GET /api/v1/robots/<robot_id>/routes`

- 权限：Viewer。
- 请求：无。
- 响应：{routes:[{name,map_id,map,group,route_key}]}。
- 实现：[`platform_api.py:2309`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2309)。

#### H027 把路线快照保存为任务模板

`POST /api/v1/robots/<robot_id>/routes/<map_id>/<route_name>/mission`

- 权限：Operator。
- 请求：Idempotency-Key；无 body；route_name 不带 .csv；map_id 为12位小写十六进制。
- 响应：CommandResult 加 mission_id；不会在此接口启动任务。
- 实现：[`platform_api.py:2314`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2314)。

#### H028 读取单个任务模板

`GET /api/v1/robots/<robot_id>/missions/<mission_id>`

- 权限：Viewer。
- 请求：path mission_id。
- 响应：Mission；不存在404。
- 实现：[`platform_api.py:2337`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2337)。

#### H029 列出指定地图的命名点位

`GET /api/v1/robots/<robot_id>/waypoints`

- 权限：Viewer。
- 请求：query map_id 必填、1–128字符。
- 响应：{robot_id,map_id,waypoints:Waypoint[]}。
- 实现：[`platform_api.py:2345`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2345)。

#### H030 创建命名点位

`POST /api/v1/robots/<robot_id>/waypoints`

- 权限：Engineer。
- 请求：body WaypointInput；必须绑定当前地图。
- 响应：201 Waypoint；同图重名409。
- 实现：[`platform_api.py:2353`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2353)。

#### H031 读取命名点位

`GET /api/v1/robots/<robot_id>/waypoints/<waypoint_id>`

- 权限：Viewer。
- 请求：path waypoint_id。
- 响应：Waypoint。
- 实现：[`platform_api.py:2367`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2367)。

#### H032 修改命名点位

`PATCH /api/v1/robots/<robot_id>/waypoints/<waypoint_id>`

- 权限：Engineer。
- 请求：If-Match；body WaypointInput 的部分字段。
- 响应：Waypoint；版本冲突412。
- 实现：[`platform_api.py:2375`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2375)。

#### H033 删除命名点位

`DELETE /api/v1/robots/<robot_id>/waypoints/<waypoint_id>`

- 权限：Engineer。
- 请求：If-Match；无body。
- 响应：204 空响应；被模板引用409；无法检查引用503。
- 实现：[`platform_api.py:2401`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2401)。

#### H034 保存任务模板

`POST /api/v1/robots/<robot_id>/missions`

- 权限：Operator。
- 请求：Idempotency-Key；body Mission。
- 响应：CommandResult。
- 实现：[`platform_api.py:2425`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2425)。

#### H035 更新任务模板

`PUT /api/v1/robots/<robot_id>/missions/<mission_id>`

- 权限：Operator。
- 请求：Idempotency-Key；body Mission，id 必须等于路径 mission_id。
- 响应：CommandResult。
- 实现：[`platform_api.py:2433`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2433)。

#### H036 删除任务模板

`DELETE /api/v1/robots/<robot_id>/missions/<mission_id>`

- 权限：Operator。
- 请求：Idempotency-Key；无body。
- 响应：CommandResult。
- 实现：[`platform_api.py:2441`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2441)。

#### H037 启动一次任务运行

`POST /api/v1/robots/<robot_id>/tasks`

- 权限：Operator。
- 请求：Idempotency-Key；{mission_id:string}。
- 响应：CommandResult，确认后可能包含 task_id。
- 实现：[`platform_api.py:2446`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2446)。

#### H038 获取当前运行及近期历史

`GET /api/v1/robots/<robot_id>/tasks`

- 权限：Viewer。
- 请求：无。
- 响应：{current:Task或null,history:Task[]}。
- 实现：[`platform_api.py:2455`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2455)。

#### H039 查询一次任务执行状态

`GET /api/v1/robots/<robot_id>/tasks/<task_id>`

- 权限：Viewer。
- 请求：path task_id。
- 响应：Task。
- 实现：[`platform_api.py:2461`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2461)。

#### H040 暂停、恢复、取消、重试、跳步或解除保持

`POST /api/v1/robots/<robot_id>/tasks/<task_id>/commands`

- 权限：Operator。
- 请求：Idempotency-Key；{action:"pause"或"resume"或"cancel"或"retry"或"skip"或"release_hold"}。
- 响应：CommandResult；动作能否执行由机器人当前状态决定。
- 实现：[`platform_api.py:2471`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2471)。

#### H041 列出排程

`GET /api/v1/robots/<robot_id>/schedules`

- 权限：Viewer。
- 请求：无。
- 响应：{schedules:Schedule[]}。
- 实现：[`platform_api.py:2480`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2480)。

#### H042 查询某排程的触发记录

`GET /api/v1/robots/<robot_id>/schedules/<schedule_id>/runs`

- 权限：Viewer。
- 请求：path schedule_id。
- 响应：{schedule_id,runs:ScheduleRun[]}；排程不存在404。
- 实现：[`platform_api.py:2486`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2486)。

#### H043 创建定时排程

`POST /api/v1/robots/<robot_id>/schedules`

- 权限：Operator。
- 请求：Idempotency-Key；{schedule:ScheduleInput}。
- 响应：CommandResult，确认后可能包含 schedule_id。
- 实现：[`platform_api.py:2499`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2499)。

#### H044 修改定时排程

`PATCH /api/v1/robots/<robot_id>/schedules/<schedule_id>`

- 权限：Operator。
- 请求：Idempotency-Key、If-Match；body ScheduleInput 的部分字段。
- 响应：CommandResult；版本冲突412。
- 实现：[`platform_api.py:2514`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2514)。

#### H045 删除定时排程

`DELETE /api/v1/robots/<robot_id>/schedules/<schedule_id>`

- 权限：Operator。
- 请求：Idempotency-Key、If-Match；无body。
- 响应：CommandResult。
- 实现：[`platform_api.py:2545`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2545)。

#### H046 查询异步命令确认结果

`GET /api/v1/robots/<robot_id>/commands/<command_id>`

- 权限：Viewer。
- 请求：path command_id。
- 响应：CommandResult；不是任务到达结果。
- 实现：[`platform_api.py:2567`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2567)。

#### H047 查询 API 写操作审计

`GET /api/v1/robots/<robot_id>/audit`

- 权限：Engineer。
- 请求：query limit?默认100并裁剪至1–200,before?:正整数,actor?,request_id?,method?,from?,to?。
- 响应：{entries:[{id,request_id,actor,robot_id,method,path,status_code,timestamp}],next_before:integer或null}。
- 实现：[`platform_api.py:2600`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2600)。

#### H048 按模块、级别、时间筛选故障

`GET /api/v1/robots/<robot_id>/faults`

- 权限：Viewer。
- 请求：query active?:"true",status?:all或active或resolved或cleared,module?,severity?:WARNING或ERROR,from?,to?,limit?默认100裁剪1–500,offset?默认0。
- 响应：{faults:Fault[],total,limit,offset,next_offset:integer或null}。
- 实现：[`platform_api.py:2619`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2619)。

#### H049 读取单个故障

`GET /api/v1/robots/<robot_id>/faults/<fault_id>`

- 权限：Viewer。
- 请求：path fault_id。
- 响应：Fault。
- 实现：[`platform_api.py:2666`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2666)。

#### H050 确认已知晓故障

`POST /api/v1/robots/<robot_id>/faults/<fault_id>/ack`

- 权限：Operator。
- 请求：无body。
- 响应：Fault；写入 acknowledged_by、acknowledged_at。
- 实现：[`platform_api.py:2674`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2674)。

#### H051 清理已恢复的故障记录

`POST /api/v1/robots/<robot_id>/faults/<fault_id>/clear`

- 权限：Engineer。
- 请求：无body。
- 响应：Fault；机器人端未恢复或已清理409。
- 实现：[`platform_api.py:2682`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2682)。

#### H052 读取平台当前配置

`GET /api/v1/robots/<robot_id>/config`

- 权限：Viewer。
- 请求：无。
- 响应：{scope:"platform",...ConfigVersion}。
- 实现：[`platform_api.py:2695`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2695)。

#### H053 列出平台配置版本

`GET /api/v1/robots/<robot_id>/config/versions`

- 权限：Viewer。
- 请求：无。
- 响应：{versions:[{version,active,actor,created_at}]}（最多100条摘要，不含config）。
- 实现：[`platform_api.py:2700`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2700)。

#### H054 创建并发布低电量阈值配置

`PUT /api/v1/robots/<robot_id>/config`

- 权限：Engineer。
- 请求：If-Match 当前配置 version；{low_battery_threshold:integer[1,99]}，不允许其他字段。
- 响应：201 {scope:"platform",runtime_delivery:"published",...ConfigVersion}。
- 实现：[`platform_api.py:2705`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2705)。

#### H055 激活某配置版本并发布

`POST /api/v1/robots/<robot_id>/config/versions/<int:version>/activate`

- 权限：Engineer。
- 请求：path version:integer；无body。
- 响应：{scope:"platform",runtime_delivery:"published",...ConfigVersion}。
- 实现：[`platform_api.py:2727`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2727)。

#### H056 检索每日日志文件

`GET /api/v1/robots/<robot_id>/logs`

- 权限：Viewer。
- 请求：query module?,task_id?,fault_code?,from?,to?,limit?:1–200默认50,offset?:0–100000默认0。
- 响应：{logs:LogFile[],total,limit,offset,next_offset,truncated:boolean,time_field:"modified_at"}。
- 实现：[`platform_api.py:2842`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2842)。

#### H057 下载日志文件

`GET /api/v1/robots/<robot_id>/logs/<log_id>/download`

- 权限：Operator。
- 请求：path log_id，取自日志列表。
- 响应：文件附件；不存在404。
- 实现：[`platform_api.py:2938`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2938)。

#### H058 列出巡检对象资产

`GET /api/v1/robots/<robot_id>/assets`

- 权限：Viewer。
- 请求：query map_id?；最多200条、按name排序。
- 响应：{assets:Asset[]}。
- 实现：[`platform_api.py:2951`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2951)。

#### H059 创建巡检对象资产

`POST /api/v1/robots/<robot_id>/assets`

- 权限：Engineer。
- 请求：{name:string[1,100],map_id:string,metadata?:object}；metadata JSON长度≤8192；绑定当前地图。
- 响应：201 {asset_id,map_id,map_version_id,revision:1}。
- 实现：[`platform_api.py:2969`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2969)。

#### H060 修改资产信息或启停

`PATCH /api/v1/robots/<robot_id>/assets/<asset_id>`

- 权限：Engineer。
- 请求：If-Match；{name?,metadata?:object,map_id?,active?:boolean}；metadata整体替换。
- 响应：{asset_id,name,map_id,map_version_id,metadata,revision}。
- 实现：[`platform_api.py:2995`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L2995)。

#### H061 查询资产关联的点位

`GET /api/v1/robots/<robot_id>/assets/<asset_id>/waypoints`

- 权限：Viewer。
- 请求：path asset_id。
- 响应：{waypoints:[Waypoint 加 linked_at]}；该接口enabled可为0/1。
- 实现：[`platform_api.py:3033`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3033)。

#### H062 关联资产和点位

`PUT /api/v1/robots/<robot_id>/assets/<asset_id>/waypoints/<waypoint_id>`

- 权限：Engineer。
- 请求：无body；二者地图和版本必须一致。
- 响应：201 {asset_id,waypoint_id,linked:true}；重复关联仍201。
- 实现：[`platform_api.py:3045`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3045)。

#### H063 解除资产与点位关联

`DELETE /api/v1/robots/<robot_id>/assets/<asset_id>/waypoints/<waypoint_id>`

- 权限：Engineer。
- 请求：无body。
- 响应：204 空响应；关联不存在404。
- 实现：[`platform_api.py:3059`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3059)。

#### H064 检索巡检结果

`GET /api/v1/robots/<robot_id>/inspection/results`

- 权限：Viewer。
- 请求：query task_id?,waypoint_id?,asset_id?,outcome?,source?,limit?:1–200默认50,offset?:0–100000默认0。
- 响应：{results:InspectionResult[],limit,offset,next_offset}；枚举见共享结构。
- 实现：[`platform_api.py:3071`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3071)。

#### H065 读取巡检结果与证据元数据

`GET /api/v1/robots/<robot_id>/inspection/results/<result_id>`

- 权限：Viewer。
- 请求：path result_id。
- 响应：InspectionResult 加 evidence:Evidence[]。
- 实现：[`platform_api.py:3109`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3109)。

#### H066 检索近期巡检运行

`GET /api/v1/robots/<robot_id>/inspection/tasks`

- 权限：Viewer。
- 请求：query q?,status?:running或paused或succeeded或failed或cancelled,since?,until?,limit?:1–50默认20,offset?:0–500默认0。
- 响应：{tasks:InspectionTaskSummary[],limit,offset,next_offset,available_history_runs,history_window_limited:boolean}。
- 实现：[`platform_api.py:3122`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3122)。

#### H067 读取证据元数据

`GET /api/v1/robots/<robot_id>/inspection/evidence/<evidence_id>`

- 权限：Viewer。
- 请求：path evidence_id。
- 响应：{evidence_id,inspection_result_id,media_type,checksum,available:0或1,recorded_at,media_status:"AVAILABLE"或"UNAVAILABLE",media_url:null}。
- 实现：[`platform_api.py:3214`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3214)。

#### H068 读取点位动作计划

`GET /api/v1/robots/<robot_id>/waypoints/<waypoint_id>/action-plan`

- 权限：Viewer。
- 请求：path waypoint_id。
- 响应：{waypoint_id,revision,actions:InspectionAction[],executable:false}；尚未保存404。
- 实现：[`platform_api.py:3226`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3226)。

#### H069 保存点位动作计划

`PUT /api/v1/robots/<robot_id>/waypoints/<waypoint_id>/action-plan`

- 权限：Engineer。
- 请求：If-Match（首次0）；{actions:InspectionAction[]}，最多20项。
- 响应：{waypoint_id,revision,actions,executable:false}；保存不直接执行。
- 实现：[`platform_api.py:3236`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3236)。

#### H070 编译巡检模板或编译后启动

`POST /api/v1/robots/<robot_id>/inspection/tasks`

- 权限：Operator。
- 请求：Idempotency-Key；InspectionTaskInput，见专项说明。
- 响应：仅编译成功201 {status:"compiled",mission_id,task_id:null,schedule_path:"/scheduler"}；启动返回{mission_id,task_id,status,command:CommandResult}；保存未确认返回{mission_id,mission:CommandResult}。
- 实现：[`platform_api.py:3280`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3280)。

#### H071 列出巡检异常告警

`GET /api/v1/robots/<robot_id>/inspection/alerts`

- 权限：Viewer。
- 请求：query map_id?和map_version_id?必须同时提供；limit?:1–200默认100,offset?:0–100000默认0。
- 响应：{alerts:InspectionAlert[],limit,offset,next_offset}。
- 实现：[`platform_api.py:3469`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3469)。

#### H072 读取异常告警和证据

`GET /api/v1/robots/<robot_id>/inspection/alerts/<alert_id>`

- 权限：Viewer。
- 请求：path alert_id。
- 响应：{alert:InspectionAlert,evidence:Evidence[]}。
- 实现：[`platform_api.py:3500`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3500)。

#### H073 推进异常告警处理状态并写备注

`PATCH /api/v1/robots/<robot_id>/inspection/alerts/<alert_id>`

- 权限：Operator。
- 请求：If-Match；{state:AlertState,note?:string最长2000}；状态流转见下文。
- 响应：{alert_id,state,revision}。
- 实现：[`platform_api.py:3517`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py#L3517)。

#### H074 查询认证模式与机器人标识

`GET /api/auth/status`

- 权限：Viewer。
- 请求：无。
- 响应：{mode,robot_mode,robot_id,requestedMode,implemented,warning,remoteAddr,isLocalNetwork}。
- 实现：[`flask_app.py:615`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L615)。

#### H075 代理相机实时视频

`GET /api/camera/stream`

- 权限：Viewer。
- 请求：query topic必填，仅/depth_camera/image_raw或/depth_camera/depth/image_raw；quality?:1–90默认45,width?:1–1280默认480,height?:1–720默认360。
- 响应：MJPEG multipart/x-mixed-replace 流；上游不可用503。
- 实现：[`flask_app.py:636`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L636)。

#### H076 列出旧版积木程序

`GET /api/block-programs`

- 权限：Viewer。
- 请求：无。
- 响应：{programs:[{name,updated_at}]}。
- 实现：[`flask_app.py:672`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L672)。

#### H077 读取旧版积木程序

`GET /api/block-programs/<path:name>`

- 权限：Viewer。
- 请求：path name。
- 响应：BlockProgram。
- 实现：[`flask_app.py:701`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L701)。

#### H078 保存旧版积木程序

`POST /api/block-programs/<path:name>`

- 权限：Operator。
- 请求：{workspace:object,plan?:array}；name为1–64位字母数字开头，允许空格/点/下划线/连字符。
- 响应：201 BlockProgram。
- 实现：[`flask_app.py:710`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L710)。

#### H079 删除旧版积木程序

`DELETE /api/block-programs/<path:name>`

- 权限：Operator。
- 请求：无body。
- 响应：{deleted:name}。
- 实现：[`flask_app.py:737`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L737)。

#### H080 读取旧版命名位置

`GET /api/block-locations`

- 权限：Viewer。
- 请求：无。
- 响应：{locations:{位置名:{x:number,y:number,yaw:number}}}。
- 实现：[`flask_app.py:750`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L750)。

#### H081 保存旧版命名位置

`POST /api/block-locations/<path:name>`

- 权限：Engineer。
- 请求：{x:number,y:number,yaw:number}；名字规则同积木程序。
- 响应：201 {name,location:{x,y,yaw},locations:object}。
- 实现：[`flask_app.py:755`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L755)。

#### H082 删除旧版命名位置

`DELETE /api/block-locations/<path:name>`

- 权限：Engineer。
- 请求：无body。
- 响应：{deleted:name,locations:object}。
- 实现：[`flask_app.py:775`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L775)。

#### H083 读取旧版程序运行历史

`GET /api/block-run-history`

- 权限：Viewer。
- 请求：无。
- 响应：{history:BlockRun[]}，最多100条。
- 实现：[`flask_app.py:791`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L791)。

#### H084 写入旧版程序运行历史

`POST /api/block-run-history`

- 权限：Operator。
- 请求：BlockRunInput，见共享结构。
- 响应：201 {entry:BlockRun,history:BlockRun[]}。
- 实现：[`flask_app.py:796`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L796)。

#### H085 清空旧版程序历史

`DELETE /api/block-run-history`

- 权限：Engineer。
- 请求：无body。
- 响应：{history:[]}。
- 实现：[`flask_app.py:823`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L823)。

#### H086 把文本指令转换为动作计划

`POST /api/voice-plan`

- 权限：Operator。
- 请求：{transcript:string非空,locations?:object}。
- 响应：{plan:array,transcript:string}；仅生成计划。
- 实现：[`flask_app.py:832`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L832)。

#### H087 枚举后端主机串口

`GET /api/devices/serial-ports`

- 权限：Engineer。
- 请求：无。
- 响应：{ports:[{device,description:string或null,manufacturer:string或null,vid:integer或null,pid:integer或null}],supported:boolean}。
- 实现：[`flask_app.py:852`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L852)。

#### H088 列出录制文件

`GET /api/recordings`

- 权限：Viewer。
- 请求：无。
- 响应：{recordings:Recording[]}。
- 实现：[`flask_app.py:906`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L906)。

#### H089 查询当前录制和回放

`GET /api/recordings/status`

- 权限：Viewer。
- 请求：无。
- 响应：{recording:null或{id,name,startedAt,topics},replay:null或{id,startedAt,paused:boolean,rate:number}}。
- 实现：[`flask_app.py:916`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L916)。

#### H090 开始 rosbag 录制

`POST /api/recordings/start`

- 权限：Engineer。
- 请求：{name:string[1,64],topics?:string[]或null,description?:string}；省略topics录制全部；数组不能为空，单个话题需匹配`^/[A-Za-z0-9_/]{1,255}$`；description截断500字符。
- 响应：201 {id,name,startedAt}。
- 实现：[`flask_app.py:944`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L944)。

#### H091 停止当前录制

`POST /api/recordings/stop`

- 权限：Engineer。
- 请求：无body。
- 响应：{stopped:true}；无当前录制409。
- 实现：[`flask_app.py:993`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L993)。

#### H092 删除录制及磁盘文件

`DELETE /api/recordings/<recording_id>`

- 权限：Engineer。
- 请求：无body。
- 响应：{deleted:recording_id}；录制/回放中409。
- 实现：[`flask_app.py:1012`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L1012)。

#### H093 下载录制压缩包

`GET /api/recordings/<recording_id>/download`

- 权限：Engineer。
- 请求：无。
- 响应：application/zip 附件；录制未结束409。
- 实现：[`flask_app.py:1035`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L1035)。

#### H094 开始回放录制

`POST /api/recordings/<recording_id>/replay/start`

- 权限：Engineer。
- 请求：{rate?:number} 默认1，0<rate≤10；录制状态须complete或interrupted。
- 响应：201 {id,startedAt,rate}。
- 实现：[`flask_app.py:1077`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L1077)。

#### H095 停止当前回放

`POST /api/recordings/replay/stop`

- 权限：Engineer。
- 请求：无body。
- 响应：{stopped:true}。
- 实现：[`flask_app.py:1114`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L1114)。

#### H096 暂停当前回放

`POST /api/recordings/replay/pause`

- 权限：Engineer。
- 请求：无body。
- 响应：{paused:true}。
- 实现：[`flask_app.py:1135`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L1135)。

#### H097 继续当前回放

`POST /api/recordings/replay/resume`

- 权限：Engineer。
- 请求：无body。
- 响应：{paused:false}。
- 实现：[`flask_app.py:1147`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py#L1147)。

#### H098 提交地图操作

`POST /api/v1/robots/<robot_id>/map-operations`

- 权限：Engineer。
- 请求：Idempotency-Key；{action,parameters}，支持save/switch/switch_project/create_group/rename/delete/rename_group/delete_group。
- 响应：202或200 Operation；参数、执行前停止要求见[远程管理](remote-management.md#4-地图操作参数)。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:36`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L36)。

#### H099 提交路线操作

`POST /api/v1/robots/<robot_id>/route-operations`

- 权限：Engineer。
- 请求：Idempotency-Key；{action,parameters}；每次包含map_id、map_version_id，支持replace/clear/save/load/rename/delete。
- 响应：202或200 Operation；点位为x/y/yaw/wait_seconds，详见[远程管理](remote-management.md#5-路线操作参数和草稿)。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:45`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L45)。

#### H100 提交软件停止或释放

`POST /api/v1/robots/<robot_id>/software-stop/commands`

- 权限：Operator。
- 请求：Idempotency-Key；{action:request_stop或request_release,reason?:string最长500}。
- 响应：202或200 Operation；等待同ID持久锁存反馈。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:54`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L54)。

#### H101 查询地图/路线/停止操作

`GET /api/v1/robots/<robot_id>/operations/<operation_id>`

- 权限：Viewer。
- 请求：path operation_id。
- 响应：Operation，包含status、phase、message、request、result及关联ID；不存在404。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:64`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L64)。

#### H102 人工核实并关闭未知结果

`POST /api/v1/robots/<robot_id>/operations/<operation_id>/reconcile`

- 权限：Engineer。
- 请求：{note:string[1,1000]}，仅unknown操作。
- 响应：Operation，status=failed、phase=reconciled；不取消或回滚实际调用。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:72`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L72)。

#### H103 订阅持久化操作事件

`GET /api/v1/robots/<robot_id>/operations/events`

- 权限：Viewer。
- 请求：Last-Event-ID?:非负整数。
- 响应：text/event-stream，event=operation，data=完整Operation；与旧事件流游标独立。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:84`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L84)。

#### H104 读取当前路线草稿

`GET /api/v1/robots/<robot_id>/routes/current`

- 权限：Viewer。
- 请求：无。
- 响应：{map_id,map_version_id,group,map,route,waypoints:[{x,y,yaw,wait_seconds}]}；超过5秒无更新503。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:111`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L111)。

#### H105 查询业务遥测能力

`GET /api/v1/robots/<robot_id>/telemetry`

- 权限：Viewer。
- 请求：无。
- 响应：{schema_version:1,websocket_path,encodings,streams:[{name,max_rate_hz,...}]}；实际数据走业务WebSocket。
- 详细合同：[公司远程管理接入](remote-management.md)。
- 实现：[`management_api.py:122`](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/management_api.py#L122)。

## 三、共享数据结构及业务约束

### 3.1 基础类型与坐标

`string` 为字符串，`integer` 为整数，`number` 为有限数值，`boolean` 为 true/false。时间通常是带时区 ISO 8601 / RFC3339 字符串，如 `2026-11-14T08:00:00+08:00`；登录 `expires_at` 为 Unix 秒。可空字段用 `null`，不要替换为0或空字符串。SQLite 直接输出的标志字段可能是0/1，本文逐项指出。

地图坐标通常为 `map` 坐标系，位置单位米、角度单位弧度、速度单位 m/s。命名点位使用 `yaw`；任务模板平面姿态使用四元数 `z=sin(yaw/2), w=cos(yaw/2)`，其中 `pose.z` 是四元数分量，不是高度。ROS 标准 Pose 则分别使用 `position.z` 和 `orientation.z`。

三种地图标识不可互换：

|字段|含义|
|---|---|
|map_id / map_version_id|运行时2D地图身份和版本；当前路线目录常使用12位内容摘要|
|map_key|区域规则使用的24位地图摘要|
|catalog version_id|地图文件清单 SHA256 版本，形如 `sha256:...`；不等同运行时 map_version_id|

### 3.2 CommandResult：异步命令

```json
{
  "command_id": "命令UUID",
  "status": "accepted",
  "request_id": "命令UUID",
  "origin_request_id": "HTTP请求关联ID",
  "task_id": "启动任务时可能返回",
  "schedule_id": "保存排程时可能返回"
}
```

- `status` 为 `pending | accepted | rejected`；拒绝时返回 `error:string`，不保证有 `request_id`。
- 新请求已确认 accepted 通常也返回202；pending 返回202；幂等重放 pending 为202，其余已记录结果为200。
- `accepted` 只说明机器人接收命令。保存模板后先确认 accepted，再发启动；启动后查 `/commands/{command_id}` 获取 task_id，再查 `/tasks/{task_id}` 或订阅实时状态。
- 超时、断连、审计失败不代表未执行；复用原 key 查询和恢复，避免创建重复运行。任务最终成功及导航证据才用于判断到达。

### 3.3 WaypointInput / Waypoint：持久化命名点位

```json
{
  "map_id": "当前地图ID",
  "map_version_id": "当前地图版本",
  "name": "一号巡检点",
  "x": 2.5,
  "y": 1.2,
  "yaw": 0.0,
  "wait_time": 0,
  "action": "none",
  "perception_type": null,
  "point_type": "inspection",
  "source": "operator",
  "valid_from": null,
  "valid_until": null,
  "enabled": true
}
```

|字段|类型/约束|创建时是否必填|
|---|---|---|
|map_id|string，去空白后1–128字符，必须为当前地图|是|
|name|string，去空白后1–100字符，同图唯一|是|
|x / y|有限number|是|
|yaw|number，[-π,π]|是|
|map_version_id|string或null，提供则须匹配当前图；最终服务端写入当前版本|否|
|wait_time|number，0–86400秒，默认0|否|
|action / perception_type|当前仅接受 `none` / null；动作另走 action-plan|否|
|point_type|inspection / charge / shelter，默认inspection|否|
|source|operator / browser_import / system，默认operator|否|
|valid_from / valid_until|带时区时间或null，结束须晚于开始|否|
|enabled|boolean，默认true|否|

响应 `Waypoint` 在以上字段基础上增加 `robot_id,waypoint_id,created_at,updated_at,revision:integer`。PATCH为合并修改；删除前检查已保存模板引用。旧版 `/api/block-locations` 位置库、路线草稿点与此点位库是不同数据源。

### 3.4 Mission / Task：模板与一次执行

```json
{
  "id": "mission-company-001",
  "name": "厂区巡检",
  "map_id": "当前地图ID",
  "map_version_id": "当前地图版本",
  "steps": [
    {"id":"step-1","type":"waypoint","waypointId":"点位ID","waypointName":"一号点","pose":{"x":2.5,"y":1.2,"z":0,"w":1}},
    {"id":"step-2","type":"wait","seconds":5}
  ]
}
```

Mission 必填 `id`（1–100字符）、`name`（1–120字符）、`steps`（最多200项）。地图ID和版本应同时提供；机器人校验允许二者均缺失，但公司集成应绑定已知地图。读回模板增加 `created_at,updated_at`，step 未提供id时由机器人生成。

|step.type|字段|行为/限制|
|---|---|---|
|waypoint|pose:{x,y,z?,w?}，waypointId?、waypoint_id?、waypointName?|z默认0，w默认1；z²+w²与1差值≤0.1；关联巡检优先保留waypoint_id|
|wait|seconds:number，0<值≤86400，waypoint_id?|等待；指定waypoint_id须对应前一个导航点|
|inspection_action|action:capture/detect/broadcast，timeout_ms?，detector_types?，asset_ids?，parameters?，waypoint_id?|依赖在线巡检执行器；detect必须有detector_types；建议由巡检编译API生成|
|home / dock / undock|无额外模板必填字段|校验器识别这些类型；是否可执行取决于机器人端配置和处理器，不等于已具备自动回充能力|

Task 是一次执行，主要字段如下；`GET /tasks` 为机器人近期窗口，非完整历史数据库分页查询。

|字段|类型/含义|
|---|---|
|task_id / mission_id / mission_name|string，运行ID、模板ID和名称|
|steps|Step[]，本次模板快照|
|map_id / map_version_id|string或null，运行绑定地图|
|status|string，当前run转换为running、paused、succeeded、failed、cancelled；history可保留数据库大写RUNNING/PAUSED/SUCCEEDED/FAILED/CANCELLED，客户端应统一大小写|
|step_index / attempt / arrival_step_index|integer，当前步骤索引、尝试次数、已到达步骤索引|
|remaining_seconds|number，剩余等待时长|
|reason|string，暂停/失败/保持等说明|
|hold_active|SQLite整数0/1，运行保持标记|
|started_at / updated_at / ended_at|时间，ended_at可null|
|origin_request_id|string或null，原始请求关联|
|events|事件数组，含timestamp/status/step_index/reason等；由MissionManager附加|
|navigation_evidence|证据数组，含task_id、step_index、attempt、map_id、map_version_id、target、source、verified等|

不要单看 `navigation.state=ARRIVED` 判断某个任务完成；它不是按任务ID隔离的业务终态。应核对 Task 的终态及对应导航证据。

### 3.5 ScheduleInput / Schedule / ScheduleRun

```json
{
  "schedule": {
    "name": "工作日早巡",
    "mission_id": "mission-company-001",
    "recurrence": "weekly",
    "timezone": "Asia/Shanghai",
    "local_time": "08:30",
    "weekdays": [0,1,2,3,4],
    "enabled": true
  }
}
```

创建时上述 `schedule` 包装必需；PATCH请求直接发送要更新的字段，不带外层schedule。`name` 1–120字符，mission_id须为已保存且非空的模板。recurrence为once/daily/weekly；timezone为IANA时区；local_time为HH:MM；once需 `start_date:YYYY-MM-DD`，weekly需非空weekdays，0表示周一、6表示周日。enabled默认true。可提供schedule_id，省略由机器人生成。启用的排程必须存在未来触发时间。

Schedule读回包含上述字段，以及 `robot_id,schedule_id,next_run_at,last_run_at,last_status,misfire_policy,overlap_policy,created_by,created_at,updated_at,revision`，其中时间/上次状态可null，两个policy当前为skip。错过触发或任务重叠按机器人策略跳过，不承诺补跑。

ScheduleRun：`{robot_id,schedule_id,scheduled_for,status,attempt:integer,task_id:string或null,reason,created_at,updated_at}`。

### 3.6 RobotStatus / Health / BatteryState

RobotStatus 的顶层结构：

```text
robot_id:string, observed_at:time, online:boolean
robot_connection:Heartbeat字段 + online:boolean, stale:boolean, status:"online"|"stale"
pose:{x?,y?,yaw?,frame_id?,stale:boolean}
localization:{pose:Pose|null,online:boolean,stale:boolean,quality:"unknown",observed_at:time|null}
odometry:{stale:boolean}
current_map:{map_id?,map_version_id?,group?,map?,stale:boolean,observed_at:time|null}
map_bundle:地图绑定原始字段 + stale:boolean, ready:boolean
software_stop:SoftwareStopState字段 + available:boolean,stale:boolean
area_control:区域控制原始字段 + available:boolean,stale:boolean
autonomy_ready:boolean, readiness_blockers:string[]
battery:BatteryState字段 + percent:number|null,available:boolean,source:string,stale:boolean
navigation:{state?,detail?,stale:boolean}
task:Task|null, task_stale:boolean
inspection_provider:InspectionCapabilities
event_sync:object|null
fault_counts:{active:integer}, alert_counts:{active:integer}
```

`online`只依据定位或里程计活跃度，不能替代robot_connection或autonomy_ready。Pose缺失时对象可能仅含stale，不保证x/y存在。navigation.state取WAITING_FOR_GOAL / PLANNING / MOVING / ARRIVED / FAILED / UNKNOWN。

自主运行会检查 MissionManager、当前地图身份、2D/3D地图包一致性、定位、软件停止持久确认、电池可用且非低电量且非充电、区域控制、严重诊断及事件outbox容量。公司界面可显示 `readiness_blockers` 原始说明。字段由ROS节点透传时可扩展，不能把示例当作始终有值。

BatteryState：

```text
percent:number|null, source:string, simulated:boolean, available:boolean
observed_at:time, stale:boolean, charging:boolean|null
low_battery_threshold:number, threshold_config_version:integer|null
low_battery:boolean|null, voltage_v:number|null, current_a:number|null
charging_state:string, return_to_charge_state:string, fault:string, reason:string
```

实际串口源可能只提供电量，电压、电流、充电状态为null；不要在公司前端补造测量值。仿真电池情景仅在 `ROBOT_MODE=simulation` 且 `BATTERY_SOURCE=sim` 可用，scenario枚举：normal_discharge、low_battery、simulated_charging、full、communication_lost、charging_fault、reset。

Health 顶层：`robot_id,observed_at,localization_online,odometry_online,mission_manager_online,map_identity,map_identity_online,software_stop_state,software_stop_online,robot_connection,autonomy_ready,readiness_blockers,navigation_online,battery_available,battery_state,storage,storage_error,diagnostics`。在线标志为boolean，storage_error为string或null；诊断项 `{name:string,level:integer,message:string}`。

storage项：`{label,path,total_bytes,available_bytes,used_bytes,used_percent,level,warning_percent,critical_percent}`，字节为integer、百分比为number，level为ok/warning/critical。接口返回后端文件系统路径。

### 3.7 地图元数据、文件版本与区域规则

SavedMap：`{width:integer,height:integer,resolution:number,origin:[x,y,yaw],map_key:string,map_id:string}`。栅格坐标转换需同时考虑分辨率、原点和平面旋转。

MapMetadataPatch允许：`{campus?,building?,floor?,label?,description?}`，前四项为最多100字符的string，description最多1000字符，去首尾空白。有floor必须有building，有building必须有campus。MapMetadata响应增加 `robot_id,group_name,map_name,revision,actor,created_at,updated_at`；初始未保存revision为0、actor和时间为null。

MapVersion：`{robot_id,group_name,map_name,version_id,checksum,manifest:[{path:string,size:integer,sha256:string}],metadata:object,actor,created_at}`。该接口记录清单和元数据，**不提供地图文件打包上传、整包下载或历史文件恢复 API**。

离线规则请求例子：

```json
{
  "map_key":"离线地图返回的map_key",
  "expected_version":0,
  "action":"upsert",
  "rule":{"id":"zone-1","name":"禁行区","type":"keepout","enabled":true,"cx":1,"cy":2,"w":3,"h":4}
}
```

RuleAction为upsert/set_enabled/delete。后两者rule分别为 `{id,enabled:boolean}` / `{id}`。Rule公共字段：id（1–80字符）、name?（≤100）、type、enabled?（默认true）。

|type|几何/附加字段|
|---|---|
|keepout|cx,cy,w,h；矩形中心和宽高，w/h 0.01–1000米|
|speed|同矩形，另需limit_mps 0.01–5|
|closure|同矩形，另需duration_seconds 1–86400 或未来的expires_at带时区时间|
|wall|x1,y1,x2,y2,width；长度至少0.01米、宽度0.01–5米|

规则保存成功不代表导航模块已应用。当前运行地图规则可用ROS state/control核对navigation_applied、hold和ready。

### 3.8 巡检资产、动作、结果、证据与告警

Asset列表项：`{robot_id,asset_id,map_id,map_version_id,name,metadata_json:string,metadata:object,created_at,updated_at,revision,waypoint_ids:string[]}`。metadata_json是当前实现保留的数据库原始字段，公司前端使用解析后的metadata。没有独立GET资产详情或DELETE资产API，停用通过PATCH active=false。

InspectionAction：

```json
{"kind":"detect","timeout_ms":15000,"detector_types":["由capabilities确认的检测器ID"],"asset_ids":[],"parameters":{},"required":true,"retries":0}
```

kind为wait/capture/detect/broadcast；timeout_ms必填integer、100–120000；detect需要非空detector_types，单个字符串1–64字符；asset_ids最多100个，parameters为JSON对象且序列化长度≤4096。required/retries可存储，但当前巡检编译只支持required=true、retries=0，省略时按这两个默认值处理。GET/PUT返回executable=false表示计划不直接执行；需编译为任务后由执行器执行。

InspectionCapabilities为执行器的能力对象，至少关注 `online:boolean,stale:boolean,actions:array`，以及 `source_mode`、provider身份等透传字段。actions项关注 `{kind,supported:boolean,detectors?:string[]}`；不要在前端硬编码检测器名称。

InspectionTaskInput：

```json
{
  "name":"指定巡检",
  "points":[{"waypoint_id":"点位ID","execute_actions":true}],
  "compile_only":true
}
```

- 也可使用 `waypoint_ids:string[]` 代替points，二者不能同时出现。waypoint_ids要求1–50个唯一ID；points为1–50个有序对象，每个对象必须且仅含waypoint_id和execute_actions，可按顺序重复访问同一点。
- name默认“指定巡检”，去空白后1–120字符；compile_only默认false。可选mission_id只能以 `inspection-` 开头、≤100字符，且仅compile_only=true时可替换已有巡检模板。正在运行或已有排程的模板不能替换。
- 点位必须启用且属于当前地图版本；执行动作的点位必须有非空已保存action-plan。动作未指定asset_ids时采用点位关联资产，资产须启用且地图版本一致。
- compile_only=true只编译保存，不要求巡检执行器在线，但仍要求MissionManager和地图身份可用。false还要求自主运行就绪及执行器在线、能力和运行模式匹配。编译后总步骤≤200。
- waypoint_ids形式至少要有一个真实provider action；仅导航或等待需求可用points并设置execute_actions=false，或普通Mission接口。

InspectionTaskSummary：`{task_id,mission_id,mission_name,status,step_index,steps_total,started_at,updated_at,ended_at,reason,events}`。巡检任务列表来自近期运行窗口，history_window_limited=true时提示历史不完整，不应作为长期报表全量来源。

InspectionResult：`{robot_id,inspection_result_id,asset_id,mission_id,task_id,waypoint_id,outcome,source,occurred_at,details_json:string,details:object}`。关联ID可null；outcome为NORMAL/ABNORMAL/INCONCLUSIVE/NOT_APPLICABLE，source为fixture/simulation/hardware。details为执行器业务结果，可能含多资产、位置、类别、检测内容和证据引用；按具体provider能力解释，不假定所有检测器相同结构。

Evidence：`{evidence_id,media_type,checksum,available:0或1,recorded_at}`。单独证据查询额外返回inspection_result_id、media_status和media_url。目前 **media_url始终null，没有证据媒体下载接口**；available=1也不代表可通过此服务获取文件。

InspectionAlert主要字段：`robot_id,alert_id,inspection_result_id,category,severity,state,note,first_seen,last_seen,occurrence_count,revision,updated_by,fingerprint,episode,map_id,map_version_id,waypoint_id`。若结果包含经过验证的map坐标，还返回 `position:{frame_id,x,y,yaw?,observed_at?}`。无position时不可在地图上伪造告警位置。

状态流转：OPEN → ACKNOWLEDGED → IN_REVIEW → RESOLVED → CLOSED；还允许ACKNOWLEDGED直接RESOLVED，以及RESOLVED退回IN_REVIEW。CLOSED不可再修改流转。非法跳转409、旧revision412。告警按对象和类别聚合，occurrence_count反映重复发生次数。

### 3.9 事件、故障、配置、日志与旧版数据

RobotEvent（事件历史项）包含 `cursor:integer,ingested_at:time`，以及原始事件 `schema_version,event_id,robot_id,source,source_seq,type,severity,task_id?,request_id?,occurred_at,payload:object`。payload依事件type变化。cursor用于before分页，event_id为事件自身ID，两者不可混用。

Fault：`{fault_id,robot_id,fault_code,fault_source,description,severity,first_seen,last_seen,resolved_at,acknowledged_by,acknowledged_at,cleared_at}`。severity为WARNING/ERROR；确认、恢复、清理时间和人员可null。确认不等于修复，clear只清理已恢复故障。

ConfigVersion：`{version:integer,config:{low_battery_threshold:integer},active:0或1,actor:string,created_at:time}`。`GET /config/versions`只返回 `{version,active,actor,created_at}` 摘要，最多100条，不含config。runtime_delivery=published只代表已发布ROS配置，不是设备应用确认。

LogFile：`{log_id,name,size:integer,modified_at,module,display_name,download_name}`。时间筛选基于文件修改时间；检索仅daily目录，最多扫描2000个文件，truncated=true表示结果可能不全。task_id/fault_code通过日志正文字符串查找。log_id须从列表获取，不能直接传本地路径。

Recording：`{id,name,description,topics:string[]或null,status,startedAt,endedAt,sizeBytes:integer}`，status为recording/complete/interrupted，endedAt可null。名字允许字母数字、空格、点、下划线、连字符且以字母数字开头。回放向ROS发布历史消息，不是独立的查询数据接口。

BlockProgram：`{name,saved_at,workspace:object,plan:array}`，workspace是Blockly原始工作区；服务只校验它为对象，不定义内部Blockly schema。读取兼容旧文件，字段可能缺失。保存plan只保证是数组，不做完整动作参数校验。

BlockRunInput必填status为success/failed/stopped，可选 `program_name,started_at,duration_ms,steps_total,steps_completed,error_message`。服务端转成字符串/整数，program_name默认Untitled Program，数字默认0，started_at和error_message默认空字符串。BlockRun增加finished_at；这是上报记录，不是机器人权威任务结果。

voice-plan返回的plan元素带type，允许navigate、navigate_named、wait、set_speed、drive_for、rotate_for、stop_movement、wait_nav_complete、repeat、battery_below、log、set_mode、dock、undock、stop。repeat/battery_below可嵌套actions。该旧版接口只过滤动作类型，未提供统一严格参数schema，不能直接作为新任务执行合同；新集成使用Mission和巡检编译接口。

## 四、实时推送与 ROS WebSocket

### 4.1 SSE 事件流

请求 `GET R/events`，携带Cookie，断线续接时携带 `Last-Event-ID`。响应为 `text/event-stream`、`Cache-Control:no-store`、`X-Accel-Buffering:no`。

```text
id: 123
event: robot_state
data: {"robot_id":"robot-001","pose":null,"pose_stale":true}

```

上例仅展示报文字段。一个消息以空行结束；data为JSON字符串。服务每2秒检查一次，单连接最多150轮，客户端需自动重连；会话失效时断流。状态未变化可能只发送 `: keepalive` 注释。

|event 名称|data格式|
|---|---|
|robot_state|{robot_id,observed_at,pose,pose_stale,current_map,map_stale,software_stop,software_stop_stale,autonomy_ready,readiness_blockers,task,task_stale,navigation,navigation_stale,battery,battery_stale,active_alerts,active_faults:Fault[]}|
|robot_event|完整RobotEvent原始事件对象（不含历史查询额外cursor）|
|fault_raised / fault_updated / fault_resolved / fault_acknowledged / fault_cleared|{fault:Fault}|
|map_metadata_updated|{group,map,revision,actor,metadata:MapMetadataPatch}|
|map_checksum_version_recorded|地图版本记录事件，含group/map/version_id/checksum|
|inspection_alert_updated|{alert_id,from_state,state,note,actor}|

初次Last-Event-ID=0时只从最近一条持久事件附近开始，不自动回放所有历史。SSE游标来自platform_events，`/events/history`的cursor来自robot_events，二者不是同一编号系统。过期事件可能被保留策略清除；重连后重新GET状态并按需查询历史，不能把SSE当无限保留消息队列。

### 4.2 rosbridge 连接和消息封装

open开发模式常用 `ws://127.0.0.1:9090`。local模式使用 `wss://部署主机/rosbridge` 同源反向代理到角色网关（默认127.0.0.1:9091），网关再连接内部9090。local网关校验Cookie和Origin，约30秒检查会话；4401表示会话无效、4403表示Origin拒绝、4400表示无效JSON，1011表示上游不可用。

ROS2原始类型写法如`std_msgs/msg/String`，现有ROSLIB/rosbridge客户端通常使用`std_msgs/String`。下面按当前前端写法列出。

```json
{"op":"subscribe","id":"map-sub-1","topic":"/ui/map","type":"nav_msgs/OccupancyGrid","throttle_rate":500}
```

服务端推送：

```json
{"op":"publish","topic":"/ui/map","msg":{"header":{"frame_id":"map","stamp":{"sec":0,"nanosec":0}},"info":{},"data":[]}}
```

发布String业务消息时，`msg.data`是**再次JSON序列化的字符串**，不是对象：

```json
{"op":"publish","topic":"/safety/software_stop/request","msg":{"data":"{\"action\":\"request_stop\",\"request_id\":\"company-stop-001\"}"}}
```

读请求示例：`{"op":"publish","topic":"/nav_data_req","msg":{}}`（std_msgs/Empty）。服务调用：`{"op":"call_service","id":"get-state-1","service":"/map_server/get_state","args":{}}`，响应为service_response并携带id、result和values。取消订阅使用op=unsubscribe。

### 4.3 local网关权限白名单

|操作/资源|最低角色|说明|
|---|---|---|
|subscribe / unsubscribe / ping|Viewer|订阅不保证话题发布者存在|
|发布 /nav_data_req、/ackermann/routes/request、/WP_req|Viewer|只读请求触发|
|/mission/command|Viewer|仅允许JSON内command=query；模板写入、启动等走REST|
|/safety/software_stop/request|Viewer或Operator|get_state为Viewer；request_stop/request_release为Operator|
|/stop|Operator|std_msgs/Bool，旧版停止/释放入口|
|/ui_operation|Engineer|地图和路线文件操作|
|/ackermann/routes/plan_request、/ackermann/routes/operation、/area_rules/command|Engineer|白名单允许；仍须存在接收节点|
|rosapi只读服务、以/get_state或/get_parameters结尾服务|Viewer|图谱查询、生命周期和参数读取|
|以/change_state或/set_parameters结尾服务|Engineer|生命周期/参数写入|
|/navigate_to_pose/_action/cancel_goal|Operator|底层Action取消；业务任务取消优先走REST|
|/cmd_vel、/goal_pose、/initialpose、/new_way_point等未登记写入|禁止|即使Admin也不会由该网关放行|

拒绝响应：`{"op":"status","level":"error","id":"原消息id或null","msg":"ROS operation denied by platform policy"}`。可advertise不代表任意publish均允许。`/ackermann/routes/operation`在网关名单中，但当前RouteStore订阅的是/ui_operation，不能据名单认定前者已实现业务处理。

### 4.4 软件停止

请求String内层：`{action:"get_state"|"request_stop"|"request_release",request_id:string,source?:string,reason?:string}`。local网关会把source改写为`web:用户名`。

响应订阅 `/safety/software_stop/state`（std_msgs/String），内层SoftwareStopState：`{active:boolean,source:string,reason:string,request_id:string,observed_at:time,result:"confirmed"|"rejected"|"degraded",durable:boolean,physical_estop:{available:boolean,active:boolean或null}}`。额外字段允许扩展。

旧前端当前发布`/stop` Bool：`{data:true}`请求停止、`{data:false}`请求释放，并监听上述state。新集成可用带request_id的结构化入口关联确认。状态超时应显示未知；释放停止与恢复已暂停任务是两步，恢复另调task commands resume。软件停止反馈不是物理急停状态，也不单独证明车已静止。

### 4.5 地图与路线操作消息

发布 `/ui_operation`（std_msgs/String），data格式为 **操作名 + `/` + JSON字符串**，例如：

```json
{"data":"save_map/{\"group\":\"CampusA\",\"map\":\"Floor1\"}"}
```

|操作名|JSON参数|作用|
|---|---|---|
|save_map|{group,map}|保存当前LIO-SAM点云并转换为2D地图；不会启动建图|
|change_map|{group,map}|切换保存的2D地图|
|change_project_map|{map}|加载项目maps目录的map.yaml|
|create_group|{group}|创建地图组|
|rename_map|{group,map_old,map_new}|重命名地图|
|delete_map|{group,map}|删除地图及相关资源|
|delete_group|{group}|删除组，具体非空限制由实现检查|
|rename_group|{group_old,group_new}|重命名地图组|
|clear_route|{}|清空当前路线草稿|
|replace_route|{waypoints:number[][]}|用10列点数组替换草稿，RouteStore实现|
|save_route|{group,map,route}|保存当前地图的草稿为路线|
|edit_route / change_route|{group?,map?,route}|读回并选中路线；RouteStore以当前地图目录为准|
|rename_route|{group?,map?,route_old,route_new}|重命名当前地图路线|
|delete_route|{group?,map?,route}|删除当前地图路线|

反馈为 `/ui_message` 的String纯文本、地图/路线目录刷新、`/WayPoints_topic`，此旧协议没有统一结构化请求ID/确认对象。folders_handler内部按`/`拆分命令，名称和参数值不应含`/`。默认map_management_only等启动参数决定旧处理器是否接管路线；当前路线主要由RouteStore处理。

保存地图依赖运行中的`/lio_sam/save_map`和已构建pcd2gridmap。切图只切换2D map_server，**不热切换LIORF 3D地图**；之后须检查map_bundle和autonomy_ready。新名字必须避免覆盖已有地图。

目录读取：

|请求|响应|数据格式|
|---|---|---|
|/nav_data_req，Empty {}|/nav_data_resp，String JSON|{catalog_source:"maps",structure:[{组名:[{地图名:["路线.csv"]}]}],project_maps:[{name,loadable,has_point_cloud}],active_files:{group,map,route,project_map}}|
|/ackermann/routes/request，Empty {}|/ackermann/routes/catalog，String JSON|{structure:[{组名:[{地图名:["路线.csv"]}]}],active_files:{group,map,map_id,map_version_id,route}}|
|/WP_req，Empty {}|/WayPoints_topic|robotpilot_ui_msgs/ArrayPoseStampedWithCovariance：{poses:PoseWithCovarianceStamped[]}；该请求由旧folders_handler处理，RouteStore还会在路线编辑时主动推送|

没有选中资源时旧协议可能使用字符串`"Null"`，与REST的JSON null不同。RouteStore约5秒主动发布目录。

10列路线点数组：`[position.x,position.y,position.z,orientation.x,orientation.y,orientation.z,orientation.w,metadata0,wait_hours,wait_minutes]`。通过 `/new_way_point` 的PoseWithCovarianceStamped接收时，后三列来自covariance[0..2]，属于旧协议复用，不能按真实协方差解释。RouteStore支持接收该点位话题，但local网关不放行该话题写入；local可用Engineer的replace_route批量编辑。

路线规划预览：发布 `/ackermann/routes/plan_request` String，内层 `{id:string,start:Pose,goal:Pose}`；Pose为`{position:{x,y,z?},orientation:{x?,y?,z?,w?}}`，固定map坐标。订阅 `/ackermann/routes/plan_response` String，内层成功 `{id,poses:[{pose:Pose}]}`，失败 `{id,error:string}`。调用底层`/compute_path_to_pose`，planner_id为GridBased，仅规划预览，不驱动车辆。

### 4.6 在线区域规则

发布 `/area_rules/command` String，内层 `{request_id?,map_key,map_id?,map_version_id?,expected_version,action,rule}`，Rule和action同离线REST。相同request_id只允许同一原始命令内容；请求前须确认当前2D/3D图包身份有效。

订阅：

- `/area_rules/ack` String：成功 `{request_id,ok:true,stored_version,mask_generation,navigation_applied:false}`；失败含ok:false和error。保存确认不等于导航生效。
- `/area_rules/state` String：`{ready,map_key,map_id,map_version_id,grid_map_id,bundle_id,rules_version,mask_generation,mask_stamp,navigation_applied,navigation_hold,navigation_hold_reason,observed_at,version,rules}`。
- `/area_rules/control` String：运行控制状态，至少关注ready、stop、限速及原因；服务状态会透传到REST的area_control，字段以实际节点版本为准。

### 4.7 实时 ROS 数据清单及标准消息结构

以下是前端配置、订阅和RobotPilot桥接节点涉及的主要ROS边界；部分为外部机器人栈提供，仅有配置不代表当前运行图存在该话题。名称可随部署调整，先用rosapi核对类型。读权限一般为Viewer，写权限仍遵循4.3节。

|话题/服务|类型|用途/当前边界|
|---|---|---|
|/ui/map、/global_costmap/costmap、/local_costmap/costmap|nav_msgs/OccupancyGrid|2D显示与代价地图，/ui/map由中继提供|
|/scan|sensor_msgs/LaserScan|激光扫描|
|/plan|nav_msgs/Path|路径显示|
|/tf、/tf_static、/ui/tf_static|tf2_msgs/TFMessage|坐标变换，ui静态变换中继用于浏览器|
|/liorf_localization/mapping/odometry|nav_msgs/Odometry|定位姿态，是REST pose数据源|
|/odometry/filtered、/odom|nav_msgs/Odometry|车体里程计/速度，具体前端视图取不同来源|
|/joint_states|sensor_msgs/JointState|关节遥测配置|
|/navigation/state|nav_status/NavigationStatus|导航state整数和detail，REST转换为字符串状态|
|/ui/navigate_to_pose/status、/ui/dock_robot/status、/ui/undock_robot/status|action_msgs/GoalStatusArray|Action状态中继；是否有数据依赖底层Action|
|/navigate_to_pose/_action/feedback|nav2_msgs/NavigateToPose_FeedbackMessage|底层反馈配置；需运行栈支持|
|/navigate_to_pose/_action/cancel_goal|action_msgs/srv/CancelGoal|请求{goal_info:{goal_id:{uuid:16字节整数数组},stamp:{sec,nanosec}}}；响应{return_code,goals_canceling}|
|/mission/state、/mission/ack、/mission/command|std_msgs/String|任务状态、命令确认与query；写业务走REST|
|/battery/state|std_msgs/String|BatteryState JSON|
|/battery_status|std_msgs/Float32|旧版电量百分比 {data:number}|
|/safety/software_stop/request、/safety/software_stop/state|std_msgs/String|软件停止结构化请求/反馈|
|/stop|std_msgs/Bool|旧版停止/释放，{data:boolean}|
|/diagnostics|diagnostic_msgs/DiagnosticArray|健康诊断|
|/rosout|rcl_interfaces/Log|实时ROS日志；{stamp,level,name,msg,file,function,line}|
|/localization/map_bundle|std_msgs/String|2D/3D地图一致性 JSON，用于REST readiness|
|/robot/heartbeat|std_msgs/String|机器人心跳 JSON，用于robot_connection|
|/robot/events/outbox、/robot/events/ack|std_msgs/String|内部事件同步；batch含schema_version、robot_id、events；ack含schema_version、robot_id、through_seq；公司前端使用REST/SSE|
|/battery/sim_scenario、/battery/platform_config|std_msgs/String|内部仿真/配置下发，使用REST触发，非local网关公开写入口|
|/area_rules/state、/area_rules/ack、/area_rules/control、/area_rules/command|std_msgs/String|区域规则与控制，见4.6|
|/ackermann/routes/*、/nav_data_req、/nav_data_resp、/ui_operation、/ui_message、/WP_req、/WayPoints_topic|见4.5|地图/路线编辑协议|
|/cmd_vel|geometry_msgs/Twist|遥控配置；local网关禁写|
|/goal_pose|geometry_msgs/PoseStamped|旧导航目标配置；local网关禁写，robotContract导航入口尚未配置|
|/initialpose、/new_way_point|geometry_msgs/PoseWithCovarianceStamped|旧定位/路线点配置；local网关禁写|
|/may_set_point、/sensors、/charge_station_connected、/dock_trigger_status、/dock_trigger、/undock_robot|旧前端常量/组件约定|没有统一RobotPilot REST合同；需核实外部发布者/接收者，不能据名称认定可用|
|/map_server/get_state、/planner_server/get_state|lifecycle_msgs/srv/GetState|请求{}，响应{current_state:{id,label}}|
|上述节点/change_state|lifecycle_msgs/srv/ChangeState|请求{transition:{id:integer,label?:string}}，响应{success:boolean}|
|节点/get_parameters、/set_parameters|rcl_interfaces服务|标准ROS参数服务；Engineer写入，业务参数支持仍取决于节点|

点云视图使用可选 `sensor_msgs/PointCloud2` 话题，名称由视图配置选择；设备状态视图使用人工登记的statusTopic与statusMessageType（默认std_msgs/String）。这些动态名称没有固定REST路由，不能列成固定端点。

常用标准消息的JSON结构：

```text
Stamp = {sec:integer,nanosec:integer}
Header = {stamp:Stamp,frame_id:string}
Vector3 = {x:number,y:number,z:number}
Quaternion = {x:number,y:number,z:number,w:number}
Pose = {position:Vector3,orientation:Quaternion}
PoseStamped = {header:Header,pose:Pose}
Twist = {linear:Vector3,angular:Vector3}
PoseWithCovarianceStamped = {header:Header,pose:{pose:Pose,covariance:number[36]}}
Odometry = {header:Header,child_frame_id:string,pose:{pose:Pose,covariance:number[36]},twist:{twist:Twist,covariance:number[36]}}
OccupancyGrid = {header:Header,info:{map_load_time:Stamp,resolution:number,width:integer,height:integer,origin:Pose},data:integer[]}
Path = {header:Header,poses:PoseStamped[]}
LaserScan = {header:Header,angle_min,angle_max,angle_increment,time_increment,scan_time,range_min,range_max,ranges:number[],intensities:number[]}
TFMessage = {transforms:[{header:Header,child_frame_id:string,transform:{translation:Vector3,rotation:Quaternion}}]}
JointState = {header:Header,name:string[],position:number[],velocity:number[],effort:number[]}
GoalStatusArray = {status_list:[{goal_info:{goal_id:{uuid:integer[16]},stamp:Stamp},status:integer}]}
DiagnosticArray = {header:Header,status:[{level:integer,name,message,hardware_id,values:[{key,value}]}]}
PointCloud2 = {header:Header,height,width,fields:[{name,offset,datatype,count}],is_bigendian,point_step,row_step,data,is_dense}
```

OccupancyGrid.data长度width×height，按行排列，-1未知、0空闲、100占据；不是PNG像素数组。PointCloud2.data为二进制载荷在rosbridge协商下的数组/编码表示，应按fields、datatype、步长、大小端解码，不能直接按XYZ数组读取。

rosapi可读服务清单：`/rosapi/topics,/rosapi/topic_type,/rosapi/services,/rosapi/service_type,/rosapi/nodes,/rosapi/publishers,/rosapi/subscribers,/rosapi/message_details,/rosapi/service_request_details,/rosapi/get_time,/rosapi/get_param,/rosapi/get_param_names`。例如topics请求{}返回{topics:string[],types:string[]}；topic_type请求{topic:string}返回{type:string}；services请求{}返回{services:string[]}；nodes请求{}返回{nodes:string[]}。复杂消息和参数类型以运行中的rosapi introspection为准。

## 五、可选 Agent 网关与 MCP 接口

### 5.1 Agent HTTP / WebSocket

这部分为本地开发助手能力，**不与Flask local登录共享认证合同**。网关仅监听127.0.0.1，默认8769；WebSocket需Origin在白名单内，默认localhost:3000与127.0.0.1:3000。

`GET /agent-api/health` → `200 application/json`：`{"status":"ok","mode":"local-development"}`。其余HTTP路径404。

连接 `ws://127.0.0.1:8769/agent-api/ws`（部署可由开发代理转发）。发送文本JSON；单条最大32768字节；request_id须1–80位字母数字、下划线或连字符，禁止__proto__/constructor/prototype。它与Flask X-Request-ID的校验规则不同。最多32连接、单连接最多32个待处理消息；默认最多16会话，每会话最多500个不同prompt请求。

每条客户端消息都必须带 `type,request_id`：

|type|其余请求字段|响应|
|---|---|---|
|session.create|无|session.snapshot，并额外返回request_id和resume_token|
|session.resume|session_id:string,resume_token:string|session.snapshot，并带request_id|
|session.sync|session_id|session.snapshot状态快照|
|session.delete|session_id,resume_token|session.deleted，含request_id、session_id；删除会话历史|
|chat.prompt|session_id,text:string|request.ack，含request_id、session_id、run_id；另有流式事件|
|chat.abort|session_id|request.ack，含request_id、session_id；失败request.error|

除delete/create/resume外必须先在当前连接绑定会话，消息session_id须匹配；一条连接不能同时绑定多个会话。prompt的text去空白后非空、原长度≤12000，不能以`/`命令开头。相同request_id与相同文本复用已有run_id，不同文本报错；会话忙时不能发另一个新prompt。

快照：

```json
{"type":"session.snapshot","session_id":"会话UUID","seq":0,"status":"idle","run_id":null,"items":[]}
```

status可为idle/running/interrupted/error；run_id为string或null；items是用户、助手和工具的对话项。resume_token仅在创建时返回，恢复和删除时需要保存并携带；不应当作Flask Cookie。

流式事件共同字段 `type,session_id,run_id,seq:integer`，附加字段如下：

|type|附加字段|
|---|---|
|chat.accepted|request_id,text|
|agent.message_start|message_id|
|agent.text_delta|message_id,delta:string|
|agent.message_end|item:{id,role:"assistant",text,status}|
|agent.tool_start / agent.tool_end|item:{id,role:"tool",name,status,text?}；text最多8000字符或Result withheld|
|agent.error|message:string|
|agent.settled|无；本轮结束|
|session.deleted|session_id；删除广播不保证含seq/run_id|

items.status可为running/done/error/aborted/interrupted。通用错误 `{"type":"request.error","request_id":"有效时回传","message":"错误原因"}`；request_id无效时该字段可省略。seq用于前端判重和发现缺口，断线后resume/sync拿完整快照；网关每30秒ping，慢客户端可能1013断开。

实现：[server.mjs](../agent-gateway/src/server.mjs)、[session-manager.mjs](../agent-gateway/src/session-manager.mjs)。

### 5.2 Alpha MCP 业务工具

入口：[alpha-mcp/alpha_mcp/server.py](../alpha-mcp/alpha_mcp/server.py)，FastMCP stdio。以下是工具名和JSON arguments，不是可以直接fetch的URL。

|工具|作用|arguments|主要返回|
|---|---|---|---|
|get_robot_status|查询机器人状态|{}|RobotStatus|
|list_navigation_locations|列出当前图已启用命名点位|{}|{map_id,map_version_id,locations:[{waypoint_id,name,x,y,yaw,revision}]}；地图未知时{locations:[],status:"unknown",reason}|
|navigate_to_location|去已存在命名点|{location:string,idempotency_key:string}|操作记录：operation_id/status/completed/verified/type等，可能增加mission_id,target,task_id,command_id,message|
|get_task_status|查询运行与到达证据|{task_id?:string,operation_id?:string,wait_seconds?:number}；两种ID至少一个，wait_seconds默认0、0–15|{task_id?,mission_id?,status,completed:boolean,verified:boolean,reason?,events?,evidence?,message?}及操作记录字段|
|request_software_stop|请求软件停止并等待关联反馈|{idempotency_key:string}|操作记录加{status:"confirmed"或"unknown",software_stop?,request_id,stationary_verified:false,message}|
|cancel_navigation|取消指定任务|{task_id:string,idempotency_key:string}|操作记录加task_id、command_id?、status、message|

幂等key须8–128位字母数字、点、下划线、冒号或连字符。操作记录初始含operation_id（即idempotency_key）、status:"unknown"、completed:false、verified:false、type、message；后续查询按可用状态补齐。idempotency_key作为业务操作身份，须稳定复用，不同内容不得复用。

当前适配器只允许回环HTTP平台地址；运动工具要求后端open模式、simulation模式且 `ALPHA_ALLOW_MOTION=simulation`，硬件运动未启用，也未实现local登录会话适配。不能把这套开发网关直接当成公司生产控制接口。completed仅在任务成功且导航证据校验通过时为true。

此外 `alpha_mcp/readonly_bridge.py` 是供检查进程使用的只读rosbridge过滤器：允许部分rosapi图谱查询、导航/软件停止/电池/诊断等订阅和ping；不提供机器人业务写入口。`alpha_mcp/ros_inspect.py`为检查辅助脚本，不是新增REST路由。

## 六、公司对接时的现状边界与调用顺序

### 6.1 当前能力边界

|前端功能/预期|当前实际实现|
|---|---|
|手工设备新增、删除|浏览器localStorage，只有串口检测API，没有设备CRUD API|
|遥控速度上限、通知偏好|浏览器localStorage；平台配置只支持low_battery_threshold|
|地图保存/切换/路线草稿编辑|已增加map-operations/route-operations REST与操作SSE；底层ROS处理器保留，见远程接入文档|
|地图整包上传、下载、版本文件恢复|没有；catalog版本只记录摘要清单|
|巡检证据图片/视频文件下载|没有；目前media_url=null|
|无限历史任务、完整巡检运行报表|任务列表为MissionManager近期窗口；长期可查询的事件/巡检结果另有接口|
|公司SSO、API key、多机器人车队管理|没有现成接口|
|浏览器手动/cmd_vel控制|open模式前端存在相关配置；local网关明确禁写|
|机器人硬件Agent运动|当前MCP只开放显式仿真开发模式|

旧前端已包含浏览器点位迁移兼容逻辑；这不代表所有localStorage数据都已服务端化。公司前端应以REST持久化点位为准，避免把单台浏览器数据误当共享数据库。

### 6.2 建议的最小对接链路

1. 查询 `/api/auth/status`；local模式登录，保存Cookie和csrf_token，再GET `/api/v1/auth/me`确认角色和robot_id。
2. GET `R/build`、`R/status`、`R/health`；订阅 `R/events`。检查数据stale与readiness_blockers。
3. GET地图catalog；需要地图栅格/传感器实时显示时接rosbridge；离线展示使用saved地图JSON及image。
4. 普通执行：保存Mission（幂等key A）→确认命令accepted→POST tasks（key B）→GET command取得task_id→查询Task及证据。
5. 巡检执行：配置Waypoint→Asset及关联→action-plan→检查capabilities→inspection/tasks编译或启动；结果和告警使用各自API。
6. 定时巡检：compile_only=true得到mission_id→确认模板存在→POST schedules；修改或删除需原revision及新操作幂等key。
7. 处理失败或断连时先查现有命令/Task状态；停止/释放以反馈状态为准，再决定是否恢复任务。

### 6.3 静态资源路由（不计入业务操作）

Flask还提供 `GET /ros/<path:filename>`（ROSLIB等静态资源）、`GET /`、`GET /<path:path>`（SPA文件或首页回退），以及Flask框架静态文件服务。它们不返回业务JSON，不能把SPA回退200当作API存在。

### 6.4 源码索引与核对范围

- [platform_api.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/platform_api.py)：版本化机器人管理路由、事件、数据库输出与桥接。
- [flask_app.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/flask_app.py)：相机、录制、旧版积木、文本计划、错误/CORS处理。
- [auth.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/auth.py)：会话、CSRF、角色、用户管理及旧路由权限。
- [rosbridge_gateway.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/rosbridge_gateway.py)：ROS操作白名单与会话守卫。
- [folders_handler.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/folders_handler.py)、[route_store.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/route_store.py)：地图/路线消息协议。
- [route_tasks.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/route_tasks.py)、[saved_map_editor.py](../ros2/src/robotpilot_ui_package/robotpilot_ui_package/saved_map_editor.py)：路线模板转换、离线地图格式。
- [前端常量](../web/src/shared/constants/index.js)、[robotContract](../web/src/shared/robot/robotContract.js)：前端集成入口与未配置项。
- [MissionManager](../../../src/extension/mission_manager/mission_manager/node.py)、[MissionStore](../../../src/extension/mission_manager/mission_manager/store.py)、[Scheduler](../../../src/extension/mission_manager/mission_manager/scheduler.py)：RobotPilot REST所依赖的机器人端模板、运行和排程格式。
- [区域规则](../../../src/extension/area_rules/area_rules/rules.py)：规则参数与变更校验。

原97个HTTP操作与新增8个远程业务操作均按源码核对；新增接口、业务WebSocket及部署说明详见remote-management.md。数据格式依据当前源码，未启动机器人或发送实际控制命令。后续源码变更应同步更新本文，生产对接仍需在目标部署执行登录、跨域/代理和真实返回数据联调。
