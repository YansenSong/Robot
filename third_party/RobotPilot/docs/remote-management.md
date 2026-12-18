# 公司调度室远程管理接入

本文描述已实现的业务入口。公司前端可使用REST、SSE和只读业务WebSocket，无需构造ROS消息。机器人驱动、定位、建图、导航仍在现场ROS进程运行。

## 1. 部署与启动

```text
公司前端 ── HTTPS ──> 同源TLS反向代理 ──> Flask :5050（REST / SSE）
         └─ WSS ───> 同源TLS反向代理 ──> 只读遥测 :9092（地图 / 点云）
                                            │
                              现场ROS节点、操作数据库
```

沿用项目启动方式启动UI后端；需**重启Flask、folders_handler和route_store三个进程**以加载这次更改，不要仅刷新网页。非symlink部署需重新构建安装robotpilot_ui_package；package.xml新增sensor_msgs运行依赖。使用现有支持websockets 15 API的Python环境，与项目rosbridge_gateway一致。

新增操作数据库为独立SQLite schema版本1，默认 `~/.robotpilot_ui/operations.sqlite3`（如已有旧数据目录则沿用data_paths兼容路径），不改变现有platform数据库schema8。API进程与两个资源工作节点必须在同一现场主机、同一系统用户下运行，或使用同一个本地可写数据库路径；这版不支持把这些工作节点分散部署到不同机器或启动多个相同资源worker副本。

|环境变量|默认值/用途|
|---|---|
|ROBOT_ID|robot-001；三个进程一致|
|AUTH_MODE|公司远程部署使用local，沿用会话、角色与CSRF|
|ROBOTPILOT_DATA_DIR|可选，所有资源进程一致|
|ROBOTPILOT_OPERATIONS_DB|可选，操作数据库绝对路径；所有资源进程一致|
|ROBOTPILOT_ALLOWED_ORIGINS|逗号分隔的完整公司前端Origin，如https://robot.example.com；配置后同时用于CORS和遥测Origin校验|
|ROBOTPILOT_TELEMETRY_PORT|9092，仅监听127.0.0.1，由同源TLS代理对外提供|
|ROBOTPILOT_TELEMETRY_POINTCLOUD_TOPIC|/liorf_localization/mapping/cloud_registered_raw；仅服务端可配置，客户端不能传ROS话题|
|ROBOTPILOT_UI_SSL_CERT / ROBOTPILOT_UI_SSL_KEY|Flask local模式证书/密钥，沿用已有配置|

通过new_ui_launch.py读取包目录.env时，ROBOT_ID、DATA_DIR和OPERATIONS_DB相关设置会同时传给地图/路线节点。不要让API和worker各自读到不同操作库。示例：[Nginx代理片段](../examples/management-proxy.nginx.conf)；它是需要合并到实际TLS站点的片段，没有自动安装或修改网络。Vite开发代理已加入业务遥测WS转发，使用9092默认端口。

现场必须能与公司网络连通；可使用已有专网或VPN。本次没有自动配置公网入口、VPN或机器人主动连接云端的通道。公司接口可达性与现场ROS是否连通是两个独立问题。

## 2. 新增业务接口清单

`R=/api/v1/robots/{robot_id}`。继承现有Cookie、CSRF、机器人归属和写操作审计规则。

|方法|路径|作用|角色|
|---|---|---|---|
|POST|R/map-operations|保存/切换/管理地图|Engineer|
|POST|R/route-operations|编辑、保存和管理路线|Engineer|
|POST|R/software-stop/commands|请求停止或释放停止|Operator|
|GET|R/operations/{operation_id}|查询一次操作状态|Viewer|
|POST|R/operations/{operation_id}/reconcile|人工核实未知结果后解除操作阻塞|Engineer|
|GET|R/operations/events|持久化操作SSE事件|Viewer|
|GET|R/routes/current|当前路线草稿的业务数据|Viewer|
|GET|R/telemetry|获取遥测协议能力和连接路径|Viewer|
|WebSocket|R/telemetry/ws|按需读取地图/点云|已登录、归属本站机器人|

现有任务、巡检、排程REST不变；一般机器人状态继续使用 `R/status` 和 `R/events`。新操作使用独立operation_id，不是旧Mission命令command_id。新增8个HTTP操作后，Flask业务HTTP操作共105个（包括SSE/相机流，不计自动HEAD/OPTIONS与可选Agent）。

## 3. 操作生命周期、重试与事件

所有POST操作提交接口必带 `Idempotency-Key`（8–128字符），同一业务动作重试复用同一个key；不同动作不得复用。local模式还需X-CSRF-Token。例：

```http
POST /api/v1/robots/robot-001/map-operations
Content-Type: application/json
Idempotency-Key: company-map-save-001
X-CSRF-Token: 登录返回的token

{"action":"save","parameters":{"group":"CampusA","map":"Floor1"}}
```

首次返回202、Location为查询地址。幂等重试返回同一个operation_id；正在排队/执行为202、已终结为200。

```json
{
  "operation_id":"操作UUID",
  "robot_id":"robot-001",
  "kind":"map",
  "request":{"action":"save","parameters":{"group":"CampusA","map":"Floor1"}},
  "actor":"engineer",
  "request_id":"原HTTP请求关联ID",
  "status":"queued",
  "phase":"queued",
  "message":"Waiting for robot worker",
  "result":{},
  "created_at":"2026-11-14T12:00:00+00:00",
  "updated_at":"2026-11-14T12:00:00+00:00"
}
```

|status|含义|
|---|---|
|queued|已持久化，等待本地资源worker领取；不是执行成功|
|running|worker已经持久化领取并开始执行；phase和message表示当前阶段|
|succeeded|资源处理器确认完成；软件停止仅表示锁存反馈确认，不证明车已静止|
|failed|请求拒绝、未执行队列过期，或处理器报告失败；某些文件错误可能留下部分修改，核对message|
|unknown|已领取后重启、执行超时、服务结果处理失败等，不能断言是否产生副作用|

phase通常为queued/executing/converting/succeeded/failed/unknown/reconciled；没有伪造百分比进度。地图保存等待LIO保存及转换文件完成；切换等待MapServer成功响应及本地选图提交。

- worker约0.5秒检查队列；30秒内未领取的操作过期为failed，不会恢复连接后突然执行。执行默认300秒超时变unknown。
- SQLite事务保证同一操作只被领取一次。进程重启不会自动重放已经开始的副作用，结果标unknown。不能把网络重试转换为新的业务key。
- 地图/路线操作串行执行。未解决的unknown会阻止后续地图/路线修改；软件停止请求仍可执行。已有旧ROS编辑入口在操作执行/未核实时会拒绝写入，避免同时编辑。
- unknown应检查机器人状态、地图文件、路线和日志后，再POST `R/operations/{id}/reconcile`，body `{"note":"已核实现场状态及文件，处理说明……"}`。这会记录人员/说明，并将操作关闭为failed、phase=reconciled；它不会伪造成功，也不回滚或取消现场正在执行的ROS调用。仍在等待服务回调的worker不会因此自动启动另一个并行操作。
- 软件停止释放会在地图/路线操作运行或结果未核实时被拒绝。释放后恢复任务仍应显式调用原任务resume接口。

操作推送：`GET R/operations/events`，响应text/event-stream：

```text
id: 42
event: operation
data: {"operation_id":"...","status":"running","phase":"converting"}

```

data实际为完整Operation对象。Last-Event-ID续接，ID属于本操作库，与R/events、R/events/history各自游标不通用。每2秒检查、最多150轮自动断开；客户端重连。保留每机器人最近10000条变更事件；较早记录需按已保存operation_id查询，不保证无限SSE回放。会话失效后断流。状态静止时发送keepalive。

## 4. 地图操作参数

`POST R/map-operations`：顶层必须且仅有action和parameters。parameters严格按下表，拒绝额外字段、路径穿越和符号链接资源。名字为1–64字符、字母数字开头，可含空格、点、下划线、连字符；名称不含路径分隔符。

|action|parameters|含义|
|---|---|---|
|save|{group,map}|保存运行中的LIO-SAM地图，转换成2D地图；不会启动建图|
|switch|{group,map}|切换保存的2D地图|
|switch_project|{map}|切换项目maps下map.yaml|
|create_group|{group}|创建地图组|
|rename|{group,map_old,map_new}|重命名已保存地图；保留原处理器的活动资源保护|
|delete|{group,map}|删除地图及原处理器管理的文件；活动地图不能删除|
|rename_group|{group_old,group_new}|重命名地图组|
|delete_group|{group}|删除地图组，包含组内资源；活动地图所在组拒绝删除|

switch/switch_project在执行前要求最近3秒内**active=true、result=confirmed、durable=true的软件停止反馈**，先请求软件停止并确认。成功result为 `{group,map,scope:"2d_map_only"}`，依然不会热切换LIORF 3D点云地图。之后重新读取R/status中的map_bundle/autonomy_ready，未就绪不得恢复导航。

save依赖LIO-SAM保存服务和pcd2gridmap；成功result含map名称。其他文件管理操作result通常为空；目录通过现有R/maps/catalog查询。重命名/删除事件会由路线worker同步对应的路线身份与清理，存在短暂异步刷新窗口。

## 5. 路线操作参数和草稿

`POST R/route-operations`：顶层必须且仅有action和parameters。路线名称不带`.csv`后缀。**每个动作都必须带当前map_id和map_version_id**，当前均为12位小写内容摘要，从R/status.current_map或R/routes/current获取；执行时再次核对，地图变化直接失败，不写入另一张图。

|action|除地图身份之外的parameters字段|用途|
|---|---|---|
|replace|waypoints:BusinessWaypoint[]|替换当前草稿，不保存文件|
|clear|无|清空草稿|
|save|route:string|保存当前草稿为命名路线；同名会覆盖现有路线文件|
|load|route:string|加载当前地图保存的路线为草稿|
|rename|route_old:string,route_new:string|重命名，已有目标拒绝覆盖|
|delete|route:string|删除当前地图路线|

```json
{
  "action":"replace",
  "parameters":{
    "map_id":"012345abcdef",
    "map_version_id":"012345abcdef",
    "waypoints":[{"x":1.5,"y":2.0,"yaw":0.0,"wait_seconds":60}]
  }
}
```

BusinessWaypoint必须含x/y/yaw，可选wait_seconds，拒绝其他字段。最多200个点；数值有限，单位米/弧度；yaw在[-π,π]。wait_seconds默认0，当前旧路线文件按小时/分钟保存，因此仅接受0–86340且为60整数倍，防止静默丢失秒。公司前端不需要使用旧协议的四元数/协方差数组。

成功result为 `{map_id,map_version_id,waypoint_count}`。`GET R/routes/current`返回 `{map_id,map_version_id,group,map,route,waypoints:BusinessWaypoint[]}`；route未选中时沿用旧字符串"Null"。草稿由路线节点每秒发布，状态超过5秒无更新返回503。草稿编辑不等于执行；保存后可沿用路线转任务模板和启动任务接口。

## 6. 软件停止

`POST R/software-stop/commands`：`{"action":"request_stop","reason":"调度室请求停止"}`；action可request_stop/request_release，reason可省略、最多500字符。

operation_id同时用于机器人request_id。只有收到同ID、active符合目标、result=confirmed、durable=true反馈才succeeded；rejected为failed，反馈不确认或5秒内未返回为unknown。result包含 `{software_stop:原始状态,stationary_verified:false}`。暂停任务、恢复任务和物理急停仍是不同概念。

## 7. 业务遥测 WebSocket

先GET R/telemetry读取websocket_path和能力。公司同源连接例：

```text
wss://robot.example.com/api/v1/robots/robot-001/telemetry/ws
```

仅支持只读业务消息，不接受ROS op/topic/service。local模式校验Cookie、Origin、机器人归属，并持续检查会话变化；不需要CSRF写token。最多16连接，单条客户端消息≤4096字节；慢客户端发送超时3秒后断开（1013）。4401会话无效、4403来源拒绝、4404路径/机器人不匹配。

订阅：

```json
{"type":"subscribe","stream":"pointcloud","max_rate_hz":2,"max_points":5000,"encoding":"gzip+base64"}
```

|字段|支持范围|
|---|---|
|stream|map或pointcloud；同连接可订阅两种流|
|max_rate_hz|默认1，地图0.1–1、点云0.1–5；是上限，不保证现场数据率|
|max_points|默认5000，100–20000，只影响点云输出|
|encoding|json或gzip+base64，默认gzip+base64|

成功返回 `{type:"subscribed",stream,max_rate_hz,max_points,encoding,schema_version:1}`。取消：`{"type":"unsubscribe","stream":"pointcloud"}`，返回unsubscribed。再次订阅同流会更新选项。

数据帧：

```json
{"type":"telemetry","schema_version":1,"robot_id":"robot-001","stream":"pointcloud","seq":12,"observed_at":"2026-11-14T12:00:00+00:00","encoding":"json","data":{"frame_id":"map","stamp":{"sec":123,"nanosec":0},"points":[[1.0,2.0,0.5]],"source_points":10000,"sample_stride":2}}
```

encoding=json时data是对象；gzip+base64时data是对payload JSON先UTF-8编码、再gzip压缩、再Base64编码的字符串。每个数据帧是完整快照，seq用于判重/检测间隙，不要求连续；observed_at是服务接收时间，点云另含ROS stamp。

|stream|解码后的data|
|---|---|
|map|{map_id,map_version_id,frame_id,width,height,resolution,origin:{position:{x,y,z},orientation:{x,y,z,w}},cells:integer[]}|
|pointcloud|{frame_id,stamp:{sec,nanosec},points:[[x,y,z]],source_points,sample_stride}|

地图cells按行排列，长度width×height，-1未知、0空闲、100占据；最多100万格，超过时返回error而非静默裁剪地图。点云按原PointCloud2布局抽样、跳过NaN/Infinity，仅返回XYZ；强度/颜色不在本版合同内。frame_id可能是lidar、odom等，前端不能无变换直接与map坐标叠加。

只有至少一个订阅客户端时才创建对应ROS订阅；最后一个取消/断连后释放。点云仅缓存最新帧，源数据超过32MiB丢弃，3秒无更新视为不可用；地图为可长期静态有效的最新快照。每条编码后的帧≤8MiB，不提供历史回放。源不可用返回 `{type:"stream_status",stream,available:false}`，格式/大小错误返回 `{type:"error",stream?,message}`。

浏览器解码压缩帧示例见 [management-client.mjs](../examples/management-client.mjs)，使用现代浏览器DecompressionStream；不支持时订阅encoding=json。退出页面时关闭EventSource和WebSocket，断线后重新连接和订阅；不会补发丢失的实时帧。

## 8. 验证范围

自动化覆盖操作幂等与竞争领取、超时/重启恢复、未知结果阻塞、路线文件读写与地图身份校验、符号链接写入拒绝、认证/CSRF/SSE续接、点云步长/大小端/采样/压缩、WebSocket登录/Origin/机器人隔离和订阅清理。原平台API、地图保存/切换等已有回归一并运行。

尚未在公司网络或实车上做最终联调。本次没有自动部署反向代理、修改机器人运行进程或触发实车操作；远程使用前需按目标环境配置TLS/Origin/网络并重启构建后的服务。
