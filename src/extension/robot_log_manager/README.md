# 机器人本体运行日志

适用于 Ubuntu 22.04、ROS 2 Humble 和 Python 3.10。默认仅写任务日志 `mission.001.jsonl`，达到大小上限后依次写入 `mission.002.jsonl` 等分片。设计目标见[设计说明](../../../docs/机器人本体运行日志设计说明.md)。

## 部署

在已加载 ROS 环境的工作区根目录执行。目录应授权给实际启动导航的运行账号。以下假设当前账号即运行账号。

```bash
sudo apt install python3-psutil tzdata
export ROBOT_ID=robot-001
sudo install -d -m 0750 -o "$(id -un)" -g "$(id -gn)" "/var/log/robot/$ROBOT_ID"
colcon build --packages-up-to robot_bringup
source install/setup.bash
```

`robot_bringup navigation.launch.py` 默认拉起服务，传入 `enable_robot_logs:=false` 可关闭。单独运行使用 `ros2 launch robot_log_manager log_manager.launch.py`。同一目录通过 flock 限制单实例。节点退出后 launch 延迟 10 秒重启。服务使用主机时钟，跨日不依赖仿真时间。

参数见 [log_config.yaml](config/log_config.yaml)。修改源码配置后重新构建并重启。默认目录为 `/var/log/robot/<ROBOT_ID>/`，编号须与 Mission Manager 和 RCS Bridge 一致。每日 00:00 按上海时区切换，验证压缩包后删除封存的原始分片。查看 `daily/`、`archives/`、`metadata/upload_status.sqlite3` 和 `/robot/log/health` 排查问题。

## 输入和边界

默认 `mission_only: true` 保留任务、动作、定时调度和任务拒绝事件，沿用原字段和去重规则。关闭资源采样，跳过其他分类的 JSONL 写入。健康通知、归档所需的配置快照、日报、清单和 SQLite 状态仍保留。切换前的日志按原有策略归档和清理。

以下为 `mission_only: false` 时的完整采集范围。

- 任务、定时调度、动作、诊断和巡检结果通过 /robot/mission/events 接入。日志节点不打开任务数据库，不参与 RobotPilot 的确认和清理。节点离线时可能遗漏实时事件。动作完成耗时取最后一次开始或恢复后的单调时间。
- 任务拒绝和外部配置变更通过 /robot/log/events 接入，支持 task_rejected 和 config_changed。后者仅提取 config_version、previous_version、operator_id、config_key。
- 地图绑定、地图启用和区域规则版本来自 /ackermann/routes/catalog、/localization/map_bundle 和 /area_rules/state。首次观察也会记录。快照只含日志参数和首份可用地图身份。软件急停仅记录 /safety/software_stop/state 的 active 转换。
- /rcs/upstream 只接收通过现有业务校验的识别、测量、风险、告警、配置结果、动作反馈及非日志文件引用。/rcs/risks/closed 记录关闭。HTTPS 引用去除查询及片段。仅经话题送达的事件在服务离线期间可能缺失。
- 系统采集 CPU、内存、磁盘、可读的 CPU 温度和开机时长。日报 observed_uptime_seconds 是按启动标识与最后样本估计的当日已观测时长。缺少完整关机和硬件急停来源，uptime_seconds、emergency_stops 为空，partial 为 true。未接入 GPU、时钟同步、网络、完整参数差异和地图下载过程。

## 上传接口草案

默认 upload_endpoint 为空，只在本地归档。接入前需与文件服务确认以下约定。配置 HTTPS 基地址后，按需通过运行环境 ROBOT_LOG_UPLOAD_TOKEN 提供 Bearer 凭据。禁止将令牌写到 YAML 或 URL。RCS Bridge 需另行启动。

- PUT 到基地址下的 `logs/<机器人编号>/<年>/<月>/<归档文件名>`。请求体为 gzip 文件，头部含 Content-Length、Idempotency-Key（稳定归档 ID）和 X-Checksum-SHA256。
- 服务端需支持同 ID 同内容重传返回原回执，冲突时拒绝。HTTP 200 或 201 返回 JSON，包含非空 file_id、整数字节数 file_size、小写 SHA-256 字符串 checksum 和无需签名参数的 HTTPS file_url。中断后使用相同归档重传，尚无远端查询 API。
- 校验成功后仅重发 file_upload 通知，直到桥接节点提交发件箱并返回 /robot/log/upload_ack。DONE 表示本地可靠交接，不代表 RCS 已消费。失败按 5 分钟至 1 小时退避。
- 正常保留今天和前 14 天。未配置上传或缺少交接确认时，未确认归档超过 15 天仍保留，需监控磁盘。容量紧张时可提前清理 DONE 包、暂停资源采样和压缩。10 GiB 为软额度，无法保证磁盘写满时仍可记录。禁止手工覆盖已登记的压缩包。
