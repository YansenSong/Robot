# 模拟 RCS 下发 MQTT 指令

在仓库根目录运行。以下示例均仅打印报文，不连接网络，无需 ROS 或 Paho。

```bash
python3 scripts/test_rcs_mqtt.py wait
python3 scripts/test_rcs_mqtt.py navigate --map-id demo --map-version v1 --point 1 2 0
python3 scripts/test_rcs_mqtt.py execute_task --map-id demo --map-version v1 --task-id patrol-001 --point 1 2 0 --point 3 2 1.57
python3 scripts/test_rcs_mqtt.py pause
python3 scripts/test_rcs_mqtt.py resume
python3 scripts/test_rcs_mqtt.py cancel --task-id patrol-001
python3 scripts/test_rcs_mqtt.py invalid pose
```

## Ubuntu 22.04 联调

发送端安装 `sudo apt install python3-paho-mqtt`。先启动 MQTT Broker、[rcs_bridge](../src/extension/rcs_bridge/README.md) 和任务管理器，确认活动地图已验证、两端时钟同步。发送端可独立于 ROS 运行，使用与桥接端相同的 ROBOT_ID、RCS_MQTT_*、RCS_PROTOCOL_VERSION、RCS_COMMAND_TOPIC 和 RCS_REPLY_TOPIC 设置。

实际发送需在子命令前加 `--send`，例如在空闲的测试机器人上发送一次等待动作：

```bash
python3 scripts/test_rcs_mqtt.py --host 127.0.0.1 --robot-id robot-001 --send wait
```

- 导航前替换示例地图和坐标，确认目标点及路径可通行。每个 `--point` 按顺序填写地图坐标 x、y（米）和 yaw（弧度）。巡检按输入顺序执行 2 至 200 个点。优先级为 5。
- 每次新巡检使用唯一 task_id，省略时自动生成，可从发送报文中复制。发送后保持该终端监听，在另一个终端使用相同连接配置分别发送控制命令。暂停和恢复作用于当前任务，取消按 task_id 操作整个巡检任务。单点 navigate 使用独立动作，没有外部 task_id。
- command_ack 的 accepted 只表示受理。等待和单点导航看 action_feedback 的 completed，巡检看 task_result 的 success，控制看 control_result 的 success。取消成功时，控制终端显示 success，原任务终端显示 cancelled。
- 默认监听 30 秒，导航额外每点 600 秒。在子命令前用 `--timeout 900` 可覆盖总秒数。超时或退出脚本不会取消任务。先确认机器人状态再决定是否重新下发。

## 异常报文

每次运行 `invalid` 选择一项。保留合法 JSON 和 message_id 以便关联拒绝回执。仅收到对应的 rejected 和预期 error_code 才输出 PASS，超时不算通过。

| 参数 | 模拟错误 | 预期错误码 |
| --- | --- | --- |
| priority | 优先级为 0 | 1005 |
| duration | 等待时长为负 | 1005 |
| pose | 缺少 yaw | 1005 |
| action | 未知动作 | 4201 |
| version | 协议版本不匹配 | 1002 |
| operation | 未知操作 | 1004 |
| expired | 时间戳过期 120 秒 | 1010 |
| data | data 为数组 | 1005 |
