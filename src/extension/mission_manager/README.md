# Robot-side missions

`mission_manager` is started by `robot_bringup/launch/navigation.launch.py`.
It keeps mission definitions and run records in `~/.ros/ackermann_missions.sqlite3`
on the robot. Override the `database_path` ROS parameter to move the database.
The browser can close while a task is running. After the mission manager itself
restarts, a running task is marked `PAUSED` and requires an explicit resume.

ROS bridge protocol uses `std_msgs/msg/String` JSON:

* `/mission/command`: `{ "request_id": "...", "command": "save", "mission": {"id":"...","name":"...","steps":[...]}}`; other commands are `delete`, `start`, `pause`, `resume`, `cancel`, `retry`, `skip`, `release_hold`, and `query`. `delete` and `start` take `mission_id`; controls take the current `task_id`.
* `/mission/state`: reliable, transient-local snapshot every two seconds and on changes. Includes `missions`, latest `run` (with `task_id`, step snapshot, state, and events), and recent `history`.
* `/mission/ack`: `{ "request_id": "...", "ok": true }` or an error.

Waypoint steps contain their own map-frame pose `{x,y,z,w}`. Changing a
browser-saved waypoint later does not change a saved mission or an active run.
The UI has an explicit import button for legacy browser drafts. Drafts with
missing waypoints are skipped.

Navigation uses `/goal_pose` and `/navigation/state`. Pause, cancel, and skip
assert `/mission/hold` so the velocity mux holds zero; resume or a new task
releases only that override. Operator `/stop` remains independent. Failed or
cancelled tasks keep the drive hold until an operator explicitly releases it
or starts another task. Dock and undock use `/dock_trigger`, `/undock_robot`, and
`/dock_trigger_status`; these steps require a controller that reports `docked`
or `idle`. The stop override only stops vehicle velocity. A dock
controller that continues its own sequence must implement cancellation before
pause or skip can interrupt that sequence fully.

## RCS MQTT pilot

Run the bridge next to an already running navigation bringup and mission manager.
The bridge is started separately so existing RobotPilot sessions can use the
normal navigation launch without an MQTT broker.

```bash
sudo apt install python3-paho-mqtt ros-humble-tf2-ros-py
colcon build --symlink-install --packages-select mission_manager
source install/setup.bash
export ROBOT_ID=robot-001
RCS_MQTT_HOST=127.0.0.1 ros2 run mission_manager rcs_bridge
```

Use the same `ROBOT_ID` for the bridge and navigation bringup. The pilot defaults
to `robots/<robot_id>/command` (RCS to robot) and `robots/<robot_id>/upstream`
(robot to RCS), QoS 1 and non-retained commands. Override the topics with
`RCS_COMMAND_TOPIC` and `RCS_REPLY_TOPIC`. Set `RCS_MQTT_HOST` and
`RCS_MQTT_PORT` for the broker. Broker credentials come from
`RCS_MQTT_USERNAME` and `RCS_MQTT_PASSWORD`. Set `RCS_MQTT_CA_FILE` to enable
TLS with a trusted CA (default port 8883 with TLS, 1883 otherwise). Restrict each
client's broker permissions to its assigned topics. Run one bridge per robot.

The bridge implements these RCS operations:

| Direction | Operations | Behavior |
| --- | --- | --- |
| RCS to robot | `execute.execute_task`, `execute.execute_action` | Sequences or individual `navigate` and timed `wait` actions |
| RCS to robot | `control.pause`, `control.resume`, `control.cancel` | Pause or resume the active mission, or cancel one active or queued task by RCS `task_id`. |
| RCS to robot | `config.map_activate` | Confirms an already active, verified 2D/3D map version. Requests for another version fail until it is activated by navigation bringup. |
| Robot to RCS | `ack.command_ack`, `feedback.task_status`, `feedback.task_progress`, `feedback.task_result`, `feedback.action_feedback`, `feedback.control_result`, `feedback.map_result` | Actions sent through `execute_action` return action feedback with the original request ID. |
| Robot to RCS | `report.heartbeat`, `report.device_status`, `report.pose`, `report.map_info` | Live reports use QoS 0. Heartbeat and device status run every five seconds. Pose runs every second, and active map metadata is sent on change and every 15 seconds. |

Supply the verified active map's local `map_id` and `map_version_id` as
`map_id` and `map_version`. An independent `wait` action without explicit
map fields binds to the verified active map at receipt. Supply fresh
Unix-millisecond timestamps, unique message and task IDs, and distinct
action IDs within each task. A navigation goal uses
`params.pose.{x,y,yaw}` (metres and radians). Navigation timeout is optional
and defaults to 600000 ms. A timed wait uses
`params: {"mode":"duration","duration":3}` in seconds.
The vehicle speed profile applies. Navigation failures and timeouts stop the
task by default. Composite actions can opt into `on_failure=skip`. Motion and
map guards still take precedence.

### Scheduling and takeover

The mission database migrates to schema 7. Queue order is FIFO within a
`chain_id`. Among chain heads and independent tasks, priority 1 wins over
2 through 5, with FIFO ties. Higher priority RCS work can interrupt a running
RCS task. Dispatch resumes the interrupted waypoint or remaining wait time.
Local missions and explicitly paused tasks cannot be preempted. Use
`control.terminate` with `chain_id` to cancel all outstanding members.
After a restart, resume or cancel recovered work explicitly.

Remote control is disabled by default. Set `RCS_REMOTE_ENABLED=1` for all
three processes (bridge, mission manager and cmd_vel_mux) on a trusted ROS
network with restricted MQTT access. Use a fresh `session_id` for each
`remote.enter`. Takeover cancels active and queued missions. Wait for
`feedback.remote_status` with `active` before sending `remote.drive`.
Send increasing integer `seq`, signed `linear_velocity` (up to 0.5 m/s),
`angular_velocity` (up to 1 rad/s), and `timeout` in seconds (0 < t <= 1).
The first drive must arrive within 5 seconds. Send fresh commands before each
deadline. Expiry stops and closes the session. The mux independently stops
after at most 150 ms without a renewed velocity lease. `remote.exit` stops
and leaves the robot held until the next mission. No cancelled task resumes.

### Provider reports

Publish a JSON object in `std_msgs/msg/String` on `/rcs/upstream`. Supply
`operation` and `data` per the interface document. Use external RCS task and
action IDs. The bridge validates required fields, selects the command, adds
the robot ID, version, message ID and timestamp, and queues the MQTT packet.
For example:

```json
{"operation":"perception_result","data":{"result_id":"r1","task_id":"t1","action_id":"a1","point_id":"p1","target_type":"fire_extinguisher","check_type":"existence","expected_result":{"exists":true},"observed_result":{"exists":true},"judgment":"normal","sample_time":1795661301000}}
```

Supported operations are `perception_result`, `sensor_data`, `file_upload`,
`risk_alarm`, `device_alarm`, `risk_recheck`, `action_feedback`,
`risk_config_result`, `voice_request`, `business_query` and `task_request`.
Providers own acquisition, interpretation, file transfers and policy execution.
The bridge stores risk alarms by event ID and sequence. `control.risk_close`
records the closure, returns `feedback.risk_close_result` and publishes the
close data to `/rcs/risks/closed` for external follow-up providers. It does
not release motion holds. There is no local autonomous recheck planner.

### Telemetry

Position comes from fresh `map → base_link` TF on a verified map. The sample
time is the UTC time the bridge observed the transform. Fresh body-frame
`/odometry/filtered` adds velocity. When localization is unavailable, pose
reports omit coordinates and report `initializing` or `lost`. Device status
requires fresh mission status and battery percentage plus a known charging
state. The bridge skips the device report if those mandatory values are absent.

Map reports contain metadata for the verified active bundle. To attach
externally hosted map files, set `RCS_MAP_FILE_CATALOG` to a local JSON file
loaded at startup. It contains an array of objects with `map_id`,
`map_version`, and `files`. Each file has `file_id`, `file_name`,
`file_type`, and `file_url`. Supported file types are `map_image`,
`map_metadata`, `point_cloud`, and `topology`. A map without a catalog entry
reports an empty file list. File transfer and coordinated 2D/3D map switching
are separate capabilities.

`RCS_PROTOCOL_VERSION` defaults to `1.0` for both directions. Synchronize
clocks before testing: new requests are valid for 30 seconds after their
timestamp, allowing up to five seconds of future skew. A message without a
usable `message_id` cannot be correlated and is discarded.

The QoS 1 transport acknowledgement confirms broker-level delivery. RCS
should retry a missing business acknowledgement with the same message ID
and payload, and deduplicate replies by their message IDs. The bridge
persists requests and queued feedback under `~/.ros/rcs_bridge_*.sqlite3`
(overridable with `RCS_DATABASE_PATH`). It saves feedback during connection
loss and retries after reconnect. Keep both the bridge and mission databases
across process restarts to preserve deduplication and task correlation.
