# Robot message contracts

Pure Python validation shared by ROS 2 packages. No ROS nodes, database or MQTT client.

- `robot_contracts.remote` validates session IDs, remote commands and drive limits for the bridge and executor.
- `robot_contracts.provider` normalizes provider reports for the bridge and log collector.

Build with `colcon build --packages-up-to mission_manager robot_log_manager rcs_bridge` to include this package.
