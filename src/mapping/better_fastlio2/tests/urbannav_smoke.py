#!/usr/bin/env python3
"""Short integration replay; requires sourced Humble/workspace and UrbanNav ROS2 bag."""
import argparse
import json
import math
from pathlib import Path
import signal
import subprocess
import time
import rclpy
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage
from rclpy.qos import qos_profile_sensor_data
from better_fastlio2.srv import SaveMap, SavePose


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--bag', default='data/UrbanNav/UrbanNav_2_ros2')
    parser.add_argument('--seconds', type=float, default=25)
    parser.add_argument('--output', required=True)
    args = parser.parse_args()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=False)
    rclpy.init()
    collector = rclpy.create_node('better_fastlio2_smoke')
    counts = {'odometry': 0, 'clouds': 0, 'transforms': 0}
    stamps = []
    def odom(msg):
        assert all(math.isfinite(x) for x in (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.pose.pose.position.z))
        counts['odometry'] += 1
        stamps.append(msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9)
    def cloud(msg):
        assert msg.width * msg.height > 0
        counts['clouds'] += 1
    def transforms(msg):
        counts['transforms'] += sum(t.header.frame_id == 'camera_init' and t.child_frame_id == 'body' for t in msg.transforms)
    subs = [collector.create_subscription(TFMessage, '/tf', transforms, qos_profile_sensor_data),
            collector.create_subscription(Odometry, '/Odometry', odom, 100),
            collector.create_subscription(PointCloud2, '/cloud_registered', cloud, qos_profile_sensor_data)]
    processes = []
    logs = []
    try:
        for command, name in [
            (['ros2', 'launch', 'better_fastlio2', 'mapping_urbannav.launch.py', 'use_sim_time:=true'], 'mapping'),
            (['ros2', 'bag', 'play', args.bag, '--clock', '--topics', '/velodyne_points', '/imu/data'], 'bag'),
        ]:
            log = (output / (name + '.log')).open('w')
            logs.append(log)
            processes.append(subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, start_new_session=True))
            if name == 'mapping':
                deadline = time.monotonic() + 3
                while time.monotonic() < deadline:
                    rclpy.spin_once(collector, timeout_sec=0.1)
        deadline = time.monotonic() + args.seconds
        while time.monotonic() < deadline:
            if processes[0].poll() is not None:
                raise RuntimeError('Mapping process exited; inspect mapping.log')
            rclpy.spin_once(collector, timeout_sec=0.1)
        for service_type, name in [(SaveMap, '/save_map'), (SavePose, '/save_pose')]:
            client = collector.create_client(service_type, name)
            assert client.wait_for_service(timeout_sec=5), name
            request = service_type.Request()
            request.resolution = 0.5
            request.destination = str(output / 'export')
            future = client.call_async(request)
            rclpy.spin_until_future_complete(collector, future, timeout_sec=20)
            assert future.done() and future.result().success, name
            counts[name[1:]] = True
    finally:
        import os
        for proc in reversed(processes):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
        for log in logs:
            log.close()
        collector.destroy_node()
        rclpy.shutdown()
    counts['timestamp_span'] = stamps[-1] - stamps[0] if stamps else 0
    counts['mapping_exit_code'] = processes[0].returncode
    mapping_log = (output / 'mapping.log').read_text()
    counts['clean_node_exit'] = 'process has finished cleanly' in mapping_log and 'escalating to' not in mapping_log
    (output / 'summary.json').write_text(json.dumps(counts, indent=2) + '\n')
    print(json.dumps(counts, indent=2))
    assert counts['clean_node_exit'], 'Inspect mapping.log: node did not exit cleanly'
    assert counts['mapping_exit_code'] == 0, 'Mapping did not shut down cleanly'
    assert counts['odometry'] >= 10 and counts['clouds'] >= 10 and counts['transforms'] >= 10
    assert all(b > a for a, b in zip(stamps, stamps[1:])), 'Nonmonotonic odometry timestamps'


if __name__ == '__main__':
    main()
