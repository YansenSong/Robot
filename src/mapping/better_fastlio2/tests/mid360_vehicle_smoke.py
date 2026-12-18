"""Hardware-free launch, odometry and export check in an isolated ROS domain."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import rclpy
from better_fastlio2.srv import SaveMap
from livox_ros_driver2.msg import CustomMsg, CustomPoint
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from rcl_interfaces.srv import GetParameters


def scan():
    cloud = CustomMsg()
    cloud.header.frame_id = 'livox_frame'
    # Stationary box-shaped room with floor and walls, 100 ms per scan.
    for i in range(3000):
        angle = i * 2.39996323
        x, y = math.cos(angle), math.sin(angle)
        radius = min(5 / abs(x or 1e-9), 4 / abs(y or 1e-9))
        z = (i % 31) * 0.1 - 1.0
        if i % 5 == 0:
            radius *= (i % 37) / 37
            z = -1.0
        cloud.points.append(CustomPoint(
            x=x * radius, y=y * radius, z=z, offset_time=i * 33333,
            reflectivity=60, tag=0x10, line=i % 4))
    cloud.point_num = len(cloud.points)
    return cloud


def check(source, directory):
    process = subprocess.Popen([
        'ros2', 'launch', 'vehicle_bringup', 'mapping.launch.py',
        'start_driver:=false', 'use_rviz:=false', 'imu_source:=' + source,
    ], start_new_session=True)
    node = rclpy.create_node('mid360_vehicle_test')
    try:
        imu_topic = '/livox/imu' if source == 'internal' else '/imu/data'
        lidar = node.create_publisher(CustomMsg, '/livox/lidar', 10)
        imu = node.create_publisher(Imu, imu_topic, 100)
        poses = []
        node.create_subscription(Odometry, '/Odometry', poses.append, 10)
        save = node.create_client(SaveMap, '/save_map')
        assert save.wait_for_service(timeout_sec=10)
        params = node.create_client(GetParameters, '/laserMapping/get_parameters')
        assert params.wait_for_service(timeout_sec=5)
        names = ['mapping.extrinsic_T', 'use_sim_time', 'mapping.mappingSurfLeafSize',
                 'ikdtree.filter_size_map_min', 'preprocess.blind', 'mapping.cube_len',
                 'mapping.det_range', 'common.imu_topic']
        query = params.call_async(GetParameters.Request(names=names))
        rclpy.spin_until_future_complete(node, query, timeout_sec=5)
        assert query.done()
        values = query.result().values
        translation = [-0.011, -0.02329, 0.04412] if source == 'internal' else [0.0, -0.08, 0.02]
        assert list(values[0].double_array_value) == translation
        assert not values[1].bool_value
        assert [v.double_value for v in values[2:7]] == [0.5, 0.5, 0.5, 1000.0, 100.0]
        assert values[7].string_value == imu_topic
        cloud = scan()
        sample = Imu()
        sample.linear_acceleration.z = 1.0 if source == 'internal' else 9.81
        time.sleep(0.5)
        assert lidar.get_subscription_count() and imu.get_subscription_count()
        start = node.get_clock().now().nanoseconds
        for frame in range(30):
            stamp = start + frame * 100_000_000
            cloud.timebase = stamp
            cloud.header.stamp = rclpy.time.Time(nanoseconds=stamp).to_msg()
            lidar.publish(cloud)
            for j in range(20):
                sample.header.stamp = rclpy.time.Time(nanoseconds=stamp + j * 5_000_000).to_msg()
                imu.publish(sample)
            rclpy.spin_once(node, timeout_sec=0.1)
            if len(poses) >= 5:
                break
        assert len(poses) >= 5
        assert poses[-1].header.frame_id == 'map'
        assert poses[-1].child_frame_id == ('livox_imu_link' if source == 'internal' else 'imu_link')
        p = poses[-1].pose.pose.position
        assert math.hypot(p.x, p.y, p.z) < 0.1
        target = Path(directory) / source
        future = save.call_async(SaveMap.Request(resolution=0.2, destination=str(target)))
        rclpy.spin_until_future_complete(node, future, timeout_sec=10)
        assert future.done() and future.result().success
        assert (target / 'GlobalMap.pcd').stat().st_size > 1000
        print(source, 'odometry and map export passed', flush=True)
    finally:
        node.destroy_node()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            process.wait(timeout=10)


if __name__ == '__main__':
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='96')
    rclpy.init()
    try:
        with tempfile.TemporaryDirectory() as directory:
            for mode in ('internal', 'lpms'):
                check(mode, directory)
    finally:
        rclpy.shutdown()
