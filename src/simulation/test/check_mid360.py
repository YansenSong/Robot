#!/usr/bin/env python3
"""Check native Livox and legacy point clouds plus both physical IMUs."""
import argparse
import math
import statistics
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu, PointCloud2, PointField
from sensor_msgs_py import point_cloud2

parser = argparse.ArgumentParser()
parser.add_argument('--xfer-format', type=int, choices=(0, 1), default=1)
parser.add_argument('--publish-freq', type=float, default=10.0)
parser.add_argument('--expect-empty', action='store_true')
args = parser.parse_args()
period = 1.0 / args.publish_freq
stamp_ns = lambda msg: msg.header.stamp.sec*10**9 + msg.header.stamp.nanosec
rclpy.init()
node = Node('check_mid360')
clouds, native, imus, si_imus, chassis = [], [], [], [], []
subscriptions = [
    node.create_subscription(PointCloud2, '/points_raw', clouds.append, qos_profile_sensor_data),
    node.create_subscription(CustomMsg if args.xfer_format else PointCloud2,
                             '/livox/lidar', native.append, qos_profile_sensor_data),
    node.create_subscription(Imu, '/livox/imu', imus.append, qos_profile_sensor_data),
    node.create_subscription(Imu, '/livox/imu_si', si_imus.append, qos_profile_sensor_data),
    node.create_subscription(Imu, '/imu/data', chassis.append, qos_profile_sensor_data),
]
deadline = time.monotonic() + 40
while (len(clouds) < 5 or (not args.expect_empty and len(native) < 5) or
       min(len(imus), len(si_imus), len(chassis)) < 50):
    if time.monotonic() > deadline:
        raise AssertionError(f'Missing data: raw/native/imu/si/chassis: '
                             f'{[len(v) for v in (clouds,native,imus,si_imus,chassis)]}')
    rclpy.spin_once(node, timeout_sec=0.1)
if args.expect_empty:
    assert all(c.width == 0 and c.row_step == 0 and not c.data for c in clouds)
    assert not native, 'Native driver mode should omit empty packages'
    print('PASS: zero-reflectivity no-return scene publishes safe empty legacy frames and no native packages')
    node.destroy_node()
    rclpy.shutdown()
    raise SystemExit(0)
angles = []
for cloud in clouds:
    assert cloud.header.frame_id == 'laser_link'
    assert 1000 < cloud.width <= round(200000/args.publish_freq), cloud.width
    points = list(point_cloud2.read_points(cloud, field_names=('x','y','z','ring','time')))
    times = [float(p[4]) for p in points]
    assert times == sorted(times)
    assert 0 <= min(times) < max(times) < period
    for x,y,z,ring,t in points:
        distance = math.sqrt(x*x+y*y+z*z)
        elevation = math.degrees(math.atan2(z, math.hypot(x,y)))
        assert 0.1 <= distance < 70
        assert -7.001 <= elevation <= 52.001
        assert 0 <= ring < 64
    angles.append([(round(math.atan2(p[1],p[0]),5),
                    round(math.atan2(p[2], math.hypot(p[0],p[1])),5)) for p in points[:200]])
for a,b in zip(clouds,clouds[1:]):
    assert abs((stamp_ns(b)-stamp_ns(a))*1e-9-period) < 1e-8
assert angles[0] != angles[1], 'Scan pattern repeated between frames'
matched = 0
for msg in native:
    assert msg.header.frame_id == 'livox_frame'
    # Find matching legacy frame despite potentially different initial DDS delivery.
    candidates = [c for c in clouds if 0 <= stamp_ns(msg)-stamp_ns(c) < period*1e9/2]
    if not candidates:
        continue
    cloud = min(candidates, key=lambda c: stamp_ns(msg)-stamp_ns(c))
    raw = list(point_cloud2.read_points(cloud, field_names=('x','y','z','intensity','time')))
    if args.xfer_format:
        assert msg.timebase == stamp_ns(msg)
        assert msg.point_num == len(msg.points) == cloud.width
        assert msg.points[0].offset_time == 0
        offsets = [p.offset_time for p in msg.points]
        assert offsets == sorted(offsets) and offsets[-1] < period*1e9
        for p,q in zip(msg.points, raw):
            assert (p.x,p.y,p.z) == tuple(float(v) for v in tuple(q)[:3])
            assert p.reflectivity == int(q[3]) == 204
            assert p.tag == 0 and 0 <= p.line < 4
            assert p.line == round(float(q[4])*200000) % 4
            assert abs(msg.timebase+p.offset_time-stamp_ns(cloud)-float(q[4])*1e9) < 30
    else:
        assert msg.point_step == 26 and msg.width == cloud.width
        expected = [('x',0,PointField.FLOAT32),('y',4,PointField.FLOAT32),
                    ('z',8,PointField.FLOAT32),('intensity',12,PointField.FLOAT32),
                    ('tag',16,PointField.UINT8),('line',17,PointField.UINT8),
                    ('timestamp',18,PointField.FLOAT64)]
        assert [(f.name,f.offset,f.datatype) for f in msg.fields] == expected
        points = list(point_cloud2.read_points(msg))
        times = [float(p[6]) for p in points]
        assert times == sorted(times) and abs(times[0]-stamp_ns(msg)) < 1
        for p,q in zip(points,raw):
            assert tuple(float(v) for v in tuple(p)[:4]) == tuple(float(v) for v in tuple(q)[:4])
            assert p[4] == 0 and 0 <= p[5] < 4
            assert abs(float(p[6])-stamp_ns(cloud)-float(q[4])*1e9) < 30
    matched += 1
assert matched >= 3, 'Insufficient overlapping native/legacy frames'
si_by_stamp = {stamp_ns(m): m for m in si_imus}
pairs = 0
for msg in imus:
    assert msg.header.frame_id == 'livox_frame'
    assert list(msg.orientation_covariance) == [0.0]*9
    assert (msg.orientation.x,msg.orientation.y,msg.orientation.z,msg.orientation.w) == (0,0,0,1)
    norm = math.sqrt(sum(getattr(msg.linear_acceleration,a)**2 for a in 'xyz'))
    assert 0.97 < norm < 1.03, norm  # stationary native acceleration in g
    si = si_by_stamp.get(stamp_ns(msg))
    if si is not None:
        assert si.header.frame_id == 'livox_imu_link' and si.orientation_covariance[0] == -1
        for axis in 'xyz':
            assert abs(getattr(si.linear_acceleration,axis)-getattr(msg.linear_acceleration,axis)*9.80665) < 1e-9
            assert getattr(si.angular_velocity,axis) == getattr(msg.angular_velocity,axis)
        pairs += 1
assert pairs >= 20
for messages, expected_period in ((imus,0.005),(chassis,0.01)):
    deltas = [(stamp_ns(b)-stamp_ns(a))*1e-9 for a,b in zip(messages,messages[1:])]
    assert all(d > 0 for d in deltas)
    assert abs(statistics.median(deltas)-expected_period) < 1e-8
for msg in chassis:
    norm = math.sqrt(sum(getattr(msg.linear_acceleration,a)**2 for a in 'xyz'))
    assert 9.5 < norm < 10.1, norm
print(f'PASS: native format={args.xfer_format}, {args.publish_freq:g}Hz clouds, '
      f'200Hz internal IMU (g/SI), 100Hz chassis IMU, FOV, ranges, time/line fields, '
      f'legacy parity; point counts={[c.width for c in clouds[:5]]}')
node.destroy_node()
rclpy.shutdown()
