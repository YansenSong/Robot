"""Collect the robot state used by the RCS report operations."""

import json
import math
import time

from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from tf2_ros import Buffer, TransformException, TransformListener


def read_object(message):
    try:
        value = json.loads(message.data)
    except ValueError:
        return {}
    return value if isinstance(value, dict) else {}


def finite(value):
    return type(value) in (int, float) and math.isfinite(value)


class Telemetry:
    def __init__(self, node):
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.bundle = None
        self.battery = None
        self.velocity = None
        self.robot_status = None
        self.work_mode = "auto"
        self.transform_stamp = None
        self.pose_received = None
        self.map_identity = None
        self.map_changed_at = time.time_ns()
        self.last_map = None
        self.started = time.monotonic()
        self.sequence = 0
        node.create_subscription(String, "/localization/map_bundle", self.on_bundle,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_subscription(String, "/battery/state", self.on_battery, 10)
        node.create_subscription(Odometry, "/odometry/filtered", self.on_velocity,
                                 qos_profile_sensor_data)

    def on_bundle(self, message):
        data = read_object(message)
        ready = data.get("ready") is True and data.get("bundle_id")
        identity = (data.get("map_id"), data.get("map_version_id")) if ready else None
        if identity != self.map_identity:
            self.map_identity = identity
            self.map_changed_at = time.time_ns()
            self.pose_received = None
            try:
                last = self.buffer.lookup_transform("map", "base_link", Time()).header.stamp
                self.transform_stamp = (last.sec, last.nanosec)
            except TransformException:
                pass
        self.bundle = (data, time.monotonic())

    def on_battery(self, message):
        self.battery = (read_object(message), time.monotonic())

    def on_velocity(self, message):
        twist = message.twist.twist
        values = {"linear_x": twist.linear.x, "linear_y": twist.linear.y,
                  "angular_z": twist.angular.z}
        if message.child_frame_id == "base_link" and all(map(finite, values.values())):
            self.velocity = (values, time.monotonic())

    @staticmethod
    def fresh(sample, seconds):
        return sample[0] if sample and time.monotonic() - sample[1] <= seconds else None

    def active_map(self):
        bundle = self.fresh(self.bundle, 5)
        if bundle and self.map_identity and all(self.map_identity):
            return {"map_id": self.map_identity[0], "map_version": self.map_identity[1]}
        return {}

    def heartbeat(self):
        data = {"uptime": int(time.monotonic() - self.started), "seq": self.sequence}
        self.sequence += 1
        return data

    def pose(self):
        now = time.monotonic()
        online_map = self.active_map()
        data = {**online_map, "frame_id": "map",
                "localization_status": "lost" if self.transform_stamp else "initializing",
                "sample_time": time.time_ns() // 1_000_000}
        if not online_map:
            return data
        try:
            message = self.buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return data
        stamp = (message.header.stamp.sec, message.header.stamp.nanosec)
        if stamp != self.transform_stamp and stamp != (0, 0):
            self.transform_stamp = stamp
            # ROS stamps can use simulation time. Report wall-clock observation time.
            self.pose_received = (now, data["sample_time"])
        if not self.pose_received or now - self.pose_received[0] > 2:
            return data
        p, q = message.transform.translation, message.transform.rotation
        if not all(map(finite, (p.x, p.y, q.x, q.y, q.z, q.w))):
            return data
        norm = q.x**2 + q.y**2 + q.z**2 + q.w**2
        if abs(norm - 1.0) > 0.05:
            return data
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), norm - 2 * (q.y**2 + q.z**2))
        data.update(localization_status="normal", sample_time=self.pose_received[1],
                    pose={"x": p.x, "y": p.y, "yaw": yaw})
        velocity = self.fresh(self.velocity, 2)
        if velocity is not None:
            data["velocity"] = velocity
        return data

    def device_status(self, *, fault_if_stale=False):
        battery = self.fresh(self.battery, 5)
        status = self.fresh(self.robot_status, 5)
        if not status and fault_if_stale:
            status = "fault"
        if not status or not battery or battery.get("available") is not True or battery.get("stale"):
            return None
        soc, charging = battery.get("percent"), battery.get("charging")
        if not finite(soc) or not 0 <= soc <= 100 or type(charging) is not bool:
            return None
        power = {"soc": soc, "charging": charging}
        for source, field, sign in (("voltage_v", "voltage", 1), ("current_a", "current", -1),
                                     ("temperature_c", "temperature", 1)):
            value = battery.get(source)
            if finite(value):
                power[field] = sign * value
        return {"work_mode": self.work_mode, "robot_status": status, "battery": power,
                "modules": [{"module_id": "communication", "status": "normal", "error_code": 0}]}

    def map_info(self, files):
        identity = self.active_map()
        if not identity:
            return None
        bundle = self.bundle[0]
        key = (identity["map_id"], identity["map_version"])
        first_seen = self.map_changed_at // 1_000_000
        update = bundle.get("update_time")
        if type(update) is not int:
            update = first_seen
        return {**identity, "active": True, "map_type": "hybrid",
                "update_time": update, "files": files.get(key, [])}
