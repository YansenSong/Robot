"""Ubuntu 22.04 / ROS 2 Humble robot log service."""
import fcntl
import json
import os
import re
import time
from functools import partial
from pathlib import Path
from threading import Event, Lock, Thread
from types import SimpleNamespace
from zoneinfo import ZoneInfo

import psutil
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from .collector import business, live_event, pick, record
from .delivery import Delivery
from .store import folder, now, open_safe
from .writer import Writer


DEFAULTS = dict(log_root="/var/log/robot", timezone="Asia/Shanghai",
                retention_days=15, max_storage_gib=10, min_free_gib=1, max_file_size_mib=100,
                flush_interval_sec=1.0, system_interval_sec=60, mission_only=True, upload_enabled=True,
                upload_endpoint="", retry_initial_sec=300, retry_max_sec=3600)


class LogManager(Node):
    def __init__(self):
        super().__init__("robot_log_manager")
        self.cfg = SimpleNamespace(**{k: self.declare_parameter(k, v).value for k, v in DEFAULTS.items()})
        for key, value in vars(self.cfg).items():
            if type(value) in (int, float) and not 0 < value < float("inf"):
                raise ValueError("invalid " + key)
        self.zone = ZoneInfo(self.cfg.timezone)
        self.robot = os.getenv("ROBOT_ID", "robot-001")
        if not re.fullmatch(r"[A-Za-z0-9_-]{1,128}", self.robot):
            raise ValueError("invalid ROBOT_ID")
        root = Path(self.cfg.log_root).expanduser()
        root.mkdir(parents=True, exist_ok=True, mode=0o750)
        self.root = folder(root.resolve(), self.robot)
        for name in ("daily", "archives", "staging", "metadata"):
            folder(self.root, name)
        self.guard = open_safe(self.root / "metadata/writer.lock", "ab")
        fcntl.flock(self.guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.stop, self.wake = Event(), Event()
        self.acks, self.ack_lock = set(), Lock()
        self.health_times = {}
        self.suppress_samples = False
        self.health_pub = self.create_publisher(String, "/robot/log/health", 10)
        self.upstream = self.create_publisher(String, "/rcs/upstream", 10)
        self.writer = Writer(self)
        self.delivery = Delivery(self)
        self.maps = {}
        self.stop_active = False
        topics = [("/robot/mission/events", "mission"), ("/robot/log/events", "internal"),
                  ("/robot/log/upload_ack", "ack")]
        if not self.cfg.mission_only:
            self.create_subscription(String, "/area_rules/state", partial(self.receive, "rules"),
                                     QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
            topics.extend([("/rcs/upstream", "provider"), ("/rcs/risks/closed", "closed"),
                           ("/safety/software_stop/state", "safety"),
                           ("/localization/map_bundle", "bundle"), ("/ackermann/routes/catalog", "catalog")])
            psutil.cpu_percent()
            self.create_timer(self.cfg.system_interval_sec, self.sample)
        for topic, kind in topics:
            self.create_subscription(String, topic, partial(self.receive, kind), 100)
        if self.cfg.upload_enabled and not self.cfg.upload_endpoint:
            self.health("upload_endpoint_missing")
            self.event("upload_unconfigured", {}, "WARN")
        self.threads = [Thread(target=self.worker, args=(job,), daemon=True)
                        for job in (self.writer, self.delivery)]
        for thread in self.threads:
            thread.start()

    def worker(self, job):
        try:
            job.run()
        except Exception as exc:
            self.health(type(job).__name__ + "_" + type(exc).__name__)
            self.stop.set()
            self.wake.set()

    def health(self, code):
        t = time.monotonic()
        if t - self.health_times.get(code, -100) >= 60 and rclpy.ok():
            self.health_times[code] = t
            self.get_logger().warning(code)
            self.health_pub.publish(String(data=json.dumps({"robot_id": self.robot, "timestamp": now(),
                                                            "code": code})))

    def notify(self, data):
        self.upstream.publish(String(data=json.dumps({"operation": "file_upload", "data": data})))

    def event(self, name, data, level="INFO", group="system"):
        self.writer.submit(record(group, name, "robot_log_manager", data, level=level))

    def receive(self, kind, message):
        try:
            packet = json.loads(message.data)
            if not isinstance(packet, dict):
                raise ValueError("invalid payload")
            if packet.get("robot_id", self.robot) != self.robot:
                return
            if kind == "ack":
                key = packet["file_id"], packet["checksum"]
                if all(isinstance(s, str) and len(s) <= 160 for s in key):
                    with self.ack_lock:
                        if len(self.acks) < 512:
                            self.acks.add(key)
                    self.wake.set()
            elif kind == "mission":
                self.writer.submit(live_event(packet))
            elif kind == "safety":
                active = packet["active"]
                if type(active) is bool and active != self.stop_active:
                    self.stop_active = active
                    self.event("software_stop_raised" if active else "software_stop_resolved",
                               {}, "WARN" if active else "INFO", "alarm")
            elif kind in ("bundle", "catalog", "rules"):
                self.map_update(kind, packet)
            else:
                for item in business(packet, kind):
                    stamp = item[1]["timestamp"]
                    if stamp is not None and (type(stamp) is not int or not 0 <= stamp < 253402214400000):
                        raise ValueError("invalid milliseconds")
                    self.writer.submit(item)
        except (ValueError, TypeError, KeyError, AttributeError, OverflowError, RecursionError):
            self.writer.count("invalid_records")

    def map_update(self, kind, packet):
        data = packet["active_files"] if kind == "catalog" else packet
        fields = pick(data, "map_id map_version_id rules_version" if kind == "rules"
                      else "map_id map_version_id bundle_id ready")
        if kind == "catalog":
            fields.setdefault("map_version_id", fields.get("map_id"))
        if self.maps.get(kind) == fields:
            return
        self.maps[kind] = fields
        if kind == "rules":
            self.event("config_changed", dict(fields, config_key="area_rules"), group="config")
        elif kind == "catalog":
            self.event("map_binding_changed", fields, group="config")
        else:
            self.event("map_activated" if fields.get("ready") else "map_unavailable",
                       fields, group="config")

    def sample(self):
        if self.suppress_samples:
            self.writer.count("dropped_snapshots")
            return
        try:
            sample = dict(cpu_percent=psutil.cpu_percent(), memory_percent=psutil.virtual_memory().percent,
                          disk_free_bytes=psutil.disk_usage(str(self.root)).free,
                          uptime_seconds=int(time.clock_gettime(time.CLOCK_BOOTTIME)))
            temps = [s.current for key, sensors in psutil.sensors_temperatures().items()
                     if key in ("coretemp", "k10temp", "cpu_thermal") for s in sensors
                     if s.current is not None and -50 <= s.current <= 150]
            if temps:
                sample["temperature_c"] = max(temps)
            self.event("resource_snapshot", sample)
        except OSError:
            self.health("resource_sample_failed")
            self.writer.count("dropped_snapshots")


def main(args=None):
    os.umask(0o027)
    rclpy.init(args=args)
    node = LogManager()
    try:
        while rclpy.ok() and not node.stop.is_set():
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop.set()
        node.wake.set()
        for thread in node.threads:
            thread.join(timeout=5 if thread == node.threads[0] else 1)
        node.destroy_node()
        rclpy.try_shutdown()
