"""Live mission outputs. No storage, file access or historical queries."""
import json
import time
import uuid
from collections import OrderedDict

from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String


class Runtime:
    def __init__(self, node):
        self.robot = node.robot_id
        qos = QoSProfile(depth=32, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state = node.create_publisher(String, "/rcs/mission/runtime", qos)
        self.events = node.create_publisher(String, "/robot/mission/events", 100)
        self.recent = OrderedDict()

    def publish(self, run, status, mode):
        # Only IDs and action type are needed to construct feedback. Never include
        # diagnostic history, navigation evidence, target poses or action parameters.
        view = None
        if run and run.get("priority") is not None:
            view = {key: run.get(key) for key in (
                "origin_request_id", "mission_id", "task_id", "status", "step_index",
                "started_at", "ended_at", "updated_at", "reason", "skipped_steps")}
            view["steps"] = [{"id": step["id"], "type": step["type"]} for step in run["steps"]]
            key = view["origin_request_id"]
            self.recent[key] = view
            self.recent.move_to_end(key)
            if len(self.recent) > 512:
                self.recent.popitem(last=False)
        self.state.publish(String(data=json.dumps({
            "robot_id": self.robot, "robot_status": status, "work_mode": mode, "run": view})))

    def emit(self, event, run=None, *, source=None, level="INFO", **data):
        fields = {"robot_id": self.robot, "event": event, "level": level,
                  "timestamp": time.time_ns() // 1_000_000,
                  "source_event_id": source or str(uuid.uuid4()), "data": data}
        if run:
            fields.update(run_id=run["task_id"], task_id=run["mission_id"], chain_id=run.get("chain_id"))
            index = run["step_index"]
            data.update(status=run["status"], priority=run.get("priority"),
                        step_index=index, attempt=run["attempt"])
            if 0 <= index < len(run["steps"]):
                step = run["steps"][index]
                fields["action_id"] = step["id"]
                data.update(action_type=step["type"], on_failure=step.get("on_failure"))
        try:
            self.events.publish(String(data=json.dumps(fields)))
        except (RuntimeError, TypeError, ValueError):
            # A logging transport failure must not abort a mission callback.
            return

    def transition(self, run, reason, context=None):
        data = context or {}
        name = {"PENDING": "task_queued", "RUNNING": "task_started", "PAUSED": "task_paused",
                "PREEMPTED": "task_preempted", "CANCELLED": "task_cancelled",
                "FAILED": "task_failed", "SUCCEEDED": "task_finished"}[run["status"]]
        if reason == "next step":
            return
        if reason == "chain terminated":
            name = "task_terminated"
        elif reason == "retry requested":
            name = "task_retried"
        elif data.get("resumed") or reason == "resumed by operator":
            name = "task_resumed"
        self.emit(name, run, level="ERROR" if name == "task_failed" else "INFO", **data)
