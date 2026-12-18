"""ROS-side status adapters and correlated software-stop operations."""
import json
import time
from datetime import datetime, timezone

from std_msgs.msg import String

from .management_operations import OperationJournal


class ManagementRuntime:
    def __init__(self, node):
        self.node = node
        self.journal = OperationJournal()
        self.journal.recover(node.robot_id, "software_stop")
        self.stop_pub = node.create_publisher(String, "/safety/software_stop/request", 10)
        self.stop_requests = {}
        self.draft = None
        self.draft_at = 0
        node.create_subscription(String, "/management/routes/draft", self.on_draft, 10)
        node.create_subscription(String, "/safety/software_stop/state", self.on_stop, 10)
        node.create_timer(0.25, self.tick)

    def on_draft(self, message):
        try:
            data = json.loads(message.data)
            if not isinstance(data, dict) or not isinstance(data.get("waypoints"), list):
                return
        except (ValueError, TypeError):
            return
        with self.node.lock:
            self.draft, self.draft_at = data, time.monotonic()

    def draft_snapshot(self):
        with self.node.lock:
            return self.draft if time.monotonic() - self.draft_at <= 5 else None

    def tick(self):
        for oid in self.journal.pending(self.node.robot_id, "software_stop"):
            op = self.journal.claim(self.node.robot_id, oid, "software_stop")
            if op is None:
                continue
            body = op["request"]
            if body["action"] == "request_release" and self.journal.active(self.node.robot_id):
                self.journal.update(self.node.robot_id, oid, "failed", "Map/route operation is active or unresolved; do not release stop yet")
                continue
            with self.node.lock:
                self.stop_requests[oid] = (body["action"] == "request_stop", time.monotonic())
            try:
                self.stop_pub.publish(String(data=json.dumps({
                    "action": body["action"], "request_id": oid,
                    "source": "api:" + op["actor"], "reason": body["reason"],
                })))
            except Exception as error:
                self.journal.update(self.node.robot_id, oid, "unknown", str(error))
        with self.node.lock:
            expired = [oid for oid, (_, started) in self.stop_requests.items() if time.monotonic() - started > 5]
            for oid in expired:
                self.stop_requests.pop(oid)
        for oid in expired:
            self.journal.update(self.node.robot_id, oid, "unknown", "No correlated stop feedback; inspect current software_stop state")

    def on_stop(self, message):
        try:
            state = json.loads(message.data)
            oid = state.get("request_id")
            if not isinstance(oid, str) or len(oid) != 36:
                return
            observed = datetime.fromisoformat(state.get("observed_at", "").replace("Z", "+00:00"))
            if observed.tzinfo is None or abs((datetime.now(timezone.utc) - observed).total_seconds()) > 10:
                return
            with self.node.lock:
                pending = self.stop_requests.get(oid)
            if pending is None:
                # Late correlated feedback may resolve UNKNOWN, never re-execute.
                operation = self.journal.get(self.node.robot_id, oid)
                if not operation or operation["kind"] != "software_stop" or operation["status"] != "unknown":
                    return
                pending = (operation["request"]["action"] == "request_stop", 0)
            if state.get("result") == "rejected":
                status = "failed"
            elif (state.get("result") == "confirmed" and state.get("active") is pending[0]
                  and state.get("durable") is True):
                status = "succeeded"
            else:
                status = "unknown"
            self.journal.update(self.node.robot_id, oid, status, state.get("reason", "Software stop feedback"),
                                {"software_stop": state, "stationary_verified": False})
            with self.node.lock:
                self.stop_requests.pop(oid, None)
        except (ValueError, TypeError, AttributeError):
            return
