"""Bridge tests without a broker or spinning a ROS executor."""
import json
import sqlite3
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

from mission_manager.rcs_bridge import RcsBridge


class BridgeTest(unittest.TestCase):
    def setUp(self):
        b = self.bridge = object.__new__(RcsBridge)
        b.robot_id, b.version = "robot", "1.4-draft"
        b.db = sqlite3.connect(":memory:")
        b.db.row_factory = sqlite3.Row
        self.addCleanup(b.db.close)
        b.init_tables()
        b.closed_pub = Mock()
        b.command_pub = Mock()
        b.telemetry = Mock()

    def outgoing(self):
        return [json.loads(row[0]) for row in self.bridge.db.execute("SELECT payload FROM outbox ORDER BY id")]

    def send(self, operation, data):
        msg = json.dumps(dict(operation=operation, data=data))
        self.bridge.on_provider(SimpleNamespace(data=msg))

    def test_risk_close_and_duplicate_delivery(self):
        self.send("risk_alarm", dict(event_id="e", event_seq=1, risk_code=1, risk_level="high",
                  response_level=1, config_version="v", closure_required=True, risk_description="risk",
                  location={"map_id": "m", "map_version": "v"}, occur_time=1))
        request = self.bridge.envelope("control", "risk_close", dict(event_id="e", close_time=2))
        self.bridge.receive(request)
        self.bridge.receive(request)
        alarm, ack, result, retry_ack, retry_result = self.outgoing()
        self.assertEqual(alarm["command"], "event")
        self.assertEqual(ack, retry_ack)
        self.assertEqual(result, retry_result)
        self.assertEqual(result["operation"], "risk_close_result")
        self.assertEqual(result["data"]["result"], "success")
        self.bridge.closed_pub.publish.assert_called_once()

    def test_provider_envelope(self):
        self.send("sensor_data", dict(sensor_id="s", sensor_type="temperature", unit="C",
                                      valid=True, value=0., sample_time=1))
        self.send("business_query", dict(session_id="s", request_id="r", query_content="query"))
        self.send("file_upload", dict(file_id="f", file_name="a", file_type="image",
                                     file_size=10, upload_status="uploading", error_code=0))
        packets = self.outgoing()
        self.assertEqual([p["command"] for p in packets], ["report", "request", "report"])
        self.assertEqual(len(set(p["message_id"] for p in packets)), 3)
        for p in packets:
            self.assertEqual(p["robot_id"], "robot")
            self.assertEqual(p["version"], "1.4-draft")
            self.assertLessEqual(p["timestamp"], time.time_ns() // 1000000)

    def test_cancel_resolves_queued_origin(self):
        b = self.bridge
        b.receive(b.envelope("execute", "execute_task", dict(task_id="a", chain_id="x", priority=2,
            task_type="inspection", map_id="m", map_version="v", actions=[
                dict(action_id="w", action_type="wait", params=dict(mode="duration", duration=1))])))
        b.receive(b.envelope("control", "cancel", dict(task_id="a")))
        b.receive(b.envelope("control", "terminate", dict(chain_id="x")))
        start, cancel, terminate = [json.loads(call.args[0].data) for call in b.command_pub.publish.call_args_list]
        self.assertEqual(start["request_id"], cancel["target_origin"])
        self.assertEqual(start["chain_id"], terminate["chain_id"])
