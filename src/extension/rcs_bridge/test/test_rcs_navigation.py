"""Run the real state transitions with in-memory storage and mocked ROS publishers."""
import json
import os
import sqlite3
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from mission_manager.node import MissionManager, validated_mission
from robot_contracts.remote import Rejection, remote_command
from rcs_bridge.protocol import feedback, navigation_command
from robot_contracts.provider import normalize
from rcs_bridge.upstream import close_risk, record_alarm
from mission_manager.store import MissionStore


class NavigationTest(unittest.TestCase):
    def setUp(self):
        n = self.node = object.__new__(MissionManager)
        n.store = MissionStore(":memory:")
        self.addCleanup(n.store.close)
        n.run = n.remote = n.pose = n.active_request_id = None
        n.stop_owned = n.queue_locked = False
        n.owned_goals = set()
        n.publish_state = Mock()
        n.runtime = Mock()
        n.publish_runtime = Mock()
        n.motion_guard_block_reason = Mock(return_value="")
        n.map_binding_block_reason = Mock(return_value="")
        n.hold_pub, n.remote_pub, n.rcs_ack_pub = Mock(), Mock(), Mock()
        n.remote_pub.get_subscription_count.return_value = 1

    def submit(self, task_id, priority, chain):
        msg = {"operation": "execute_task", "data": {
            "task_id": task_id, "priority": priority, "chain_id": chain,
            "map_id": "m", "map_version": "v", "task_type": "inspection",
            "actions": [{"action_id": "w", "action_type": "wait",
                         "params": {"mode": "duration", "duration": 20}}],
        }}
        cmd = navigation_command(msg, "rcs:" + task_id, {})
        return self.node.submit_inline(cmd, validated_mission(cmd["mission"]))

    def test_preempt_cancel_resume_and_terminate(self):
        n = self.node
        a = self.submit("a", 4, "x")
        b = self.submit("b", 1, "x")
        self.assertEqual(n.run["task_id"], a)
        self.assertEqual(n.store.run(b)["status"], "PENDING")
        c = self.submit("c", 2, "y")
        self.assertEqual(n.run["task_id"], c)
        self.assertEqual(dict(feedback(n.store.run(a), "a"))["task_status"]["status"], "paused")
        n._control_inline({"control_type": "cancel", "target_origin": "rcs:b"})
        self.assertEqual(n.store.run(b)["status"], "CANCELLED")
        n._complete_step()
        n.dispatch_waiting()
        self.assertEqual(n.run["task_id"], a)
        self.assertGreater(n.run["remaining_seconds"], 0)
        d = self.submit("d", 2, "x")
        n._control_inline({"control_type": "terminate", "chain_id": "x"})
        for key in (a, d):
            self.assertEqual(n.store.run(key)["status"], "CANCELLED")
        self.assertFalse(n.store.waiting_runs())

    def test_skip_does_not_override_guard(self):
        n = self.node
        n.dispatch_waiting = Mock()
        for blocked in (False, True):
            cmd = navigation_command({"operation": "execute_task", "data": {
                "task_id": "nav", "priority": 3, "task_type": "inspection",
                "map_id": "m", "map_version": "v", "actions": [
                    {"action_id": "nav", "action_type": "navigate", "on_failure": "skip",
                     "params": {"pose": {"x": 0, "y": 0, "yaw": 0}}},
                    {"action_id": "wait", "action_type": "wait",
                     "params": {"mode": "duration", "duration": 2}}]}}, "rcs:nav", {})
            run_id = n.submit_inline(cmd, validated_mission(cmd["mission"]))
            n.run = n.store.update_run(run_id, status="RUNNING")
            n.motion_guard_block_reason.return_value = "stop" if blocked else ""
            n._fail_navigation("waypoint timed out")
            self.assertEqual(n.run["status"], "FAILED" if blocked else "RUNNING")
            self.assertEqual(n.run["step_index"], 0 if blocked else 1)

    @patch.dict(os.environ, RCS_REMOTE_ENABLED="1")
    def test_takeover_sequence_and_timeout(self):
        n = self.node
        a = self.submit("a", 2, "x")
        n.handle_remote(dict(operation="enter", session_id="s", request_id="rcs:r"))
        self.assertEqual(n.store.run(a)["status"], "CANCELLED")
        n.remote_ready(SimpleNamespace(data=n.remote["token"]))
        drive = dict(operation="drive", session_id="s", seq=1, timeout=0.5,
                     expires_at_ms=int(time.time()*1000)+400, linear_velocity=0.1, angular_velocity=0)
        n.handle_remote(drive)
        with self.assertRaises(Rejection):
            n.handle_remote(drive)
        with self.assertRaises(Rejection):
            remote_command("drive", drive, 1000, 1500)
        n.remote["deadline"] = 0
        n.remote_tick()
        self.assertIsNone(n.remote)
        self.assertTrue(n.stop_owned)
        self.assertEqual(json.loads(n.rcs_ack_pub.publish.call_args.args[0].data)["remote_event"]["status"],
                         "timeout")

    def test_provider_and_closure(self):
        with self.assertRaises(ValueError):
            normalize("sensor_data", dict(sensor_id="s", sensor_type="t", valid=True, sample_time=1, unit="C"))
        self.assertEqual(normalize("perception_result", dict(result_id="r", poi_id="p",
            target_type="object", check_type="existence", judgment="unknown", sample_time=1,
            expected_result={"exists": True}, observed_result={"exists": None}))[1]["point_id"], "p")
        db = sqlite3.connect(":memory:")
        self.addCleanup(db.close)
        db.execute("CREATE TABLE risks(event_id TEXT PRIMARY KEY,seq INTEGER,body TEXT,closed_at INTEGER,reason TEXT)")
        event = dict(event_id="e", closure_required=True, event_seq=1)
        close = dict(event_id="e", close_time=100)
        self.assertEqual(close_risk(db, close)[0], 5301)
        self.assertTrue(record_alarm(db, event))
        self.assertFalse(record_alarm(db, event))
        self.assertEqual(close_risk(db, close)[0], 0)
        self.assertEqual(close_risk(db, close)[0], 0)
        self.assertFalse(record_alarm(db, dict(event, event_seq=2)))
