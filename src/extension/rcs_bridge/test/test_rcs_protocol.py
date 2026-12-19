import unittest

from robot_contracts.remote import Rejection
from rcs_bridge.protocol import action_feedback, navigation_command


class RcsProtocolTest(unittest.TestCase):
    def test_independent_wait_binds_verified_map(self):
        message = {
            "operation": "execute_action",
            "data": {"action_id": "wait", "action_type": "wait", "priority": 2,
                     "params": {"mode": "duration", "duration": 3}},
        }
        key = "rcs:sample"
        command = navigation_command(message, key, {"map_id": "m", "map_version": "v"})
        self.assertEqual(command["mission"]["map_version_id"], "v")
        self.assertEqual(command["mission"]["steps"], [{"id": "wait", "type": "wait", "seconds": 3}])
        with self.assertRaises(Rejection):
            navigation_command(message, key, {})
        message["data"]["timeout_ms"] = 1000
        with self.assertRaises(Rejection):
            navigation_command(message, key, {"map_id": "m", "map_version": "v"})

    def test_action_feedback_preserves_skip_and_timeout(self):
        run = {
            "steps": [{"id": "go", "type": "waypoint"}, {"id": "next", "type": "waypoint"}],
            "step_index": 1,
            "reason": "waypoint timed out",
            "events": [{"step_index": 0, "reason": "step skipped by operator"}],
        }
        skipped, failed = action_feedback(run, "message", "task", "failed", 0)
        self.assertEqual((skipped["action_id"], skipped["status"]), ("go", "skipped"))
        self.assertEqual((failed["action_id"], failed["error_code"]), ("next", 4202))
        self.assertEqual(failed["request_id"], "message")
