"""Business contract, crash recovery and exactly-once resource claims."""
import json
import tempfile
import threading
import unittest
from datetime import datetime, timezone
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock

from flask import Flask

from robotpilot_ui_package.auth import install_auth
from robotpilot_ui_package.management_api import register_management_api
from robotpilot_ui_package.management_operations import OperationJournal, validate_operation
from robotpilot_ui_package.management_worker import ManagementWorker
from robotpilot_ui_package.route_store import RouteStore


class OperationTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.journal = OperationJournal(str(Path(self.temp.name) / "operations.sqlite3"))
        self.body = {"action": "save", "parameters": {"group": "A", "map": "B"}}

    def reserve(self, key="request-0001", kind="map", body=None):
        return self.journal.reserve("robot-001", kind, body or self.body, key, "engineer", "request-origin")[0]

    def test_idempotency_conflicts_and_concurrent_claim(self):
        op = self.reserve()
        self.assertEqual(op["operation_id"], self.reserve()["operation_id"])
        with self.assertRaises(ValueError):
            self.reserve(body={"action": "delete", "parameters": {"group": "A", "map": "B"}})
        barrier = threading.Barrier(2)
        claims = []
        def claim():
            barrier.wait()
            claims.append(self.journal.claim("robot-001", op["operation_id"], "map"))
        threads = [threading.Thread(target=claim) for _ in range(2)]
        for t in threads:
            t.start()
        for t in threads:
            t.join()
        self.assertEqual(sum(v is not None for v in claims), 1)
        self.assertIsNone(self.journal.claim("other-robot", op["operation_id"], "map"))

    def test_restart_unknown_fences_edits_but_allows_stop_and_reconciliation(self):
        op = self.reserve()
        self.journal.claim("robot-001", op["operation_id"], "map")
        self.journal.recover("robot-001", "map")
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "unknown")
        second = self.reserve("request-0002")
        self.assertIsNone(self.journal.claim("robot-001", second["operation_id"], "map"))
        stop = self.reserve("request-stop", "software_stop", {"action": "request_stop", "reason": "test"})
        self.assertIsNotNone(self.journal.claim("robot-001", stop["operation_id"], "software_stop"))
        self.journal.reconcile("robot-001", op["operation_id"], "Inspected files", "admin")
        self.assertIsNotNone(self.journal.claim("robot-001", second["operation_id"], "map"))

    def test_queue_expiry_prevents_delayed_side_effect_and_running_expiry_is_unknown(self):
        op = self.reserve()
        with self.journal.connect() as db:
            db.execute("UPDATE operations SET deadline=0")
        self.assertIsNone(self.journal.claim("robot-001", op["operation_id"], "map"))
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "failed")
        op = self.reserve("request-0002")
        self.journal.claim("robot-001", op["operation_id"], "map")
        with self.journal.connect() as db:
            db.execute("UPDATE operations SET deadline=0")
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "unknown")

    def test_validation_rejects_path_injection_and_lossy_route_wait(self):
        for name in ("../bad", "a/b", "a\\b", "", "a.csv/evil"):
            with self.assertRaises(ValueError):
                validate_operation("map", {"action": "save", "parameters": {"group": "A", "map": name}})
        params = {"map_id": "a" * 12, "map_version_id": "a" * 12,
                  "waypoints": [{"x": 1, "y": 2, "yaw": 0, "wait_seconds": 61}]}
        with self.assertRaises(ValueError):
            validate_operation("route", {"action": "replace", "parameters": params})
        with self.assertRaises(ValueError):
            validate_operation("route", {"action": "save", "parameters": {
                "map_id": "a" * 12, "map_version_id": "a" * 12, "route": "Patrol.csv"}})
        params["waypoints"][0]["wait_seconds"] = 60
        self.assertEqual(validate_operation("route", {"action": "replace", "parameters": params})["action"], "replace")

    def test_worker_success_requires_async_callback_and_retry_does_not_repeat(self):
        op = self.reserve()
        node = SimpleNamespace(maps_folder=self.temp.name, routs_folder=self.temp.name,
                               _save_map_busy=False, _map_switch_pending=False)
        def save():
            node._save_map_busy = True
        node.save_map_func = Mock(side_effect=save)
        worker = object.__new__(ManagementWorker)
        worker.node, worker.kind, worker.robot_id = node, "map", "robot-001"
        worker.journal, worker.current, worker.internal, worker.last_message = self.journal, None, False, ""
        worker.tick()
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "running")
        worker.complete(True, "Map files saved")
        node._save_map_busy = False
        self.reserve()
        worker.tick()
        self.assertEqual(node.save_map_func.call_count, 1)
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "succeeded")

    def test_route_worker_round_trip_and_map_mismatch(self):
        node = object.__new__(RouteStore)
        node.map_key, node.map_group, node.map_name = "a" * 12, "A", "B"
        node.routes_root = Path(self.temp.name) / "routes"
        node._map_dir().mkdir(parents=True)
        node.waypoints = []
        node._publish_waypoints, node._publish_catalog, node._publish_message = Mock(), Mock(), Mock()
        node.get_logger = Mock(return_value=Mock())
        worker = object.__new__(ManagementWorker)
        worker.node, worker.kind, worker.robot_id = node, "route", "robot-001"
        worker.journal, worker.current, worker.internal, worker.last_message, worker.cursor = self.journal, None, False, "", 0
        node.management_worker = worker
        p = {"map_id": "a" * 12, "map_version_id": "a" * 12,
             "waypoints": [{"x": 1, "y": 2, "yaw": 1, "wait_seconds": 3660}]}
        self.reserve("route-replace", "route", {"action": "replace", "parameters": p})
        worker.tick()
        self.assertEqual(node.waypoints[0][8:10], [1, 1])
        op = self.reserve("route-save", "route", {"action": "save", "parameters": {
            "map_id": "a" * 12, "map_version_id": "a" * 12, "route": "Patrol"}})
        worker.tick()
        self.assertTrue((node._map_dir() / "Patrol.csv").exists())
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "succeeded")
        bad = self.reserve("route-wrong-map", "route", {"action": "clear", "parameters": {
            "map_id": "b" * 12, "map_version_id": "b" * 12}})
        worker.tick()
        self.assertEqual(self.journal.get("robot-001", bad["operation_id"])["status"], "failed")
        self.assertEqual(len(node.waypoints), 1)

    def test_symlink_route_write_is_rejected(self):
        node = SimpleNamespace(routes_root=Path(self.temp.name) / "routes")
        node.routes_root.mkdir()
        target = Path(self.temp.name) / "outside"
        target.write_text("untouched")
        (node.routes_root / "Patrol.csv").symlink_to(target)
        node._map_dir = lambda: node.routes_root
        node._active_file = lambda: node.routes_root / ".active_route"
        worker = object.__new__(ManagementWorker)
        worker.node, worker.kind = node, "route"
        with self.assertRaises(ValueError):
            worker.safe_paths({"route": "Patrol"})
        self.assertEqual(target.read_text(), "untouched")


class ManagementApiTest(unittest.TestCase):
    def setUp(self):
        OperationTest.setUp(self)
        self.app = Flask(__name__)
        self.app.testing = True
        self.auth = install_auth(self.app, "local", str(Path(self.temp.name) / "auth.sqlite3"), "robot-001")
        self.auth.create_user("engineer", "long-test-password", "Engineer", "robot-001")
        self.auth.create_user("viewer", "long-test-password", "Viewer", "robot-001")
        register_management_api(self.app, lambda: None, "robot-001", self.auth, lambda: self.journal)
        self.client = self.app.test_client()
        response = self.client.post("/api/v1/auth/login", json={"username": "engineer", "password": "long-test-password"})
        self.headers = {"X-CSRF-Token": response.json["csrf_token"], "Idempotency-Key": "operation-0001"}
        self.base = "/api/v1/robots/robot-001"

    def test_auth_csrf_scope_idempotency_and_sse_replay(self):
        url = self.base + "/map-operations"
        self.assertEqual(self.client.post(url, json=self.body).status_code, 403)
        response = self.client.post(url, json=self.body, headers=self.headers)
        self.assertEqual(response.status_code, 202)
        oid = response.json["operation_id"]
        self.assertEqual(self.client.post(url, json=self.body, headers=self.headers).json["operation_id"], oid)
        self.assertEqual(self.client.get(response.headers["Location"]).json["status"], "queued")
        self.assertEqual(self.client.get("/api/v1/robots/other/operations/" + oid).status_code, 403)
        self.journal.claim("robot-001", oid, "map")
        self.journal.update("robot-001", oid, "succeeded", "Saved")
        response = self.client.get(self.base + "/operations/events", headers={"Last-Event-ID": "1"}, buffered=False)
        chunk = next(response.response).decode()
        self.assertIn('event: operation', chunk)
        self.assertIn('"status": "running"', chunk)
        response.close()
        self.client.post("/api/v1/auth/login", json={"username": "viewer", "password": "long-test-password"})
        self.assertEqual(self.client.post(url, json=self.body, headers=self.headers).status_code, 403)

    def test_invalid_body_and_reconciliation_contract(self):
        response = self.client.post(self.base + "/route-operations", json={"action": "clear", "parameters": {}}, headers=self.headers)
        self.assertEqual(response.status_code, 400)
        response = self.client.post(self.base + "/software-stop/commands", json={"action": "request_stop"}, headers=self.headers)
        self.assertEqual(response.status_code, 202)
        self.assertEqual(response.json["kind"], "software_stop")


class StopRuntimeTest(unittest.TestCase):
    setUp = OperationTest.setUp
    reserve = OperationTest.reserve

    def test_requires_correlated_durable_stop_feedback_and_release_is_separate(self):
        from robotpilot_ui_package.management_runtime import ManagementRuntime
        from std_msgs.msg import String
        runtime = object.__new__(ManagementRuntime)
        runtime.node = SimpleNamespace(robot_id="robot-001", lock=threading.RLock())
        runtime.journal = self.journal
        runtime.stop_requests = {}
        runtime.stop_pub = Mock()
        op = self.reserve("stop-0001", "software_stop", {"action": "request_stop", "reason": "test"})
        runtime.tick()
        request = json.loads(runtime.stop_pub.publish.call_args.args[0].data)
        self.assertEqual(request["request_id"], op["operation_id"])
        runtime.on_stop(String(data=json.dumps({"request_id": "unrelated", "active": True, "result": "confirmed", "durable": True})))
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "running")
        runtime.on_stop(String(data=json.dumps({"request_id": op["operation_id"], "active": True, "result": "confirmed", "durable": True, "observed_at": datetime.now(timezone.utc).isoformat()})))
        value = self.journal.get("robot-001", op["operation_id"])
        self.assertEqual(value["status"], "succeeded")
        self.assertFalse(value["result"]["stationary_verified"])

    def test_late_confirmed_feedback_resolves_unknown_without_resending(self):
        from robotpilot_ui_package.management_runtime import ManagementRuntime
        from std_msgs.msg import String
        runtime = object.__new__(ManagementRuntime)
        runtime.node = SimpleNamespace(robot_id="robot-001", lock=threading.RLock())
        runtime.journal, runtime.stop_requests, runtime.stop_pub = self.journal, {}, Mock()
        op = self.reserve("stop-0002", "software_stop", {"action": "request_stop", "reason": "test"})
        self.journal.claim("robot-001", op["operation_id"], "software_stop")
        self.journal.update("robot-001", op["operation_id"], "unknown", "Timeout")
        runtime.on_stop(String(data=json.dumps({"request_id": op["operation_id"], "active": True,
            "result": "confirmed", "durable": True, "observed_at": datetime.now(timezone.utc).isoformat()})))
        self.assertEqual(self.journal.get("robot-001", op["operation_id"])["status"], "succeeded")
        runtime.stop_pub.publish.assert_not_called()


class MapCompletionTest(unittest.TestCase):
    def test_save_callback_failure_reports_unknown_and_clears_busy(self):
        from robotpilot_ui_package.folders_handler import UIFoldersHandler
        worker = Mock()
        handler = SimpleNamespace(management_worker=worker, _save_map_busy=True,
                                  _pub=Mock(), get_logger=Mock(return_value=Mock()))
        future = SimpleNamespace(result=lambda: SimpleNamespace(success=False))
        UIFoldersHandler._finish_lio_map_save(handler, future, "unused", "unused", "unused", "unused", "Map")
        self.assertFalse(handler._save_map_busy)
        self.assertEqual(worker.complete.call_args.kwargs, {"unknown": True})

    def test_switch_requires_fresh_durable_software_stop(self):
        import time
        worker = object.__new__(ManagementWorker)
        worker.stop_state, worker.stop_seen = {"active": False, "durable": True, "result": "confirmed"}, time.monotonic()
        with self.assertRaises(ValueError):
            worker.require_stopped()
        worker.stop_state["active"] = True
        worker.require_stopped()
        worker.stop_seen -= 4
        with self.assertRaises(ValueError):
            worker.require_stopped()
