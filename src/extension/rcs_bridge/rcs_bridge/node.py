"""Opt-in MQTT ingress and durable feedback for robot-side RCS tasks."""

import hashlib
import json
import os
import sqlite3
import time
import uuid
from collections import OrderedDict
from pathlib import Path
from queue import Empty, Full, Queue
from urllib.parse import urlsplit

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from robot_contracts.provider import normalize
from robot_contracts.remote import Rejection, identifier, remote_command

from .protocol import action_feedback, feedback, navigation_command, validate_envelope
from .telemetry import Telemetry
from .upstream import close_risk, record_alarm


def encode(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False)


class RcsBridge(Node):
    def __init__(self):
        super().__init__("rcs_bridge")
        self.robot_id = os.getenv("ROBOT_ID", "robot-001")
        self.version = os.getenv("RCS_PROTOCOL_VERSION", "1.0")
        self.command_topic = os.getenv("RCS_COMMAND_TOPIC", f"robots/{self.robot_id}/command")
        self.reply_topic = os.getenv("RCS_REPLY_TOPIC", f"robots/{self.robot_id}/upstream")
        if self.command_topic == self.reply_topic or any(
            char in topic for topic in (self.command_topic, self.reply_topic) for char in "#+"
        ):
            raise ValueError("RCS needs distinct concrete MQTT topics")
        robot_key = hashlib.sha256(self.robot_id.encode()).hexdigest()[:16]
        path = Path(os.getenv("RCS_DATABASE_PATH", f"~/.ros/rcs_bridge_{robot_key}.sqlite3")).expanduser()
        self.db_path = path
        self.db = None
        self.live_requests = OrderedDict()
        self.open_journal()
        self.telemetry = Telemetry(self)
        self.setup_transport()

    def open_journal(self):
        try:
            self.db_path.parent.mkdir(parents=True, exist_ok=True)
            self.db = sqlite3.connect(self.db_path, timeout=0.1)
            self.db.row_factory = sqlite3.Row
            self.init_tables()
        except (OSError, sqlite3.Error):
            self.journal_failed()

    def journal_failed(self):
        if self.db is not None:
            try:
                self.db.close()
            except sqlite3.Error:
                pass
        self.db = None
        self.inflight = None
        self.reopen_at = time.monotonic() + 30
        self.get_logger().error("RCS storage unavailable: live reporting only, command execution disabled")

    def direct(self, command, operation, data):
        if self.client.is_connected():
            self.client.publish(self.reply_topic, self.envelope(command, operation, data), qos=1)

    def init_tables(self):
        self.db.executescript("""
            CREATE TABLE IF NOT EXISTS requests (
                key TEXT PRIMARY KEY, message_id TEXT NOT NULL, body TEXT NOT NULL,
                command TEXT NOT NULL, task_id TEXT NOT NULL, ack TEXT,
                snapshot TEXT, finished INTEGER NOT NULL DEFAULT 0
            );
            CREATE INDEX IF NOT EXISTS requests_task ON requests(task_id);
            CREATE TABLE IF NOT EXISTS remote_sessions (
                session_id TEXT PRIMARY KEY, enter_id TEXT NOT NULL
            );
            CREATE TABLE IF NOT EXISTS risks (
                event_id TEXT PRIMARY KEY, seq INTEGER NOT NULL, body TEXT NOT NULL,
                closed_at INTEGER, reason TEXT
            );
            CREATE TABLE IF NOT EXISTS log_receipts (
                file_id TEXT PRIMARY KEY, checksum TEXT NOT NULL
            );
            CREATE TABLE IF NOT EXISTS outbox (
                id INTEGER PRIMARY KEY, payload TEXT NOT NULL
            );
        """)

    def setup_transport(self):
        self.log_ack = self.create_publisher(String, "/robot/log/upload_ack", 10)
        self.create_subscription(String, "/rcs/upstream", self.on_provider, 100)
        self.closed_pub = self.create_publisher(String, "/rcs/risks/closed", 10)
        self.map_files = {}
        catalog_path = os.getenv("RCS_MAP_FILE_CATALOG")
        if catalog_path:
            self.map_files = load_map_files(Path(catalog_path))
        self.map_report_at = 0.0
        self.last_map_info = None
        self.inbox = Queue(maxsize=256)
        self.command_pub = self.create_publisher(String, "/rcs/mission/command", 10)
        self.create_subscription(String, "/rcs/mission/ack", self.on_ack, 10)
        self.create_subscription(
            String, "/rcs/mission/runtime", self.on_state,
            QoSProfile(depth=32, durability=DurabilityPolicy.TRANSIENT_LOCAL),
        )
        self.client = mqtt.Client(client_id=f"rcs-{self.robot_id}")
        username = os.getenv("RCS_MQTT_USERNAME")
        if username:
            self.client.username_pw_set(username, os.getenv("RCS_MQTT_PASSWORD"))
        ca_file = os.getenv("RCS_MQTT_CA_FILE")
        if ca_file:
            self.client.tls_set(ca_certs=ca_file)
        self.client.on_connect = self.on_connect
        self.client.on_message = self.on_message
        self.inflight = None
        self.retry_at = 0.0
        self.query_offset = 0
        self.client.connect_async(os.getenv("RCS_MQTT_HOST", "127.0.0.1"),
                                  int(os.getenv("RCS_MQTT_PORT", "8883" if ca_file else "1883")))
        self.client.loop_start()
        self.create_timer(0.05, self.pump)
        self.create_timer(1.0, self.report_location)
        self.create_timer(5.0, self.report_health)

    def on_connect(self, client, userdata, flags, reason, properties=None):
        if reason == 0:
            client.subscribe(self.command_topic, qos=1)
        else:
            self.get_logger().error(f"MQTT connection rejected: {reason}")

    def on_message(self, client, userdata, message):
        if message.topic != self.command_topic or message.retain or len(message.payload) > 65536:
            return
        try:
            self.inbox.put_nowait(message.payload)
        except Full:
            self.get_logger().warning("RCS receive queue full; sender must retry without a business ACK")

    def envelope(self, command, operation, data):
        return encode({
            "version": self.version, "message_id": str(uuid.uuid4()),
            "robot_id": self.robot_id, "timestamp": time.time_ns() // 1_000_000,
            "command": command, "operation": operation, "data": data,
        })

    def on_provider(self, message):
        try:
            packet = json.loads(message.data)
            operation = packet["operation"]
            command, data = normalize(operation, packet["data"])
            log_upload = (operation == "file_upload" and data["file_type"] == "log"
                          and data["upload_status"] == "success")
            if self.db is None:
                if not log_upload:
                    self.direct(command, operation, data)
                return
            with self.db:
                if operation == "risk_alarm" and not record_alarm(self.db, data):
                    return
                if log_upload:
                    key = (data["file_id"], data["checksum"])
                    row = self.db.execute("SELECT checksum FROM log_receipts WHERE file_id=?",
                                          key[:1]).fetchone()
                    if row and row[0] != key[1]:
                        raise ValueError("conflicting log checksum")
                    if not row:
                        self.queue_reply(command, operation, data)
                        self.db.execute("INSERT INTO log_receipts VALUES (?,?)", key)
                else:
                    self.queue_reply(command, operation, data)
            if log_upload:
                self.log_ack.publish(String(data=encode({"file_id": key[0], "checksum": key[1]})))
        except sqlite3.Error:
            self.journal_failed()
            if not log_upload:
                self.direct(command, operation, data)
        except (ValueError, TypeError, KeyError, RecursionError, OverflowError) as exc:
            self.get_logger().warning(f"Invalid provider report: {exc}")

    def queue_reply(self, command, operation, data):
        payload = self.envelope(command, operation, data)
        self.db.execute("INSERT INTO outbox(payload) VALUES (?)", (payload,))
        return payload

    def report_location(self):
        pose = self.telemetry.pose()
        if not self.client.is_connected():
            self.last_map_info = None
            return
        self.report("pose", pose)
        info = self.telemetry.map_info(self.map_files)
        if info and (info != self.last_map_info or time.monotonic() >= self.map_report_at):
            self.report("map_info", info)
            self.last_map_info = info
            self.map_report_at = time.monotonic() + 15
        elif not info:
            self.last_map_info = None

    def report_health(self):
        if self.client.is_connected():
            self.report("heartbeat", self.telemetry.heartbeat())
            self.report("device_status", self.telemetry.device_status(fault_if_stale=True))

    def report(self, operation, data):
        if data is not None:
            self.client.publish(self.reply_topic, self.envelope("report", operation, data), qos=0)

    def ack(self, request_id, code=0, error=""):
        data = {"request_id": request_id, "status": "rejected" if code else "accepted",
                "error_code": code}
        if code:
            data["error_message"] = error
        return self.queue_reply("ack", "command_ack", data)

    def receive(self, payload):
        try:
            message = json.loads(payload)
            request_id = identifier(message.get("message_id") if isinstance(message, dict) else None,
                                    "message_id")
        except (ValueError, RecursionError):
            self.get_logger().warning("RCS message has no usable message_id")
            return
        key = "rcs:" + hashlib.sha256(encode([self.robot_id, request_id]).encode()).hexdigest()
        try:
            body = encode(message)
            old = self.db.execute("SELECT body, ack, snapshot, command FROM requests WHERE key=?", (key,)).fetchone()
            if old:
                if old["body"] != body:
                    raise Rejection(1005, "message_id already used for another payload")
                if old["ack"]:
                    self.db.execute("INSERT INTO outbox(payload) VALUES (?)", (old["ack"],))
                if old["snapshot"] and json.loads(old["command"])["command"] != "start_inline":
                    result = json.loads(old["snapshot"]).get("result_payload")
                    if result:
                        self.db.execute("INSERT INTO outbox(payload) VALUES (?)", (result,))
                return
            validate_envelope(message, self.robot_id, self.version)
            command = self.dispatch(message, key)
            task_id = command["mission"]["id"] if command["command"] == "start_inline" else ""
            if task_id and self.task_request(task_id):
                raise Rejection(1005, "task_id already submitted")
            now = time.time_ns() // 1_000_000
            expires = message["timestamp"] + 30000
            if expires <= now or message["timestamp"] > now + 5000:
                raise Rejection(1010, "request timestamp outside the acceptance window")
            command["expires_at_ms"] = min(expires, now + 30000)
            if command["command"] == "remote_inline":
                command["expires_at_ms"] = min(now, message["timestamp"]) + int(
                    command.get("timeout", 2) * 1000)
            if command["expires_at_ms"] <= now:
                raise Rejection(4403, "remote command expired")
            if command["command"] == "remote_inline" and command["operation"] == "enter":
                if not self.db.execute("INSERT OR IGNORE INTO remote_sessions VALUES (?,?)",
                                       (command["session_id"], request_id)).rowcount:
                    raise Rejection(4402, "session_id already used")
            self.db.execute(
                "INSERT INTO requests(key, message_id, body, command, task_id) VALUES (?, ?, ?, ?, ?)",
                (key, request_id, body, encode(command), task_id),
            )
            if command["command"] != "risk_close":
                # Forward in arrival order, including tasks preceding a takeover.
                self.db.commit()
                if command["command"] == "start_inline":
                    self.remember(key, request_id, task_id, message["operation"] == "execute_action")
                self.command_pub.publish(String(data=encode(command)))
            else:
                code, error = close_risk(self.db, message["data"])
                ack = self.ack(request_id)
                result = self.queue_reply("feedback", "risk_close_result", {
                    "request_id": request_id, "event_id": command["event_id"],
                    "result": "failed" if code else "success", "error_code": code,
                    **({"error_message": error} if code else {}),
                })
                self.db.execute("UPDATE requests SET ack=?, snapshot=?, finished=1 WHERE key=?",
                                (ack, encode({"result_payload": result}), key))
                if not code:
                    self.db.commit()
                    self.closed_pub.publish(String(data=encode(message["data"])))
        except Rejection as exc:
            self.ack(request_id, exc.code, str(exc))
        except (ValueError, TypeError, OverflowError, RecursionError):
            self.ack(request_id, 1005, "invalid JSON values")

    def task_request(self, task_id):
        rows = self.db.execute("SELECT key, ack FROM requests WHERE task_id=? ORDER BY rowid DESC",
                               (task_id,))
        return next((row["key"] for row in rows if not row["ack"]
                     or json.loads(row["ack"])["data"]["status"] == "accepted"), None)

    def dispatch(self, message, key):
        category, operation, data = (message.get(name) for name in ("command", "operation", "data"))
        if category == "remote":
            if os.getenv("RCS_REMOTE_ENABLED") != "1":
                raise Rejection(1008, "remote disabled")
            fields = remote_command(operation, data, message["timestamp"], time.time_ns() // 1_000_000)
            return {"command": "remote_inline", "request_id": key, **fields}
        if category == "execute":
            return navigation_command(message, key, self.telemetry.active_map())
        if category == "control" and operation == "risk_close":
            if (type(data.get("close_time")) is not int or not 0 <= data["close_time"] < 2**63
                    or not isinstance(data.get("reason", ""), str)):
                raise Rejection(1005, "invalid closure time or reason")
            return {"command": "risk_close", "event_id": identifier(data.get("event_id"), "event_id")}
        if category == "control":
            if operation not in ("pause", "resume", "cancel", "terminate"):
                raise Rejection(1004, "unsupported control operation")
            command = {"command": "control_inline", "request_id": key, "control_type": operation}
            if operation == "terminate":
                command["chain_id"] = identifier(data.get("chain_id"), "chain_id")
            if operation == "cancel":
                task_id = identifier(data.get("task_id"), "task_id")
                if "action_id" in data or "step_id" in data:
                    raise Rejection(1005, "cancel requires a task_id and applies to the entire task")
                target = self.task_request(task_id)
                if target is None:
                    raise Rejection(4101, "unknown RCS task_id")
                command["target_origin"] = target
            return command
        if category == "config":
            if operation != "map_activate":
                raise Rejection(1004, "unsupported config operation")
            return {
                "command": "confirm_map_inline", "request_id": key,
                "map_id": identifier(data.get("map_id"), "map_id"),
                "map_version_id": identifier(data.get("map_version"), "map_version"),
            }
        raise Rejection(1003, "unsupported command")

    def remember(self, key, request_id, task_id, standalone):
        if not hasattr(self, "live_requests"):
            self.live_requests = OrderedDict()
        self.live_requests[key] = (request_id, None if standalone else task_id)
        if len(self.live_requests) > 512:
            self.live_requests.popitem(last=False)

    def on_ack(self, message):
        try:
            if self.db is not None:
                self.persist_ack(message)
                return
        except sqlite3.Error:
            self.journal_failed()
        data = json.loads(message.data)
        if "remote_event" in data:
            self.direct("feedback", "remote_status", data["remote_event"])
        elif data.get("rcs_run"):
            self.live_feedback(data["rcs_run"])

    def persist_ack(self, message):
        data = json.loads(message.data)
        with self.db:
            if "remote_event" in data:
                self.queue_reply("feedback", "remote_status", data["remote_event"])
                return
            row = self.db.execute("SELECT * FROM requests WHERE key=? AND ack IS NULL",
                                  (data.get("request_id"),)).fetchone()
            if data.get("rcs_run"):
                self.publish_run(data["rcs_run"])
                return
            if not row:
                return
            error = data.get("error") or "mission request rejected"
            codes = {"a mission is already active": 1006, "inline submission expired": 1010,
                     "unknown or stale task_id": 4101}
            code = 0 if data.get("ok") else codes.get(error, 1008)
            if data.get("status") == "unknown":
                code = 1099
            code = data.get("error_code", code)
            self.record_ack(row, code, error)
            command = json.loads(row["command"])
            if command["command"] == "start_inline":
                return
            fields = {"request_id": row["message_id"], "error_code": code,
                      "result": "failed" if code else "success"}
            if code:
                fields["error_message"] = error
            if command["command"] == "remote_inline":
                if command["operation"] == "drive" and not code:
                    self.db.execute("UPDATE requests SET finished=1 WHERE key=?", (row["key"],))
                    return
                fields.pop("result")
                fields.update(session_id=command["session_id"], status="failed" if code else
                              "closed" if command["operation"] == "exit" else "active")
                operation = "remote_status"
            elif command["command"] == "control_inline":
                fields.update(control_type=command["control_type"],
                              robot_status=data.get("robot_status") or
                              self.telemetry.fresh(self.telemetry.robot_status, 5) or "fault")
                operation = "control_result"
            else:
                fields.update(map_operation="map_activate", map_id=command["map_id"],
                              map_version=command["map_version_id"])
                operation = "map_result"
            payload = self.queue_reply("feedback", operation, fields)
            self.db.execute("UPDATE requests SET snapshot=?, finished=1 WHERE key=?",
                            (encode({"result_payload": payload}), row["key"]))

    def record_ack(self, row, code=0, error=""):
        payload = self.ack(row["message_id"], code, error)
        self.db.execute("UPDATE requests SET ack=?, finished=? WHERE key=?",
                        (payload, int(bool(code)), row["key"]))

    def on_state(self, message):
        state = json.loads(message.data)
        if state.get("robot_id") != self.robot_id:
            return
        self.telemetry.work_mode = state.get("work_mode", "auto")
        if state.get("robot_status"):
            self.telemetry.robot_status = (state["robot_status"], time.monotonic())
        run = state.get("run")
        if run:
            try:
                if self.db is not None:
                    with self.db:
                        self.publish_run(run)
                    return
            except sqlite3.Error:
                self.journal_failed()
            self.live_feedback(run)

    def live_feedback(self, run):
        context = self.live_requests.get(run.get("origin_request_id"))
        if not context:
            return
        request_id, task_id = context
        current = dict(feedback(run, task_id))
        if task_id is not None:
            for operation, data in current.items():
                self.direct("feedback", operation, data)
        status = current["task_status"]["status"]
        completed = current["task_progress"]["completed_actions"]
        for data in action_feedback(run, request_id, task_id, status, max(0, completed - 1)):
            self.direct("feedback", "action_feedback", data)

    def publish_run(self, run):
        key = run.get("origin_request_id")
        row = self.db.execute("SELECT * FROM requests WHERE key=? AND finished=0", (key,)).fetchone()
        if not row:
            return
        # Recover only command correlation after a bridge restart. The executor
        # supplies all execution results, action IDs, timings and skip decisions.
        context = self.live_requests.get(key)
        if context is None:
            self.remember(key, row["message_id"], row["task_id"],
                          json.loads(row["body"]).get("operation") == "execute_action")
            context = self.live_requests[key]
        request_id, task_id = context
        previous = json.loads(row["snapshot"]) if row["snapshot"] else {}
        updated_at = run["updated_at"]
        if updated_at <= previous.get("updated_at", ""):
            return
        if not row["ack"]:
            self.record_ack(row)
        current = dict(feedback(run, task_id))
        previous_feedback = previous.get("feedback", {})
        if task_id is not None:
            for operation, data in current.items():
                if previous_feedback.get(operation) != data:
                    self.queue_reply("feedback", operation, data)
        previous_count = previous_feedback.get("task_progress", {}).get("completed_actions", 0)
        status = current["task_status"]["status"]
        last_action = previous.get("action")
        for data in action_feedback(run, request_id, task_id, status, previous_count):
            if data != last_action:
                self.queue_reply("feedback", "action_feedback", data)
            last_action = data
        snapshot = encode({"updated_at": updated_at, "feedback": current, "action": last_action})
        self.db.execute("UPDATE requests SET snapshot=?, finished=? WHERE key=?",
                        (snapshot, int("task_result" in current), row["key"]))

    def pump(self):
        try:
            if self.db is None and time.monotonic() >= self.reopen_at:
                self.open_journal()
            if self.db is not None:
                self.pump_journal()
                return
        except sqlite3.Error:
            self.journal_failed()
        # Do not execute commands without durable replay protection. Never reject
        # the in-flight command whose transaction outcome may be unknown.
        for _ in range(32):
            try:
                msg = json.loads(self.inbox.get_nowait())
                request_id = identifier(msg["message_id"], "message_id")
                if msg.get("robot_id") == self.robot_id:
                    self.direct("ack", "command_ack", {
                        "request_id": request_id, "status": "rejected", "error_code": 1008,
                        "error_message": "command storage unavailable"})
            except Empty:
                break
            except (ValueError, TypeError, KeyError, RecursionError, Rejection):
                continue

    def pump_journal(self):
        for _ in range(32):
            try:
                body = self.inbox.get_nowait()
            except Empty:
                break
            with self.db:
                self.receive(body)
        if time.monotonic() >= self.retry_at:
            self.retry_at = time.monotonic() + 2.0
            for row in self.db.execute("SELECT command FROM requests WHERE ack IS NULL ORDER BY rowid LIMIT 32"):
                self.command_pub.publish(String(data=row["command"]))
            queries = self.db.execute(
                "SELECT rowid, key FROM requests WHERE ack IS NOT NULL AND finished=0 AND rowid>? "
                "ORDER BY rowid LIMIT 32", (self.query_offset,),
            ).fetchall()
            for row in queries:
                self.command_pub.publish(String(data=encode({
                    "command": "query_inline", "request_id": row["key"],
                })))
            self.query_offset = queries[-1]["rowid"] if queries else 0
        if self.inflight:
            row_id, receipt = self.inflight
            if not receipt.is_published():
                return
            with self.db:
                self.db.execute("DELETE FROM outbox WHERE id=?", (row_id,))
            self.inflight = None
        if self.client.is_connected():
            row = self.db.execute("SELECT * FROM outbox ORDER BY id LIMIT 1").fetchone()
            if row:
                receipt = self.client.publish(self.reply_topic, row["payload"], qos=1)
                if receipt.rc == mqtt.MQTT_ERR_SUCCESS:
                    self.inflight = (row["id"], receipt)

    def destroy_node(self):
        self.client.disconnect()
        self.client.loop_stop()
        if self.db is not None:
            self.db.close()
        return super().destroy_node()


def load_map_files(path):
    catalog = {}
    for item in json.loads(path.read_text(encoding="utf-8")):
        key = (identifier(item["map_id"], "map_id"), identifier(item["map_version"], "map_version"))
        files = []
        for value in item["files"]:
            entry = {field: identifier(value[field], field, 4096 if field == "file_url" else 256)
                     for field in ("file_id", "file_name", "file_type", "file_url")}
            url = urlsplit(entry["file_url"])
            if url.scheme not in ("https", "http") or not url.hostname or url.username is not None:
                raise ValueError("map file_url must be an HTTP(S) URL without credentials")
            if entry["file_type"] not in ("map_image", "map_metadata", "point_cloud", "topology"):
                raise ValueError("unsupported map file_type")
            files.append(entry)
        catalog[key] = files
    return catalog


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = RcsBridge()
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
