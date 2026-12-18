"""Durable business operations shared by HTTP and local ROS workers.

The claim is committed before invoking a side effect. Interrupted work is never
re-executed: an operator must reconcile UNKNOWN against robot/file state.
"""
import hashlib
import json
import math
import re
import sqlite3
import time
import uuid
from contextlib import contextmanager
from datetime import datetime, timezone
from pathlib import Path

from .data_paths import data_directory, setting

NAME = re.compile(r"^[A-Za-z0-9][A-Za-z0-9 _.-]{0,63}$")
MAP_ACTIONS = {
    "save": {"group", "map"}, "switch": {"group", "map"},
    "switch_project": {"map"}, "create_group": {"group"},
    "rename": {"group", "map_old", "map_new"}, "delete": {"group", "map"},
    "rename_group": {"group_old", "group_new"}, "delete_group": {"group"},
}
ROUTE_ACTIONS = {
    "replace": {"waypoints"}, "clear": set(), "save": {"route"},
    "load": {"route"}, "rename": {"route_old", "route_new"}, "delete": {"route"},
}
MAP_COMMANDS = {
    "save": "save_map", "switch": "change_map", "switch_project": "change_project_map",
    "rename": "rename_map", "delete": "delete_map",
    "create_group": "create_group", "rename_group": "rename_group", "delete_group": "delete_group",
}
ROUTE_COMMANDS = {
    "replace": "replace_route", "clear": "clear_route", "save": "save_route",
    "load": "edit_route", "rename": "rename_route", "delete": "delete_route",
}
TERMINAL = {"succeeded", "failed", "unknown"}


def now():
    return datetime.now(timezone.utc).isoformat()


def journal_path():
    return setting("OPERATIONS_DB", str(Path(data_directory()) / "operations.sqlite3"))


def validate_operation(kind, body):
    """Validate a business DTO before it reaches a ROS worker."""
    if not isinstance(body, dict) or set(body) != {"action", "parameters"}:
        raise ValueError("Expected exactly action and parameters")
    action, parameters = body["action"], body["parameters"]
    actions = MAP_ACTIONS if kind == "map" else ROUTE_ACTIONS
    if not isinstance(action, str) or action not in actions or not isinstance(parameters, dict):
        raise ValueError("Unsupported action or parameters")
    fields = set(actions[action])
    if kind == "route":
        fields |= {"map_id", "map_version_id"}
    if set(parameters) != fields:
        raise ValueError("Required parameter fields: " + ", ".join(sorted(fields)))
    for key, value in parameters.items():
        if key == "waypoints":
            if not isinstance(value, list) or len(value) > 200:
                raise ValueError("waypoints must contain at most 200 points")
            for point in value:
                if (not isinstance(point, dict) or set(point) - {"x", "y", "yaw", "wait_seconds"}
                        or not {"x", "y", "yaw"} <= set(point)):
                    raise ValueError("Each waypoint needs x, y, yaw and optional wait_seconds")
                if any(isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
                       for v in point.values()):
                    raise ValueError("Waypoint values must be finite numbers")
                if not -math.pi <= point["yaw"] <= math.pi:
                    raise ValueError("yaw must be in [-pi, pi]")
                # Legacy route files store wait hours/minutes; avoid silent truncation.
                wait = point.get("wait_seconds", 0)
                if not 0 <= wait <= 86340 or wait % 60:
                    raise ValueError("wait_seconds must be whole minutes between 0 and 86340")
        elif key in {"route", "route_old", "route_new"} and isinstance(value, str) and value.endswith(".csv"):
            raise ValueError("Route names must omit the .csv suffix")
        elif key in {"map_id", "map_version_id"}:
            if not isinstance(value, str) or not re.fullmatch(r"[0-9a-f]{12}", value):
                raise ValueError(key + " must be a 12-character map content identity")
        elif not isinstance(value, str) or not NAME.fullmatch(value) or value in {".", ".."}:
            raise ValueError(key + " must be a safe name of 1–64 characters")
    return {"action": action, "parameters": parameters}


class OperationJournal:
    """Separate versioned database; no change to existing platform DB schema."""

    def __init__(self, path=None):
        self.path = str(Path(path or journal_path()).expanduser())
        Path(self.path).parent.mkdir(parents=True, exist_ok=True, mode=0o700)
        with self.connect() as db:
            version = db.execute("PRAGMA user_version").fetchone()[0]
            if version > 1:
                raise RuntimeError("Operations database is newer than this build")
            db.executescript("""
                CREATE TABLE IF NOT EXISTS operations (
                    operation_id TEXT PRIMARY KEY, robot_id TEXT NOT NULL,
                    idempotency_key TEXT NOT NULL, body_hash TEXT NOT NULL,
                    kind TEXT NOT NULL, body_json TEXT NOT NULL, actor TEXT NOT NULL,
                    request_id TEXT NOT NULL, status TEXT NOT NULL,
                    phase TEXT NOT NULL, message TEXT NOT NULL,
                    result_json TEXT NOT NULL, created_at TEXT NOT NULL,
                    updated_at TEXT NOT NULL, deadline REAL NOT NULL,
                    UNIQUE(robot_id, idempotency_key)
                );
                CREATE TABLE IF NOT EXISTS operation_events (
                    id INTEGER PRIMARY KEY AUTOINCREMENT, robot_id TEXT NOT NULL,
                    payload_json TEXT NOT NULL
                );
                CREATE TABLE IF NOT EXISTS worker_cursors (
                    robot_id TEXT NOT NULL, worker TEXT NOT NULL, cursor INTEGER NOT NULL,
                    PRIMARY KEY(robot_id,worker)
                );
                CREATE INDEX IF NOT EXISTS operation_events_robot ON operation_events(robot_id,id);
                PRAGMA user_version=1;
            """)
        Path(self.path).chmod(0o600)

    @contextmanager
    def connect(self):
        db = sqlite3.connect(self.path, timeout=5)
        db.row_factory = sqlite3.Row
        try:
            yield db
            db.commit()
        except Exception:
            db.rollback()
            raise
        finally:
            db.close()

    @staticmethod
    def payload(row):
        if row is None:
            return None
        item = dict(row)
        for key in ("idempotency_key", "body_hash", "deadline"):
            item.pop(key)
        item["request"] = json.loads(item.pop("body_json"))
        item["result"] = json.loads(item.pop("result_json"))
        return item

    def _event(self, db, operation_id):
        row = db.execute("SELECT * FROM operations WHERE operation_id=?", (operation_id,)).fetchone()
        db.execute("INSERT INTO operation_events(robot_id,payload_json) VALUES (?,?)",
                   (row["robot_id"], json.dumps(self.payload(row), allow_nan=False)))
        # Bounded replay per robot. Operations themselves retain idempotency records.
        db.execute("DELETE FROM operation_events WHERE robot_id=? AND id < COALESCE("
                   "(SELECT id FROM operation_events WHERE robot_id=? ORDER BY id DESC LIMIT 1 OFFSET 9999),0)",
                   (row["robot_id"], row["robot_id"]))

    def reserve(self, robot_id, kind, body, key, actor, request_id):
        if not isinstance(key, str) or not 8 <= len(key) <= 128:
            raise ValueError("Idempotency-Key must contain 8–128 characters")
        encoded = json.dumps(body, sort_keys=True, separators=(",", ":"), allow_nan=False)
        digest = hashlib.sha256((kind + ":" + encoded).encode()).hexdigest()
        with self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            row = db.execute("SELECT * FROM operations WHERE robot_id=? AND idempotency_key=?",
                             (robot_id, key)).fetchone()
            if row:
                if row["body_hash"] != digest:
                    raise ValueError("Idempotency-Key already belongs to a different operation")
                return self.payload(row), False
            oid, timestamp = str(uuid.uuid4()), now()
            db.execute("INSERT INTO operations VALUES (?,?,?,?,?,?,?,?,?,?,?,?,?,?,?)",
                       (oid, robot_id, key, digest, kind, encoded, actor, request_id,
                        "queued", "queued", "Waiting for robot worker", "{}", timestamp, timestamp, time.time() + 30))
            self._event(db, oid)
            return self.payload(db.execute("SELECT * FROM operations WHERE operation_id=?", (oid,)).fetchone()), True

    def get(self, robot_id, operation_id):
        self.expire(robot_id)
        with self.connect() as db:
            return self.payload(db.execute("SELECT * FROM operations WHERE robot_id=? AND operation_id=?",
                                           (robot_id, operation_id)).fetchone())

    def claim(self, robot_id, operation_id, kind):
        with self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            row = db.execute("SELECT * FROM operations WHERE robot_id=? AND operation_id=? AND kind=?",
                             (robot_id, operation_id, kind)).fetchone()
            if not row or row["status"] != "queued" or row["deadline"] < time.time():
                return None
            # Map switch/save and route edits must never execute concurrently.
            if db.execute("SELECT 1 FROM operations WHERE robot_id=? AND status IN ('running','unknown') AND kind != 'software_stop' LIMIT 1",
                          (robot_id,)).fetchone() and kind != 'software_stop':
                return None
            db.execute("UPDATE operations SET status='running',phase='executing',updated_at=?,deadline=? WHERE operation_id=?",
                       (now(), time.time() + 300, operation_id))
            self._event(db, operation_id)
            return self.payload(db.execute("SELECT * FROM operations WHERE operation_id=?", (operation_id,)).fetchone())

    def update(self, robot_id, operation_id, status, message, result=None, phase=None):
        if status not in TERMINAL | {"running"}:
            raise ValueError("Invalid operation status")
        with self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            row = db.execute("SELECT status FROM operations WHERE robot_id=? AND operation_id=?",
                             (robot_id, operation_id)).fetchone()
            if not row or row["status"] in {"succeeded", "failed"} or (row["status"] == "unknown" and status == "running"):
                return
            db.execute("UPDATE operations SET status=?,phase=?,message=?,result_json=?,updated_at=? WHERE operation_id=?",
                       (status, phase or status, str(message)[:2000], json.dumps(result or {}, allow_nan=False), now(), operation_id))
            self._event(db, operation_id)

    def expire(self, robot_id):
        with self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            rows = db.execute("SELECT operation_id,status FROM operations WHERE robot_id=? AND status IN ('queued','running') AND deadline<?",
                              (robot_id, time.time())).fetchall()
            for row in rows:
                status = "failed" if row["status"] == "queued" else "unknown"
                db.execute("UPDATE operations SET status=?,phase=?,message=?,updated_at=? WHERE operation_id=?",
                           (status, status, "Worker deadline elapsed; reconcile robot state before a new operation", now(), row["operation_id"]))
                self._event(db, row["operation_id"])

    def recover(self, robot_id, kind):
        """Only the restarting worker's in-flight operations become unknown."""
        with self.connect() as db:
            ids = [r[0] for r in db.execute("SELECT operation_id FROM operations WHERE robot_id=? AND kind=? AND status='running'", (robot_id, kind))]
        for oid in ids:
            self.update(robot_id, oid, "unknown", "Worker restarted; reconcile before any replacement command")

    def pending(self, robot_id, kind=None):
        self.expire(robot_id)
        with self.connect() as db:
            rows = db.execute("SELECT operation_id FROM operations WHERE robot_id=? AND status='queued' AND (? IS NULL OR kind=?) ORDER BY created_at",
                              (robot_id, kind, kind)).fetchall()
            return [r[0] for r in rows]

    def events(self, robot_id, after):
        self.expire(robot_id)
        with self.connect() as db:
            return [(r["id"], json.loads(r["payload_json"])) for r in db.execute(
                "SELECT id,payload_json FROM operation_events WHERE robot_id=? AND id>? ORDER BY id LIMIT 200", (robot_id, after))]

    def active(self, robot_id):
        with self.connect() as db:
            return db.execute("SELECT 1 FROM operations WHERE robot_id=? AND status IN ('running','unknown') AND kind != 'software_stop' LIMIT 1", (robot_id,)).fetchone() is not None

    def reconcile(self, robot_id, operation_id, note, actor):
        with self.connect() as db:
            db.execute("BEGIN IMMEDIATE")
            changed = db.execute("UPDATE operations SET status='failed',phase='reconciled',message=?,updated_at=? WHERE robot_id=? AND operation_id=? AND status='unknown'",
                                 (f"Reconciled by {actor}: {note}", now(), robot_id, operation_id)).rowcount
            if not changed:
                raise ValueError("Only unknown operations can be reconciled")
            self._event(db, operation_id)
        return self.get(robot_id, operation_id)

    def worker_cursor(self, robot_id, worker, cursor=None):
        with self.connect() as db:
            if cursor is not None:
                db.execute("INSERT INTO worker_cursors VALUES (?,?,?) ON CONFLICT(robot_id,worker) DO UPDATE SET cursor=excluded.cursor", (robot_id, worker, cursor))
            row = db.execute("SELECT cursor FROM worker_cursors WHERE robot_id=? AND worker=?", (robot_id, worker)).fetchone()
            return row[0] if row else 0
