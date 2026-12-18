"""Run durable business operations on the ROS nodes owning the resources."""
import json
import math
import os
import time
from pathlib import Path

from std_msgs.msg import String

from .data_paths import setting
from .management_operations import MAP_COMMANDS, ROUTE_COMMANDS, OperationJournal


class ManagementWorker:
    """One worker per existing resource owner; claim before executing."""

    def __init__(self, node, kind):
        self.node, self.kind = node, kind
        self.robot_id = setting("ROBOT_ID", os.environ.get("ROBOT_ID", "robot-001"))
        self.journal = OperationJournal()
        self.current = None
        self.internal = False
        self.last_message = ""
        self.journal.recover(self.robot_id, kind)
        self.stop_state = None
        self.stop_seen = 0
        if kind == "map":
            node.create_subscription(String, "/safety/software_stop/state", self.on_stop, 10)
        self.cursor = self.journal.worker_cursor(self.robot_id, kind)
        self.timer = node.create_timer(0.5, self.tick)

    def on_stop(self, message):
        try:
            state = json.loads(message.data)
            if isinstance(state, dict):
                self.stop_state, self.stop_seen = state, time.monotonic()
        except (ValueError, TypeError):
            pass

    def require_stopped(self):
        state = self.stop_state or {}
        if (time.monotonic() - self.stop_seen > 3 or state.get("active") is not True
                or state.get("durable") is not True or state.get("result") != "confirmed"):
            raise ValueError("Map switching requires a fresh confirmed durable software stop; request_stop first")

    def busy(self):
        return not self.internal and self.journal.active(self.robot_id)

    def complete(self, ok, message, result=None, unknown=False):
        if not self.current:
            return
        oid = self.current
        self.current = None
        self.journal.update(self.robot_id, oid, "unknown" if unknown else "succeeded" if ok else "failed", message, result)

    def safe_paths(self, parameters):
        roots = ([self.node.maps_folder, self.node.routs_folder] if self.kind == "map"
                 else [self.node.routes_root])
        for root in roots:
            path = Path(root).absolute()
            if any(p.is_symlink() for p in (path, *path.parents)):
                raise ValueError("Managed storage root cannot contain symbolic links")
        if self.kind == "map":
            for root in roots:
                for group in [parameters[k] for k in ("group", "group_old", "group_new") if k in parameters]:
                    directory = Path(root) / group
                    if directory.is_symlink():
                        raise ValueError("Map group cannot be a symbolic link")
                    for name in [parameters[k] for k in ("map", "map_old", "map_new") if k in parameters]:
                        for suffix in ("", ".yaml", ".pgm", ".png", "_ros.yaml"):
                            if (directory / (name + suffix)).is_symlink():
                                raise ValueError("Map asset cannot be a symbolic link")
        else:
            directory = self.node._map_dir()
            candidates = [directory, self.node._active_file()]
            candidates += [directory / (parameters[k].removesuffix(".csv") + ".csv") for k in ("route", "route_old", "route_new") if k in parameters]
            if any(p.is_symlink() for p in candidates):
                raise ValueError("Route asset cannot be a symbolic link")
            if "route_new" in parameters and (directory / (parameters["route_new"].removesuffix(".csv") + ".csv")).exists():
                raise ValueError("Target route already exists")

    def sync_map_events(self):
        if self.kind != "route":
            return
        for cursor, op in self.journal.events(self.robot_id, self.cursor):
            if op["kind"] == "map" and op["status"] == "succeeded":
                action, parameters = op["request"]["action"], op["request"]["parameters"]
                self.internal = True
                try:
                    if action in {"rename", "delete", "delete_group"}:
                        ok = self.node._on_operation(String(data=MAP_COMMANDS[action] + "/" + json.dumps(parameters)))
                        if not ok:
                            return
                    elif action == "rename_group":
                        for key, identity in self.node.map_identities.items():
                            if identity.get("group") == parameters["group_old"]:
                                identity["group"] = parameters["group_new"]
                        self.node._save_map_identities()
                finally:
                    self.internal = False
            self.cursor = cursor
            self.journal.worker_cursor(self.robot_id, self.kind, cursor)

    def tick(self):
        self.sync_map_events()
        if self.current:
            return
        # Existing browser operations may still be in progress.
        if self.kind == "map" and (self.node._save_map_busy or self.node._map_switch_pending):
            return
        for oid in self.journal.pending(self.robot_id, self.kind):
            operation = self.journal.claim(self.robot_id, oid, self.kind)
            if not operation:
                return
            self.current = oid
            self.last_message = ""
            self.internal = True
            try:
                body = operation["request"]
                parameters = dict(body["parameters"])
                self.safe_paths(parameters)
                if self.kind == "map":
                    if body["action"] in {"switch", "switch_project"}:
                        self.require_stopped()
                    self.node.dict_cmd = parameters
                    method = getattr(self.node, MAP_COMMANDS[body["action"]] + "_func")
                    ok = method()
                    # Async methods complete only in actual ROS service callbacks.
                    if self.current and not (self.node._save_map_busy or self.node._map_switch_pending):
                        self.complete(bool(ok), self.last_message or "Map operation finished",
                                      {"scope": "2d_map_only"} if body["action"].startswith("switch") else {})
                else:
                    if (parameters.pop("map_id"), parameters.pop("map_version_id")) != (self.node.map_key, self.node.map_key):
                        raise ValueError("Active map changed; reload before editing routes")
                    if body["action"] == "replace":
                        parameters["waypoints"] = [
                            [p["x"], p["y"], 0, 0, 0, math.sin(p["yaw"] / 2), math.cos(p["yaw"] / 2),
                             0, p.get("wait_seconds", 0) // 3600, (p.get("wait_seconds", 0) % 3600) // 60]
                            for p in parameters["waypoints"]
                        ]
                    parameters.update(group=self.node.map_group, map=self.node.map_name)
                    ok = self.node._on_operation(String(data=ROUTE_COMMANDS[body["action"]] + "/" + json.dumps(parameters)))
                    self.complete(bool(ok), self.last_message or "Route operation finished",
                                  {"map_id": self.node.map_key, "map_version_id": self.node.map_key,
                                   "waypoint_count": len(self.node.waypoints)})
            except Exception as error:
                self.complete(False, str(error))
            finally:
                self.internal = False
            return
