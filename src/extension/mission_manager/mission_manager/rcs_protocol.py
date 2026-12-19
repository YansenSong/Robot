"""Translate RCS v1 navigation tasks and mission snapshots."""

import math
from datetime import datetime


class Rejection(ValueError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def identifier(value, field, limit=128):
    if not isinstance(value, str) or not value or value != value.strip() or len(value) > limit:
        raise Rejection(1005, f"{field} is invalid")
    return value


def validate_envelope(message, robot_id, version):
    if message.get("robot_id") != robot_id:
        raise Rejection(1007, "robot_id does not match")
    if message.get("version") != version:
        raise Rejection(1002, "unsupported protocol version")
    if type(message.get("timestamp")) is not int or message["timestamp"] < 0:
        raise Rejection(1005, "timestamp must be Unix milliseconds")
    if not isinstance(message.get("data"), dict):
        raise Rejection(1005, "data must be an object")


def navigation_command(message, key, active_map):
    task = message["data"]
    operation = message.get("operation")
    standalone = operation == "execute_action"
    if operation not in ("execute_task", "execute_action"):
        raise Rejection(1004, "unsupported execute operation")
    task_id = key if standalone else identifier(task.get("task_id"), "task_id", 100)
    if not standalone and task.get("task_type") not in ("inspection", "quick_inspection", "inventory", "quick_inventory", "guide"):
        raise Rejection(1005, "unsupported task_type")
    if type(task.get("priority")) is not int or not 1 <= task["priority"] <= 5:
        raise Rejection(1005, "priority must be between 1 and 5")
    actions = [task] if standalone else task.get("actions")
    if not isinstance(actions, list) or not 1 <= len(actions) <= 200:
        raise Rejection(1005, "actions must contain 1 to 200 items")
    steps = [navigation_step(action) for action in actions]
    if len({step["id"] for step in steps}) != len(steps):
        raise Rejection(1005, "action_id must be unique within a task")
    map_fields = (task.get("map_id"), task.get("map_version"))
    if standalone and steps[0]["type"] == "wait" and map_fields == (None, None):
        map_fields = (active_map.get("map_id"), active_map.get("map_version"))
        if not all(map_fields):
            raise Rejection(1008, "verified active map is unavailable")
    for action, step in zip(actions, steps):
        if action.get("on_failure") == "skip":
            if standalone:
                raise Rejection(1005, "skip requires a composite task")
            step["on_failure"] = "skip"
    return {
        "priority": task["priority"],
        "chain_id": identifier(task["chain_id"], "chain_id") if "chain_id" in task else None,
        "command": "start_inline",
        "request_id": key,
        "origin_request_id": key,
        "mission": {
            "id": task_id,
            "name": identifier(task.get("task_name", task_id), "task_name", 120),
            "map_id": identifier(map_fields[0], "map_id"),
            "map_version_id": identifier(map_fields[1], "map_version"),
            "steps": steps,
        },
    }


def navigation_step(action):
    if not isinstance(action, dict) or not isinstance(action.get("params"), dict):
        raise Rejection(1005, "each action must contain params")
    kind = action.get("action_type")
    params = action["params"]
    action_id = identifier(action.get("action_id"), "action_id")
    if action.get("on_failure", "stop") not in ("stop", "skip"):
        raise Rejection(1005, "invalid on_failure")
    if kind == "wait":
        duration = params.get("duration")
        if params.get("mode") != "duration" or type(duration) is not int or not 1 <= duration <= 86400:
            raise Rejection(1005, "wait requires duration mode and 1 to 86400 seconds")
        timeout = action.get("timeout_ms", duration * 1000)
        if type(timeout) is not int or timeout < duration * 1000:
            raise Rejection(1005, "wait timeout_ms must cover its duration")
        return {"id": action_id, "type": "wait", "seconds": duration}
    if kind != "navigate":
        raise Rejection(4201, "unsupported action_type")
    if "max_speed" in params:
        raise Rejection(1005, "navigate supports on_failure=stop and the local speed profile")
    timeout = action.get("timeout_ms", 600000)
    if type(timeout) is not int or not 1 <= timeout <= 600000:
        raise Rejection(1005, "timeout_ms must be between 1 and 600000")
    pose = params.get("pose")
    if not isinstance(pose, dict):
        raise Rejection(1005, "pose must be an object")
    x, y, yaw = (pose.get(field) for field in ("x", "y", "yaw"))
    if not all(type(value) in (float, int) and math.isfinite(value) for value in (x, y, yaw)):
        raise Rejection(1005, "pose x, y and yaw must be finite numbers")
    return {
        "id": action_id,
        "type": "waypoint",
        "waypoint_id": params.get("poi_id"),
        "timeout_ms": timeout,
        "pose": {"x": x, "y": y, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)},
    }


def feedback(run, task_id):
    status = run["status"].lower()
    status = {"succeeded": "completed", "preempted": "paused"}.get(status, status)
    reason = run.get("reason", "")
    steps = run["steps"]
    completed = len(steps) if status == "completed" else run["step_index"]
    terminal = status in ("completed", "failed", "cancelled")
    common = {"task_id": task_id}
    yield "task_status", {**common, "status": status, "reason": reason}
    yield "task_progress", {
        **common,
        "current_action_id": None if terminal else steps[completed]["id"],
        "completed_actions": completed,
        "total_actions": len(steps),
        "progress": 100 * completed / len(steps),
    }
    if terminal:
        code = 4103 if status == "failed" else 0
        yield "task_result", {
            **common,
            "result": "success" if status == "completed" else status,
            "start_time": unix_ms(run["started_at"]),
            "end_time": unix_ms(run["ended_at"]),
            "error_code": code,
            **({"error_message": reason or "task failed"} if code else {}),
        }


def action_feedback(run, request_id, task_id, status, previously_completed):
    steps = run["steps"]
    completed = len(steps) if status == "completed" else run["step_index"]
    skipped = {event["step_index"] for event in run.get("events", [])
               if event.get("reason") in ("step skipped by operator", "step skipped on failure")}
    states = [(index, "skipped" if index in skipped else "completed")
              for index in range(previously_completed, completed)]
    if completed < len(steps):
        states.append((completed, status))
    for index, state in states:
        step = steps[index]
        reason = run.get("reason") or "action failed"
        code = (4202 if reason.endswith("timed out") else 4203) if state == "failed" else 0
        yield {
            "request_id": request_id,
            **({"task_id": task_id} if task_id is not None else {}),
            "action_id": step["id"],
            "action_type": "navigate" if step["type"] == "waypoint" else step["type"],
            "status": state,
            "error_code": code,
            **({"error_message": reason} if code else {}),
        }


def unix_ms(value):
    return int(datetime.fromisoformat(value.replace("Z", "+00:00")).timestamp() * 1000)


def remote_command(operation, data, timestamp, now):
    session = identifier(data.get("session_id"), "session_id")
    if operation not in ("enter", "drive", "exit"):
        raise Rejection(1004, "invalid remote operation")
    command = {"operation": operation, "session_id": session}
    if operation == "drive":
        seq = data.get("seq")
        if type(seq) is not int or seq < 0:
            raise Rejection(4404, "invalid sequence")
        timeout, linear, angular = (data.get(k) for k in ("timeout", "linear_velocity", "angular_velocity"))
        if (not all(type(v) in (int, float) and math.isfinite(v) for v in (timeout, linear, angular))
                or not 0 < timeout <= 1 or abs(linear) > 0.5 or abs(angular) > 1):
            raise Rejection(1005, "invalid remote velocity or timeout")
        if timestamp > now + 100 or timestamp + int(timeout * 1000) <= now:
            raise Rejection(4403, "expired remote drive")
        command.update(seq=seq, timeout=timeout, linear_velocity=linear, angular_velocity=angular)
    return command
