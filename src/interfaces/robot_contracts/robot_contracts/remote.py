"""Validation shared by the command gateway and the robot executor."""
import math


class Rejection(ValueError):
    def __init__(self, code, message):
        super().__init__(message)
        self.code = code


def identifier(value, field, limit=128):
    if not isinstance(value, str) or not value or value != value.strip() or len(value) > limit:
        raise Rejection(1005, f"{field} is invalid")
    return value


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
