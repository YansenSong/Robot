"""Provider-facing ROS payloads. Only the bridge owns the MQTT envelope."""
import json
import math

# Required data fields grouped by type. Preserve provider-specific optional fields.
SCHEMAS = {
    "perception_result": ("report", "result_id target_type check_type judgment", "sample_time",
                          "expected_result observed_result"),
    "sensor_data": ("report", "sensor_id sensor_type unit", "sample_time", ""),
    "file_upload": ("report", "file_id file_name file_type upload_status", "file_size error_code", ""),
    "risk_alarm": ("event", "event_id risk_level config_version risk_description",
                   "event_seq risk_code response_level occur_time", "location"),
    "device_alarm": ("event", "event_id module_id fault_level error_message", "error_code occur_time", ""),
    "risk_recheck": ("event", "event_id recheck_id task_id action_id config_version judgment", "sample_time", ""),
    "risk_config_result": ("feedback", "request_id config_version result", "error_code", ""),
    "action_feedback": ("feedback", "request_id action_id action_type status", "error_code", ""),
    "voice_request": ("request", "request_id session_id question", "", ""),
    "business_query": ("request", "request_id session_id query_content", "", ""),
    "task_request": ("request", "request_id session_id task_content", "", ""),
}


def normalize(operation, raw):
    if not isinstance(operation, str) or operation not in SCHEMAS or not isinstance(raw, dict):
        raise ValueError("invalid upstream operation or data")
    command, strings, integers, objects = SCHEMAS[operation]
    data = raw.copy()
    if operation in ("perception_result", "sensor_data") and "poi_id" in data:
        data.setdefault("point_id", data.pop("poi_id"))
    if operation == "sensor_data":
        if type(data.get("valid")) is not bool:
            raise ValueError("missing valid")
        value = data.get("value")
        if data["valid"] and (type(value) not in (int, float) or not math.isfinite(value)):
            raise ValueError("missing sensor value")
    if operation == "file_upload":
        if data.get("upload_status") == "success":
            strings += " file_url checksum"
            if data.get("error_code") != 0:
                raise ValueError("successful upload cannot have an error")
        elif data.get("upload_status") == "uploading" and data.get("error_code") == 0:
            pass
        elif data.get("upload_status") != "failed" or not data.get("error_code"):
            raise ValueError("invalid upload result")
    if operation == "device_alarm" and (not data.get("error_code") or
            data.get("fault_level") not in ("warning", "error", "critical")):
        raise ValueError("invalid alarm")
    if operation == "risk_alarm" and (type(data.get("closure_required")) is not bool
                                      or data.get("event_seq", 0) == 0):
        raise ValueError("invalid risk alarm")
    if operation == "risk_alarm" and isinstance(data.get("location"), dict):
        location = data["location"]
        if "pose" in location and not location.get("frame_id"):
            raise ValueError("pose requires frame_id")
    if operation == "risk_recheck" and not (data.get("sensor_id") or data.get("result_id")):
        raise ValueError("recheck requires result_id or sensor_id")
    if operation == "risk_config_result" and data.get("result") != ("failed" if data.get("error_code") else "success"):
        raise ValueError("invalid risk configuration result")
    if operation == "action_feedback" and data.get("status") not in (
            "pending", "running", "paused", "completed", "failed", "cancelled", "skipped"):
        raise ValueError("invalid action status")
    if data.get("error_code"):
        strings += " error_message"
    if "judgment" in data and data["judgment"] not in ("normal", "abnormal", "unknown"):
        raise ValueError("invalid judgment")
    for fields, kind in ((strings, str), (integers, int), (objects, dict)):
        for key in fields.split():
            value = data.get(key)
            if type(value) is not kind or (kind is str and not value.strip()) or (kind is int and value < 0):
                raise ValueError("invalid " + key)
    if operation == "perception_result":
        fields = {"existence": ("exists", bool), "state": ("state", str),
                  "count": ("count", int), "compliance": ("compliant", bool)}
        if data["check_type"] not in fields:
            raise ValueError("unknown check_type")
        key, kind = fields[data["check_type"]]
        for name in ("expected_result", "observed_result"):
            result = data[name]
            if name == "observed_result" and key in result and result[key] is None:
                continue
            if type(result.get(key)) is not kind:
                raise ValueError(f"invalid {name}.{key}")
    json.dumps(data, allow_nan=False)
    return command, data


def record_alarm(db, data):
    event = data["event_id"]
    row = db.execute("SELECT seq,closed_at,body FROM risks WHERE event_id=?", (event,)).fetchone()
    body = json.dumps(data, sort_keys=True)
    if row:
        if row[1] is not None or data["event_seq"] < row[0]:
            return False
        if data["event_seq"] == row[0]:
            if row[2] != body:
                raise ValueError("conflicting event_seq")
            return False
    db.execute("INSERT OR REPLACE INTO risks(event_id,seq,body) VALUES(?,?,?)",
               (event, data["event_seq"], body))
    return True


def close_risk(db, data):
    event = data["event_id"]
    row = db.execute("SELECT body,closed_at FROM risks WHERE event_id=?", (event,)).fetchone()
    if not row:
        return 5301, "unknown event_id"
    if not json.loads(row[0])["closure_required"]:
        return 5302, "closure not required"
    if row[1] is None:
        db.execute("UPDATE risks SET closed_at=?,reason=? WHERE event_id=?",
                   (data["close_time"], data.get("reason", ""), event))
    return 0, ""
