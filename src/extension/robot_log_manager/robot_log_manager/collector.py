"""Reduce ROS business events and MissionStore rows to allowlisted fields."""
import hashlib
import json
import math
import re
from contextlib import closing
from urllib.parse import urlsplit

from robot_contracts.provider import normalize

IDS = "chain_id task_id run_id action_id event_id"
FIELDS = {
    "perception_result": "result_id target_type check_type judgment point_id confidence file_id",
    "sensor_data": "sensor_id sensor_type unit value valid point_id result_id",
    "file_upload": "file_id file_name file_type file_size checksum upload_status",
    "risk_alarm": "event_seq risk_level risk_code response_level config_version closure_required result_id",
    "risk_recheck": "recheck_id judgment result_id sensor_id config_version",
    "risk_closed": "close_time",
    "device_alarm": "module_id fault_level",
    "risk_config_result": "config_version result",
    "action_feedback": "action_type status",
    "inspection_result": "action_run_id outcome source_mode result_id",
    "config_changed": "config_version previous_version operator_id config_key",
    "task_rejected": "priority",
}


def pick(data, names):
    result = {}
    for key in names.split():
        value = data.get(key)
        if type(value) in (bool, int, float) and math.isfinite(value):
            result[key] = value
        elif isinstance(value, str) and re.fullmatch(r"[\w. :%°℃/+-]{1,160}", value):
            if not re.search(r"(?i)bearer |://|password|token|secret|base64", value):
                result[key] = value
    return result


def clean_url(value):
    url = urlsplit(value)
    if (url.scheme != "https" or not url.hostname or url.username is not None
            or len(url.path) > 1024 or len(url.netloc) > 255):
        raise ValueError("unsafe reference")
    return url._replace(query="", fragment="").geturl()


def record(group, event, module, data, refs=None, level="INFO", stamp=None, source=None):
    fields = pick(refs or {}, IDS)
    fields = {k: v for k, v in fields.items() if isinstance(v, str)}
    if type((refs or {}).get("error_code")) is int:
        fields["error_code"] = refs["error_code"]
    if source:
        fields["source_event_id"] = source
    return group, dict(event=event, module=module, level=level, timestamp=stamp, data=data, **fields)


def business(packet, topic):
    if topic == "closed":
        op, raw = "risk_closed", packet
        if not isinstance(raw.get("event_id"), str):
            raise ValueError("missing risk")
    elif topic == "internal":
        op = packet["event"]
        if op not in ("config_changed", "task_rejected"):
            raise ValueError("unknown event")
        raw = {**packet["data"], **pick(packet, IDS + " error_code")}
    else:
        op = packet["operation"]
        if op not in FIELDS:
            raise ValueError("unsupported operation")
        if op == "file_upload" and packet["data"].get("file_type") == "log":
            return
        _, raw = normalize(op, packet["data"])
    data = pick(raw, FIELDS[op])
    if op == "perception_result":
        for field in ("observed_result", "expected_result"):
            data[field] = pick(raw[field], "exists count state compliant")
    if op == "file_upload" and raw.get("file_url"):
        data["file_url"] = clean_url(raw["file_url"])
    stamp = raw.get("sample_time", raw.get("occur_time", raw.get("close_time")))
    if topic == "internal":
        stamp = packet.get("timestamp")
    source = pick(packet, "source_event_id").get("source_event_id")
    if not isinstance(source, str) or not source:
        # Fingerprint business identity only, never transport envelopes or credentials.
        identity = [op, pick(raw, IDS), data, stamp, raw.get("error_code"), raw.get("request_id")]
        if op == "perception_result":
            identity = [op, raw["result_id"]]
        elif op in ("risk_alarm", "risk_recheck", "risk_closed"):
            identity = [op, raw["event_id"], raw.get("event_seq"), raw.get("recheck_id")]
        source = hashlib.sha256(json.dumps(identity, sort_keys=True).encode()).hexdigest()
    level = "ERROR" if raw.get("error_code") else "INFO"
    if op == "device_alarm":
        level = {"warning": "WARN", "critical": "FATAL", "error": "ERROR"}[raw["fault_level"]]
        yield record("alarm", op, "diagnostics", data, raw, level, stamp, source)
        return
    if op in ("risk_alarm", "risk_recheck", "risk_closed"):
        level = "WARN" if op == "risk_alarm" else level
        yield record("alarm", op, "risk", pick(data, "event_seq risk_level risk_code recheck_id judgment"),
                     raw, level, stamp, source)
    group = {"risk_config_result": "config", "config_changed": "config",
             "task_rejected": "mission"}.get(op, "inspection")
    yield record(group, op, "mission_manager" if group == "mission" else "business",
                 data, raw, level, stamp, source)


LIVE_EVENTS = {
    "mission": {"task_queued", "task_started", "task_resumed", "task_retried", "task_paused",
                "task_cancelled", "task_terminated", "task_preempted", "task_finished", "task_failed",
                "action_started", "action_completed", "action_failed", "action_skipped",
                "schedule_started", "schedule_skipped", "schedule_rejected", "schedule_unknown"},
    "alarm": {"fault_raised", "fault_updated", "fault_resolved"},
    "inspection": {"inspection_result"},
}


def live_event(packet):
    event = packet["event"]
    category = next((k for k, events in LIVE_EVENTS.items() if event in events), None)
    source = pick(packet, "source_event_id").get("source_event_id")
    level = packet["level"]
    stamp = packet["timestamp"]
    if (not category or level not in ("INFO", "WARN", "ERROR", "FATAL")
            or not isinstance(source, str) or type(stamp) is not int or not 0 <= stamp < 253402214400000):
        raise ValueError("invalid mission event")
    raw = packet["data"]
    fields = ("status priority step_index attempt action_type on_failure automatic duration_ms "
              "preempting_task_id preempting_priority schedule_id scheduled_for")
    if category == "inspection":
        fields = FIELDS[event] + " late"
    data = pick(raw, fields)
    if raw.get("reason") == "misfire":
        data["reason"] = "misfire"
    return record(category, event, "mission_manager", data, {**raw, **packet}, level, stamp, source)
