"""Preview one RCS command. Place --send before the subcommand to publish."""

import argparse
import json
import math
import os
import sys
import time
import uuid


CONTROLS = ("pause", "resume", "cancel")
ERRORS = {"priority": 1005, "duration": 1005, "pose": 1005, "action": 4201,
          "version": 1002, "operation": 1004, "expired": 1010, "data": 1005}


def make_request(args):
    robot = args.robot_id
    request = {
        "robot_id": robot, "version": os.getenv("RCS_PROTOCOL_VERSION", "1.0"),
        "message_id": str(uuid.uuid4()), "timestamp": time.time_ns() // 1_000_000,
        "command": "execute", "operation": "execute_action",
        "data": {
            "action_id": "wait-" + uuid.uuid4().hex, "priority": 5,
            "action_type": "wait", "params": {"mode": "duration", "duration": 3},
        },
    }
    data = request["data"]
    if args.mode in CONTROLS:
        target = {"task_id": args.task_id} if args.mode == "cancel" else {}
        request.update(command="control", operation=args.mode, data=target)
    elif args.mode in ("navigate", "execute_task"):
        actions = [
            {"action_id": "nav-" + uuid.uuid4().hex, "action_type": "navigate",
             "params": {"pose": {"x": x, "y": y, "yaw": yaw}}}
            for x, y, yaw in args.point
        ]
        data = dict(map_id=args.map_id, map_version=args.map_version, priority=5)
        if args.mode == "navigate":
            data.update(actions[0])
        else:
            request["operation"] = "execute_task"
            data.update(task_type="inspection", actions=actions,
                        task_id=args.task_id or "test-" + uuid.uuid4().hex)
        request["data"] = data
    elif args.mode == "invalid":
        if args.case == "priority":
            data["priority"] = 0
        elif args.case == "duration":
            data["params"]["duration"] = -1
        elif args.case == "pose":
            data.update(action_type="navigate", params={"pose": {"x": 0, "y": 0}})
        elif args.case == "action":
            data["action_type"] = "unknown"
        elif args.case == "version":
            request["version"] += "-invalid"
        elif args.case == "operation":
            request["operation"] = "unknown"
        elif args.case == "data":
            request["data"] = []
        elif args.case == "expired":
            data.update(map_id="test", map_version="test")
            request["timestamp"] -= 120000
    return request


def run():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--send", action="store_true")
    parser.add_argument("--host", default=os.getenv("RCS_MQTT_HOST", "127.0.0.1"))
    parser.add_argument("--robot-id", default=os.getenv("ROBOT_ID", "robot-001"))
    parser.add_argument("--timeout", type=int, help="seconds to listen; does not cancel work")
    modes = parser.add_subparsers(dest="mode")
    modes.add_parser("wait", help="wait 3 seconds (default)")
    for mode in ("navigate", "execute_task"):
        p = modes.add_parser(mode)
        p.add_argument("--map-id", required=True)
        p.add_argument("--map-version", required=True)
        p.add_argument("--point", nargs=3, type=float, action="append", required=True,
                       metavar=("X", "Y", "YAW"), help="metres, metres, radians")
        if mode == "execute_task":
            p.add_argument("--task-id", help="unique ID; generated if omitted")
    for mode in CONTROLS:
        p = modes.add_parser(mode)
        if mode == "cancel":
            p.add_argument("--task-id", required=True)
    modes.add_parser("invalid").add_argument("case", choices=ERRORS)
    args = parser.parse_args()
    if args.timeout is not None and args.timeout <= 0:
        parser.error("--timeout must be positive")
    if args.mode in ("navigate", "execute_task"):
        if args.mode == "navigate" and len(args.point) != 1:
            parser.error("navigate requires exactly one --point")
        if args.mode == "execute_task" and not 2 <= len(args.point) <= 200:
            parser.error("execute_task requires 2 to 200 points")
        if not all(math.isfinite(n) for point in args.point for n in point):
            parser.error("coordinates must be finite")
    for field in ("robot_id", "map_id", "map_version", "task_id"):
        value = getattr(args, field, None)
        if value is not None and (not value or value != value.strip() or
                                  len(value) > (100 if field == "task_id" else 128)):
            parser.error(f"invalid {field}")
    robot = args.robot_id
    topic = os.getenv("RCS_COMMAND_TOPIC", f"robots/{robot}/command")
    reply = os.getenv("RCS_REPLY_TOPIC", f"robots/{robot}/upstream")
    if topic == reply or any(not t or "#" in t or "+" in t for t in (topic, reply)):
        parser.error("Expected two distinct concrete MQTT topics")
    request = make_request(args)
    expected = ERRORS[args.case] if args.mode == "invalid" else None
    if expected:
        print(f"Expected command_ack: rejected, error_code={expected}")
    print(f"Command: {topic}  Replies: {reply}")
    if not args.send:
        print("Preview only", json.dumps(request, indent=2))
        return 0

    import paho.mqtt.client as mqtt

    client = mqtt.Client()
    ca = os.getenv("RCS_MQTT_CA_FILE")
    if ca:
        client.tls_set(ca_certs=ca)
    if os.getenv("RCS_MQTT_USERNAME"):
        client.username_pw_set(os.environ["RCS_MQTT_USERNAME"], os.getenv("RCS_MQTT_PASSWORD"))
    port = int(os.getenv("RCS_MQTT_PORT", "8883" if ca else "1883"))
    result = None
    phase = "MQTT connection"

    def connected(client, userdata, flags, rc):
        nonlocal phase
        if rc:
            raise ConnectionError(f"CONNACK {rc}")
        phase = "reply subscription"
        if client.subscribe(reply, qos=1)[0]:
            raise ConnectionError("subscribe failed")

    def subscribed(client, userdata, mid, granted):
        nonlocal phase
        if 128 in granted:
            raise ConnectionError("reply subscription rejected")
        if expected != 1010:
            request["timestamp"] = time.time_ns() // 1_000_000
        payload = json.dumps(request)
        print("Sending", payload, flush=True)
        if client.publish(topic, payload, qos=1, retain=False).rc:
            raise ConnectionError("publish failed")
        phase = "command_ack"

    def received(client, userdata, msg):
        nonlocal result, phase
        try:
            packet = json.loads(msg.payload)
        except (ValueError, UnicodeError):
            return
        if not isinstance(packet, dict) or packet.get("robot_id") != robot or msg.retain:
            return
        data = packet.get("data")
        if not isinstance(data, dict):
            return
        op, status = packet.get("operation"), data.get("status")
        if op in ("task_status", "task_progress", "task_result"):
            if (args.mode != "execute_task" or phase != "task_result"
                    or data.get("task_id") != request["data"]["task_id"]):
                return
        elif data.get("request_id") != request["message_id"]:
            return
        print(op, json.dumps(data), flush=True)
        if op == "command_ack":
            if expected:
                result = 0 if status == "rejected" and data.get("error_code") == expected else 1
                print("PASS" if result == 0 else "FAIL")
            elif status == "rejected":
                result = 1
            elif status == "accepted":
                if args.mode in CONTROLS:
                    phase = "control_result"
                elif args.mode == "execute_task":
                    phase = "task_result"
                else:
                    phase = "action_feedback"
        elif op == "control_result" and args.mode in CONTROLS and data.get("control_type") == args.mode:
            result = 0 if data.get("result") == "success" else 1
        elif op == "task_result":
            result = 0 if data.get("result") == "success" else 1
        elif (op == "action_feedback" and args.mode in (None, "wait", "navigate")
              and data.get("action_id") == request["data"]["action_id"]):
            if status in ("completed", "failed", "cancelled", "skipped"):
                result = 0 if status == "completed" else 1

    client.on_connect = connected
    client.on_subscribe = subscribed
    client.on_message = received
    client.connect(args.host, port)
    try:
        timeout = args.timeout or (600 * len(args.point) + 30 if hasattr(args, "point") else 30)
        deadline = time.monotonic() + timeout
        while result is None:
            if time.monotonic() >= deadline:
                raise TimeoutError(f"Waiting for {phase} timed out. No cancellation sent.")
            rc = client.loop(timeout=0.5)
            if rc:
                raise ConnectionError(mqtt.error_string(rc))
        return result
    finally:
        client.disconnect()


if __name__ == "__main__":
    try:
        sys.exit(run())
    except (OSError, ValueError, ImportError) as exc:
        sys.exit(str(exc))
