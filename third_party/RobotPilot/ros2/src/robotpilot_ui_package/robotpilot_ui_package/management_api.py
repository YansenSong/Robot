"""Business REST and durable SSE, independent of browser ROS conventions."""
import json
import time

from flask import Response, abort, g, jsonify, request, stream_with_context

from .auth import COOKIE_NAME, require_role
from .management_operations import OperationJournal, validate_operation


def register_management_api(app, bridge_provider, robot_id, auth_store=None, journal_provider=None):
    prefix = "/api/v1/robots/<robot_id>"

    def journal():
        if journal_provider:
            return journal_provider()
        if "management_operations" not in app.extensions:
            app.extensions["management_operations"] = OperationJournal()
        return app.extensions["management_operations"]

    def submit(robot_id, kind, body):
        key = request.headers.get("Idempotency-Key", "")
        if not 8 <= len(key) <= 128:
            abort(400, "Idempotency-Key must contain 8–128 characters")
        try:
            operation, created = journal().reserve(robot_id, kind, body, key, g.identity["username"], g.request_id)
        except ValueError as error:
            abort(409, str(error))
        response = jsonify(operation)
        response.status_code = 202 if operation["status"] in {"queued", "running"} else 200
        response.headers["Location"] = f"/api/v1/robots/{robot_id}/operations/{operation['operation_id']}"
        return response

    @app.post(prefix + "/map-operations")
    @require_role("Engineer")
    def management_map_operation(robot_id):
        try:
            body = validate_operation("map", request.get_json(silent=True))
        except ValueError as error:
            abort(400, str(error))
        return submit(robot_id, "map", body)

    @app.post(prefix + "/route-operations")
    @require_role("Engineer")
    def management_route_operation(robot_id):
        try:
            body = validate_operation("route", request.get_json(silent=True))
        except ValueError as error:
            abort(400, str(error))
        return submit(robot_id, "route", body)

    @app.post(prefix + "/software-stop/commands")
    @require_role("Operator")
    def management_software_stop(robot_id):
        body = request.get_json(silent=True)
        if (not isinstance(body, dict) or set(body) - {"action", "reason"}
                or body.get("action") not in {"request_stop", "request_release"}
                or not isinstance(body.get("reason", ""), str) or len(body.get("reason", "")) > 500):
            abort(400, "Expected action=request_stop/request_release and optional reason (max 500 characters)")
        return submit(robot_id, "software_stop", {"action": body["action"], "reason": body.get("reason", "")})

    @app.get(prefix + "/operations/<operation_id>")
    @require_role("Viewer")
    def management_operation(robot_id, operation_id):
        operation = journal().get(robot_id, operation_id)
        if operation is None:
            abort(404, "Operation not found")
        return jsonify(operation)

    @app.post(prefix + "/operations/<operation_id>/reconcile")
    @require_role("Engineer")
    def management_reconcile(robot_id, operation_id):
        body = request.get_json(silent=True)
        if (not isinstance(body, dict) or set(body) != {"note"}
                or not isinstance(body["note"], str) or not 1 <= len(body["note"].strip()) <= 1000):
            abort(400, "A reconciliation note is required (1–1000 characters)")
        try:
            return jsonify(journal().reconcile(robot_id, operation_id, body["note"].strip(), g.identity["username"]))
        except ValueError as error:
            abort(409, str(error))

    @app.get(prefix + "/operations/events")
    @require_role("Viewer")
    def management_operation_events(robot_id):
        try:
            cursor = int(request.headers.get("Last-Event-ID", "0"))
            if cursor < 0:
                raise ValueError()
        except ValueError:
            abort(400, "Last-Event-ID must be a nonnegative integer")
        token = request.cookies.get(COOKIE_NAME)

        def stream():
            nonlocal cursor
            for _ in range(150):
                if auth_store is not None and auth_store.session(token) is None:
                    return
                events = journal().events(robot_id, cursor)
                for event_id, operation in events:
                    cursor = event_id
                    yield f"id: {event_id}\nevent: operation\ndata: {json.dumps(operation)}\n\n"
                if not events:
                    yield ": keepalive\n\n"
                time.sleep(2)

        return Response(stream_with_context(stream()), mimetype="text/event-stream",
                        headers={"Cache-Control": "no-store", "X-Accel-Buffering": "no"})

    @app.get(prefix + "/routes/current")
    @require_role("Viewer")
    def management_route_current(robot_id):
        bridge = bridge_provider()
        if bridge is None or not hasattr(bridge, "route_draft_snapshot"):
            abort(503, "Route worker state is unavailable")
        value = bridge.route_draft_snapshot()
        if value is None:
            abort(503, "Route worker state is stale")
        return jsonify(value)

    @app.get(prefix + "/telemetry")
    @require_role("Viewer")
    def management_telemetry_contract(robot_id):
        return jsonify({
            "schema_version": 1,
            "websocket_path": f"/api/v1/robots/{robot_id}/telemetry/ws",
            "encodings": ["json", "gzip+base64"],
            "streams": [
                {"name": "map", "max_rate_hz": 1, "max_cells": 1000000},
                {"name": "pointcloud", "max_rate_hz": 5, "default_max_points": 5000,
                 "min_points": 100, "max_points": 20000, "coordinates": "xyz"},
            ],
        })
