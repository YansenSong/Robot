"""Request correlation and single-robot routing for the local UI."""
import re
import uuid

from flask import abort, g, request


def install_request_context(app, robot_id):
    @app.before_request
    def identify_request():
        supplied = request.headers.get("X-Request-ID", "")
        g.request_id = supplied if re.fullmatch(r"[A-Za-z0-9._:-]{8,128}", supplied) else str(uuid.uuid4())
        requested = (request.view_args or {}).get("robot_id")
        if requested and requested != robot_id:
            abort(403, "Robot access denied.")
