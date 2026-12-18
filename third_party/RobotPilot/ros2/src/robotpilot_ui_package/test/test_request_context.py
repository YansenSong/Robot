from flask import Flask, g

from robotpilot_ui_package.request_context import install_request_context


def test_local_write_keeps_request_id_and_robot_scope():
    app = Flask(__name__)
    install_request_context(app, "robot-001")

    @app.post("/api/v1/robots/<robot_id>/check")
    def check(robot_id):
        return {"id": g.request_id}

    client = app.test_client()
    response = client.post("/api/v1/robots/robot-001/check", headers={"X-Request-ID": "check-123"})
    assert response.json == {"id": "check-123"}
    assert "Set-Cookie" not in response.headers
    assert client.post("/api/v1/robots/other/check").status_code == 403
