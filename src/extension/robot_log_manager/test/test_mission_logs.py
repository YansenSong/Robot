import json
import tarfile
from threading import Event
from types import SimpleNamespace
from zoneinfo import ZoneInfo

from robot_log_manager.archiver import seal
from robot_log_manager.collector import LIVE_EVENTS, business, live_event, record
from robot_log_manager.store import connect, now
from robot_log_manager.writer import Writer


def test_mission_only(tmp_path):
    for name in ("daily", "metadata", "archives", "staging"):
        (tmp_path / name).mkdir()
    cfg = SimpleNamespace(mission_only=True, max_file_size_mib=1, timezone="Asia/Shanghai")
    health = []
    app = SimpleNamespace(root=tmp_path, cfg=cfg, zone=ZoneInfo(cfg.timezone),
                          robot="test", wake=Event(), stop=Event(), health=health.append,
                          event=lambda *args: None)
    writer = Writer(app)
    writer.limit = 1024
    events = sorted(LIVE_EVENTS["mission"])
    for event in events + ["task_started", "fault_raised", "inspection_result"]:
        writer.submit(live_event(dict(event=event, source_event_id=event, level="INFO",
                                      timestamp=now(), task_id="test", data={"secret": "hidden"})))
    for event in ("task_rejected", "config_changed"):
        writer.submit(next(business(dict(event=event, data={}), "internal")))
    writer.submit(record("system", "resource_snapshot", "test", {}))
    writer.count("invalid_records")
    app.stop.set()
    writer.run()
    assert health == ["data_loss"]
    files = sorted(writer.directory.glob("*.jsonl"))
    assert len(files) > 1
    assert all(path.name.startswith("mission.") for path in files)
    rows = [json.loads(line) for path in files for line in path.read_text().splitlines()]
    assert [row["event"] for row in rows] == events + ["task_rejected"]
    assert all("secret" not in row["data"] for row in rows)

    db = connect(tmp_path)
    try:
        seal(app, db, writer.day)
    finally:
        db.close()
    with tarfile.open(next((tmp_path / "archives").iterdir())) as archive:
        assert sorted(name for name in archive.getnames() if name.endswith(".jsonl")) == [
            writer.day + "/" + path.name for path in files]
