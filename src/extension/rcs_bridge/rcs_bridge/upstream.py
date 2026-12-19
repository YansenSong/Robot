"""Persist RCS risk state and closure results."""
import json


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
