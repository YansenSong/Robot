import http.client
import json
import os
import random
import shutil
import time
from contextlib import closing
from datetime import datetime, timedelta
from urllib.parse import urlsplit

from .archiver import digest, remove_daily, seal
from .collector import clean_url, pick
from .store import archive_name, connect, now, open_safe, sync_dir


def upload(app, row, path):
    """Provisional HTTPS contract. No redirects, no credentials in status records."""
    endpoint = urlsplit(app.cfg.upload_endpoint)
    if (endpoint.scheme != "https" or not endpoint.hostname or endpoint.username is not None
            or endpoint.query or endpoint.fragment):
        raise ValueError("invalid HTTPS endpoint")
    relative = "/".join(("logs", app.robot, row["day"][:4], row["day"][5:7], path.name))
    headers = {"Content-Type": "application/gzip", "Content-Length": str(row["size"]),
               "Idempotency-Key": row["archive_id"], "X-Checksum-SHA256": row["sha256"]}
    token = os.getenv("ROBOT_LOG_UPLOAD_TOKEN")
    if token:
        headers["Authorization"] = "Bearer " + token
    with open_safe(path, "rb") as f, closing(http.client.HTTPSConnection(
            endpoint.hostname, endpoint.port, timeout=30)) as conn:
        if digest(f) != row["sha256"]:
            raise ValueError("local checksum mismatch")
        f.seek(0)
        conn.request("PUT", endpoint.path.rstrip("/") + "/" + relative, body=f, headers=headers)
        response = conn.getresponse()
        if response.status not in (200, 201):
            raise RuntimeError("HTTP_" + str(response.status))
        result = json.loads(response.read(65537))
    file_id = pick(result, "file_id").get("file_id")
    if (not isinstance(file_id, str) or not file_id.strip() or result["checksum"] != row["sha256"]
            or type(result["file_size"]) is not int or result["file_size"] != row["size"]):
        raise ValueError("invalid receipt")
    return file_id, clean_url(result["file_url"])


class Delivery:
    def __init__(self, app):
        self.app = app
        self.root, self.cfg = app.root, app.cfg
        self.pressure = 0
        self.check_at = 0

    def path(self, day):
        return self.root / "archives" / archive_name(self.app.robot, day)

    def maintain(self):
        today = datetime.now(self.app.zone).date()
        cutoff = (today - timedelta(days=self.cfg.retention_days - 1)).isoformat()
        # A failed compression may leave a large partial file that prevents retry.
        # Only remove known staging files while this single archive worker is idle.
        for row in self.db.execute("SELECT day FROM days WHERE state='SEALED'"):
            tmp = self.root / "staging" / (self.path(row["day"]).name + ".part")
            source = self.root / "daily" / row["day"]
            if source.is_dir() and not source.is_symlink() and not tmp.is_symlink():
                tmp.unlink(missing_ok=True)
        total = sum(p.stat().st_size for p in self.root.rglob("*")
                    if not p.is_symlink() and p.is_file())
        limit = self.cfg.max_storage_gib * 1024**3
        free = shutil.disk_usage(self.root).free
        minimum = self.cfg.min_free_gib * 1024**3
        rows = self.db.execute("SELECT * FROM days WHERE state NOT IN ('OPEN','PURGED') ORDER BY day").fetchall()
        for row in rows:
            day = row["day"]
            if row["state"] != "DONE":
                if day < cutoff:
                    self.app.health("overdue_unconfirmed_archive")
                continue
            pressure = total >= limit * 0.9 or free < minimum
            if day >= cutoff and not pressure:
                continue
            path = self.path(day)
            if path.is_symlink() or not path.is_file():
                self.app.health("archive_missing")
                continue
            path.unlink()
            sync_dir(path.parent)
            total -= row["size"]
            free += row["size"]
            self.db.execute("UPDATE days SET state='PURGED',deleted_at=?,ref=NULL WHERE day=?",
                            (now(), day))
            self.app.event("archive_purged", {"date": day, "sha256": row["sha256"],
                                              "reason": "capacity" if pressure else "expired"})
        self.db.execute("DELETE FROM seen WHERE day<? AND day IN "
                        "(SELECT day FROM days WHERE state NOT IN ('OPEN','SEALED'))", (cutoff,))
        self.db.execute("DELETE FROM days WHERE state='PURGED' AND deleted_at<?",
                        (now() - 90 * 86400000,))
        level = (3 if free < minimum or total >= limit * 0.98 else
                 2 if total >= limit * 0.9 else 1 if total >= limit * 0.8 else 0)
        if level != self.pressure:
            self.app.event("storage_pressure" if level else "storage_recovered",
                           {"level": level, "used_bytes": total, "free_bytes": free},
                           "WARN" if level else "INFO", "alarm")
            self.pressure = level
        self.app.suppress_samples = level >= 2
        if level:
            self.app.health("storage_pressure")
        self.check_at = time.monotonic() + 60

    def process(self, row):
        day, state = row["day"], row["state"]
        path = self.path(day)
        if state == "SEALED":
            if self.pressure < 3:
                seal(self.app, self.db, day)
                self.check_at = 0
            return
        if state == "NOTIFY_PENDING":
            self.app.notify({"file_id": row["remote_id"], "file_name": path.name, "file_type": "log",
                             "file_size": row["size"], "checksum": row["sha256"],
                             "upload_status": "success", "file_url": row["ref"], "error_code": 0})
            self.db.execute("UPDATE days SET retry=? WHERE day=?", (now() + 60000, day))
            return
        if not self.cfg.upload_enabled or not self.cfg.upload_endpoint:
            return
        self.db.execute("UPDATE days SET state='UPLOADING' WHERE day=?", (day,))
        file_id, ref = upload(self.app, row, path)
        self.db.execute("""UPDATE days SET state='NOTIFY_PENDING',remote_id=?,ref=?,retry=0,error=NULL
                           WHERE day=?""", (file_id, ref, day))
        self.app.event("upload_confirmed", {"date": day, "file_id": file_id})

    def retry(self, row, exc):
        state = row["state"]
        uploading = state in ("READY", "RETRY_WAIT", "UPLOADING")
        error = type(exc).__name__
        if type(exc) is RuntimeError and str(exc).startswith("HTTP_"):
            error = str(exc)
        delay = min(self.cfg.retry_max_sec, self.cfg.retry_initial_sec *
                    2**min(16, row["attempts"]) * random.uniform(1, 1.1))
        self.db.execute("""UPDATE days SET state=?,attempts=attempts+1,retry=?,error=? WHERE day=?""",
                        ("RETRY_WAIT" if uploading else state, now() + int(delay * 1000), error, row["day"]))
        self.app.health("delivery_" + error)
        self.app.event("delivery_failed", {"date": row["day"], "stage": state, "error": error}, "ERROR")
        if uploading and row["error"] != error:
            self.app.notify({"file_id": row["archive_id"], "file_type": "log",
                             "file_name": self.path(row["day"]).name, "file_size": row["size"],
                             "upload_status": "failed", "error_code": 3001 if isinstance(exc, TimeoutError) else 3002,
                             "error_message": error})

    def cycle(self):
        with self.app.ack_lock:
            acks, self.app.acks = self.app.acks, set()
        for key in acks:
            updated = self.db.execute("""UPDATE days SET state='DONE',retry=0 WHERE state='NOTIFY_PENDING'
                                         AND remote_id=? AND sha256=?""", key)
            if updated.rowcount:
                self.app.event("notification_accepted", {"file_id": key[0]})
                self.check_at = 0
        if time.monotonic() >= self.check_at:
            self.maintain()
        rows = self.db.execute("""SELECT * FROM days WHERE state NOT IN ('OPEN','DONE','PURGED')
                                  AND retry<=? ORDER BY state='SEALED' DESC, day""", (now(),)).fetchall()
        for row in rows:
            if self.app.stop.is_set():
                break
            if not self.check_at:
                self.maintain()
            try:
                self.process(row)
            except Exception as exc:
                self.retry(row, exc)

    def run(self):
        self.app.wake.wait()
        with closing(connect(self.root)) as self.db:
            for row in self.db.execute("SELECT * FROM days WHERE state NOT IN ('OPEN','SEALED','PURGED')"):
                directory = self.root / "daily" / row["day"]
                path = self.path(row["day"])
                if not path.is_file() or path.is_symlink():
                    self.app.health("archive_missing")
                elif directory.exists():
                    try:
                        with open_safe(path, "rb") as f:
                            if digest(f) == row["sha256"]:
                                remove_daily(directory)
                            else:
                                self.app.health("archive_checksum_mismatch")
                    except (OSError, ValueError):
                        self.app.health("daily_cleanup_failed")
            while not self.app.stop.is_set():
                self.app.wake.clear()
                try:
                    self.cycle()
                except Exception as exc:
                    self.app.health("maintenance_" + type(exc).__name__)
                self.app.wake.wait(5)
