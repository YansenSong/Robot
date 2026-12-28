import json
import os
import time
import uuid
from collections import Counter, deque
from datetime import datetime
from pathlib import Path
from threading import Lock

from .collector import record
from .store import connect, encode, folder, now, open_safe, parts, save, sync_dir


class Writer:
    def __init__(self, app):
        self.app = app
        self.root, self.cfg = app.root, app.cfg
        self.queue = deque()
        self.lock = Lock()
        self.loss = Counter()
        self.writer = str(uuid.uuid4())
        self.boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        self.seq = 0
        self.files = {}
        self.maps = {}
        self.rollback = False
        self.day = ""
        self.limit = self.cfg.max_file_size_mib * 1024**2

    def count(self, key):
        with self.lock:
            self.loss[key] += 1

    def submit(self, item):
        group, fields = item
        if self.cfg.mission_only and group != "mission":
            return
        with self.lock:
            if len(self.queue) >= 4096 or (len(self.queue) >= 3584 and group not in ("alarm", "mission")):
                self.loss["dropped_" + group] += 1
                return
            self.queue.append((now(), group, fields))

    def date(self, ms):
        return datetime.fromtimestamp(ms / 1000, self.app.zone)

    def flush(self, close=False):
        for _, f in self.files.values():
            f.flush()
            os.fsync(f.fileno())
            if close:
                f.close()
        if close:
            self.files.clear()

    def rotate(self, day):
        if day <= self.day:
            return
        previous = self.day
        self.flush(close=True)
        directory = folder(self.root / "daily", day)
        sync_dir(directory.parent)
        self.db.execute("INSERT OR IGNORE INTO days(day,archive_id,state) VALUES(?,?,'OPEN')",
                        (day, "LOG-" + self.app.robot + "-" + day.replace("-", "")))
        self.db.execute("UPDATE days SET state='SEALED' WHERE day<? AND state='OPEN'", (day,))
        self.day, self.directory = day, directory
        self.indices = {}
        for path in parts(directory):
            group, index, _ = path.name.split(".")
            self.indices[group] = int(index)
        self.have_map = False
        self.snapshot()
        if previous:
            self.local("day_opened", {"previous_date": previous})
        self.app.wake.set()

    def snapshot(self):
        target = self.directory / "config_snapshot.json"
        if not target.exists() or (self.maps.get("ready") and not self.have_map):
            save(target, {"robot_id": self.app.robot, "date": self.day,
                          "logging": {k: v for k, v in vars(self.cfg).items()
                                      if k not in ("upload_endpoint", "log_root")},
                          "map": self.maps})
            self.have_map = bool(self.maps.get("ready"))

    def recover(self):
        # Repair open days before exposing them to the archive worker.
        lost = 0
        for row in self.db.execute("SELECT day FROM days WHERE state='OPEN'").fetchall():
            directory = self.root / "daily" / row["day"]
            if directory.is_symlink() or not directory.is_dir():
                raise OSError("missing open directory")
            last = {p.name.split(".")[0]: p for p in parts(directory)}
            for group, path in last.items():
                with open_safe(path, "r+b") as f:
                    size = f.seek(0, 2)
                    f.seek(max(0, size - 65536))
                    tail = f.read()
                    missing = len(tail) - tail.rfind(b"\n") - 1
                    if missing:
                        f.truncate(size - missing)
                        os.fsync(f.fileno())
                        lost += missing
                    # Close the crash window between a synced append and its dedup marker.
                    lines = tail.splitlines()
                    if missing:
                        lines = lines[:-1]
                    if lines and (size <= 65536 or len(lines) > 1):
                        event = json.loads(lines[-1])
                        if "source_event_id" in event:
                            self.db.execute("INSERT OR IGNORE INTO seen VALUES(?,?,?)",
                                            (group, event["source_event_id"], row["day"]))
        latest = self.db.execute("SELECT day,state FROM days ORDER BY day DESC LIMIT 1").fetchone()
        day = self.date(now()).date().isoformat()
        if latest and latest["day"] >= day:
            if latest["state"] != "OPEN":
                raise RuntimeError("clock behind sealed archive")
            day = latest["day"]
        self.rotate(day)
        snap = self.directory / "config_snapshot.json"
        with open_safe(snap, "rb") as f:
            self.have_map = bool(json.load(f)["map"].get("ready"))
        if lost:
            self.local("tail_recovered", {"lost_bytes": lost}, "WARN")

    def local(self, event, data, level="INFO"):
        self.append(now(), *record("system", event, "robot_log_manager", data, level=level))

    def append(self, received, group, fields):
        # Local lifecycle and loss reports bypass the queue.
        if self.cfg.mission_only and group != "mission":
            return
        source = fields.get("source_event_id")
        if source and self.db.execute("SELECT 1 FROM seen WHERE category=? AND source=?",
                                      (group, source)).fetchone():
            return
        date = self.date(received).date().isoformat()
        self.rotate(date)
        if date < self.day and not self.rollback:
            self.rollback = True
            self.app.health("clock_rollback")
            self.local("clock_rollback", {"open_date": self.day}, "WARN")
        elif date == self.day:
            self.rollback = False
        stamp = fields["timestamp"] if fields["timestamp"] is not None else received
        dt = self.date(stamp)
        self.seq += 1
        row = dict(fields, schema_version="1.0", timestamp=stamp, received_at=received,
                   datetime=dt.isoformat(timespec="milliseconds"), robot_id=self.app.robot,
                   boot_id=self.boot, writer_id=self.writer, seq=self.seq)
        if dt.date().isoformat() < self.day or fields["data"].get("late"):
            row["late"] = True
        line = encode(row)
        if len(line) > 65536:
            row["data"] = {"truncated": True, "original_bytes": len(line)}
            line = encode(row)
        index = self.indices.get(group, 1)
        if group not in self.files:
            self.open_part(group, index)
        path, f = self.files[group]
        if f.tell() + len(line) > self.limit:
            f.flush()
            os.fsync(f.fileno())
            f.close()
            self.open_part(group, index + 1)
            path, f = self.files[group]
        f.write(line)
        if source or group in ("alarm", "mission") or row["level"] in ("ERROR", "FATAL"):
            f.flush()
            os.fsync(f.fileno())
        if source:
            self.db.execute("INSERT OR IGNORE INTO seen VALUES(?,?,?)", (group, source, self.day))
        if fields["event"] in ("map_activated", "map_unavailable"):
            self.maps = fields["data"]
            self.snapshot()

    def open_part(self, group, index):
        path = self.directory / f"{group}.{index:03d}.jsonl"
        self.files[group] = path, open_safe(path, "ab")
        self.indices[group] = index
        sync_dir(path.parent)

    def run(self):
        self.db = connect(self.root)
        try:
            self.recover()
            self.local("service_started", {"version": "0.1.0",
                                           "uptime_seconds": int(time.clock_gettime(time.CLOCK_BOOTTIME))})
            deadline = 0
            while True:
                with self.lock:
                    batch = list(self.queue)
                    self.queue.clear()
                    loss, self.loss = self.loss, Counter()
                    # Queue timestamps are assigned under this same lock. Local work
                    # must not seal the previous day ahead of an accepted message.
                    boundary = now()
                for item in batch:
                    self.append(*item)
                if loss and self.cfg.mission_only:
                    self.app.health("data_loss")
                elif loss:
                    self.append(boundary, *record("system", "data_loss", "robot_log_manager",
                                                  dict(loss), level="WARN"))
                if self.app.stop.is_set() and not self.queue:
                    break
                t = time.monotonic()
                if t >= deadline:
                    self.rotate(self.date(boundary).date().isoformat())
                    self.flush()
                    deadline = t + self.cfg.flush_interval_sec
                self.app.stop.wait(0.1)
            self.local("service_stopped", {})
            self.flush(close=True)
        finally:
            self.db.close()
