import json
import os
import re
import sqlite3
import time

PART = re.compile(r"(system|mission|alarm|config|inspection)\.(\d{3,})\.jsonl")


def now():
    return time.time_ns() // 1_000_000


def connect(root):
    db = sqlite3.connect(root / "metadata/upload_status.sqlite3", timeout=5, isolation_level=None)
    db.row_factory = sqlite3.Row
    db.execute("PRAGMA journal_mode=WAL")
    db.executescript("""
        CREATE TABLE IF NOT EXISTS days(
            day TEXT PRIMARY KEY, archive_id TEXT UNIQUE, state TEXT NOT NULL,
            size INTEGER, sha256 TEXT, attempts INTEGER DEFAULT 0, retry INTEGER DEFAULT 0,
            error TEXT, remote_id TEXT, ref TEXT, deleted_at INTEGER);
        CREATE TABLE IF NOT EXISTS seen(
            category TEXT, source TEXT, day TEXT, PRIMARY KEY(category,source));
        CREATE INDEX IF NOT EXISTS seen_day ON seen(day);
    """)
    return db


def folder(parent, name):
    path = parent / name
    if path.is_symlink():
        raise ValueError("unsafe directory")
    path.mkdir(mode=0o750, exist_ok=True)
    return path


def sync_dir(path):
    fd = os.open(path, os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def encode(obj):
    return (json.dumps(obj, ensure_ascii=False, separators=(",", ":"), allow_nan=False) + "\n").encode()


def save(path, obj):
    tmp = path.with_suffix(".tmp")
    with open_safe(tmp, "wb") as f:
        f.write(encode(obj))
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)
    sync_dir(path.parent)


def open_safe(path, mode):
    return open(path, mode, opener=lambda p, flags: os.open(p, flags | os.O_NOFOLLOW, 0o640))


def parts(path):
    return sorted((p for p in path.iterdir() if PART.fullmatch(p.name)),
                  key=lambda p: int(p.name.split(".")[1]))


def archive_name(robot, day):
    return f"{robot}_logs_{day.replace('-', '')}.tar.gz"
