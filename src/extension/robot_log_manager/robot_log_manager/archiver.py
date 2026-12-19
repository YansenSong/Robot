import hashlib
import json
import os
import tarfile
from datetime import datetime

from .statistics import Summary
from .store import archive_name, now, open_safe, parts, save, sync_dir


def digest(stream):
    h = hashlib.sha256()
    for block in iter(lambda: stream.read(1024 * 1024), b""):
        h.update(block)
    return h.hexdigest()


def describe(path, summary):
    h = hashlib.sha256()
    item = {"path": path.name, "size_bytes": 0}
    with open_safe(path, "rb") as f:
        for line in f:
            item["size_bytes"] += len(line)
            h.update(line)
            if path.suffix == ".jsonl":
                row = json.loads(line)
                summary.add(path.name.split(".")[0], row)
                item["lines"] = item.get("lines", 0) + 1
                item.setdefault("first_timestamp", row["timestamp"])
                item["last_timestamp"] = row["timestamp"]
    item["sha256"] = h.hexdigest()
    return item


def verify(path, expected):
    remaining = expected.copy()
    with open_safe(path, "rb") as raw, tarfile.open(fileobj=raw, mode="r|gz") as archive:
        for member in archive:
            if not member.isfile() or member.name not in remaining:
                raise ValueError("unexpected archive member")
            if digest(archive.extractfile(member)) != remaining.pop(member.name):
                raise ValueError("archive hash mismatch")
    if remaining:
        raise ValueError("incomplete archive")


def seal(app, db, day):
    root = app.root
    folder = root / "daily" / day
    if folder.is_symlink() or not folder.is_dir():
        raise OSError("missing source")
    name = archive_name(app.robot, day)
    target = root / "archives" / name
    tmp = root / "staging" / (name + ".part")
    base = dict(schema_version="1.0", date=day, robot_id=app.robot, timezone=app.cfg.timezone)
    stats = Summary()
    files = parts(folder) + [folder / "config_snapshot.json"]
    items = [describe(p, stats) for p in files]
    summary = folder / "summary.json"
    midnight = datetime.fromisoformat(day).replace(tzinfo=app.zone).timestamp()
    save(summary, {**base, **stats.result(midnight)})
    files.append(summary)
    items.append(describe(summary, stats))
    manifest = folder / "manifest.json"
    # Preserve the original manifest after a crash between rename and DB commit.
    if target.exists():
        with open_safe(manifest, "rb") as f:
            if json.load(f)["files"] != items:
                raise ValueError("sealed files changed")
    else:
        save(manifest, dict(base, files=items, created_at=now(), version="0.1.0"))
    files.append(manifest)
    expected = {day + "/" + item["path"]: item["sha256"] for item in items}
    expected[day + "/manifest.json"] = describe(manifest, stats)["sha256"]
    if not target.exists():
        with open_safe(tmp, "wb") as raw:
            with tarfile.open(fileobj=raw, mode="w:gz", compresslevel=4) as archive:
                for path in files:
                    with open_safe(path, "rb") as f:
                        info = archive.gettarinfo(fileobj=f, arcname=day + "/" + path.name)
                        archive.addfile(info, f)
            raw.flush()
            os.fsync(raw.fileno())
        verify(tmp, expected)
        os.replace(tmp, target)
        sync_dir(target.parent)
    else:
        verify(target, expected)
    with open_safe(target, "rb") as f:
        checksum = digest(f)
    db.execute("UPDATE days SET state='READY',size=?,sha256=?,retry=0,error=NULL WHERE day=?",
               (target.stat().st_size, checksum, day))
    app.event("archive_created", {"date": day, "sha256": checksum})
    remove_daily(folder)


def remove_daily(folder):
    if folder.is_symlink():
        raise ValueError("unsafe directory")
    files = parts(folder) + [folder / name for name in
                             ("summary.json", "manifest.json", "config_snapshot.json")]
    for path in files:
        if not path.is_symlink():
            path.unlink(missing_ok=True)
    folder.rmdir()
