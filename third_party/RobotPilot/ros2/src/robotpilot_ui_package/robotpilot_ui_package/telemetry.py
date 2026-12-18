"""Read-only business WebSocket for bounded map and XYZ point-cloud frames."""
import asyncio
import base64
import gzip
import hashlib
import json
import math
import struct
import threading
import time
from datetime import datetime, timezone
from http.cookies import SimpleCookie

import websockets

from .auth import COOKIE_NAME
from .data_paths import setting
from .rosbridge_gateway import allowed_origin


SCHEMA = 1
MAX_FRAME_BYTES = 8 * 1024 * 1024


def subscription(message):
    """Validate public business protocol, never arbitrary ROS topic names."""
    if not isinstance(message, dict) or set(message) - {"type", "stream", "max_rate_hz", "max_points", "encoding"}:
        raise ValueError("Unsupported subscription fields")
    if message.get("type") != "subscribe" or message.get("stream") not in {"map", "pointcloud"}:
        raise ValueError("Subscribe to map or pointcloud")
    rate = message.get("max_rate_hz", 1)
    if isinstance(rate, bool) or not isinstance(rate, (int, float)) or not math.isfinite(rate) or not 0.1 <= rate <= (1 if message["stream"] == "map" else 5):
        raise ValueError("max_rate_hz must be 0.1–1 (map) or 0.1–5 (pointcloud)")
    points = message.get("max_points", 5000)
    if isinstance(points, bool) or not isinstance(points, int) or not 100 <= points <= 20000:
        raise ValueError("max_points must be 100–20000")
    encoding = message.get("encoding", "gzip+base64")
    if encoding not in {"json", "gzip+base64"}:
        raise ValueError("encoding must be json or gzip+base64")
    return {"stream": message["stream"], "max_rate_hz": rate, "max_points": points, "encoding": encoding}


def map_payload(message):
    info = message.info
    if (info.width <= 0 or info.height <= 0 or not math.isfinite(info.resolution) or info.resolution <= 0
            or info.width * info.height != len(message.data) or len(message.data) > 1000000):
        raise ValueError("Map exceeds 1,000,000 cells or has invalid dimensions")
    origin = info.origin
    digest = hashlib.sha256(json.dumps([info.width, info.height, info.resolution,
        origin.position.x, origin.position.y, origin.orientation.z, origin.orientation.w],
        separators=(",", ":")).encode())
    digest.update(bytes(value & 255 for value in message.data))
    map_id = digest.hexdigest()[:12]
    return {"map_id": map_id, "map_version_id": map_id,
            "frame_id": message.header.frame_id, "width": info.width, "height": info.height,
            "resolution": info.resolution,
            "origin": {"position": {"x": origin.position.x, "y": origin.position.y, "z": origin.position.z},
                       "orientation": {"x": origin.orientation.x, "y": origin.orientation.y,
                                       "z": origin.orientation.z, "w": origin.orientation.w}},
            "cells": list(message.data)}


def cloud_payload(message, max_points):
    """Sample organized/unorganized PointCloud2 by byte layout; only finite XYZ."""
    formats = {7: "f", 8: "d"}  # ROS PointField FLOAT32 / FLOAT64
    fields = {f.name: f for f in message.fields}
    readers = []
    for axis in ("x", "y", "z"):
        f = fields.get(axis)
        if f is None or f.datatype not in formats or f.count != 1:
            raise ValueError("Point cloud must contain scalar FLOAT32/FLOAT64 x/y/z")
        reader = struct.Struct((">" if message.is_bigendian else "<") + formats[f.datatype])
        if f.offset < 0 or f.offset + reader.size > message.point_step:
            raise ValueError("Point field exceeds point_step")
        readers.append((reader, f.offset))
    count = message.width * message.height
    if message.point_step <= 0 or message.row_step < message.width * message.point_step or len(message.data) < message.row_step * message.height:
        raise ValueError("Invalid point cloud strides or length")
    stride = max(1, math.ceil(count / max_points))
    raw = memoryview(message.data)
    points = []
    for index in range(0, count, stride):
        row, column = divmod(index, message.width)
        offset = row * message.row_step + column * message.point_step
        point = [reader.unpack_from(raw, offset + field_offset)[0] for reader, field_offset in readers]
        if all(math.isfinite(v) for v in point):
            points.append(point)
    stamp = message.header.stamp
    return {"frame_id": message.header.frame_id, "stamp": {"sec": stamp.sec, "nanosec": stamp.nanosec},
            "points": points, "source_points": count, "sample_stride": stride}


def frame(robot_id, stream, seq, observed_at, message, options):
    payload = map_payload(message) if stream == "map" else cloud_payload(message, options["max_points"])
    raw = json.dumps(payload, separators=(",", ":"), allow_nan=False).encode()
    data = payload if options["encoding"] == "json" else base64.b64encode(gzip.compress(raw, compresslevel=3)).decode()
    result = {"type": "telemetry", "schema_version": SCHEMA, "robot_id": robot_id,
              "stream": stream, "seq": seq, "observed_at": observed_at,
              "encoding": options["encoding"], "data": data}
    encoded = json.dumps(result, separators=(",", ":"), allow_nan=False)
    if len(encoded.encode()) > MAX_FRAME_BYTES:
        raise ValueError("Encoded telemetry frame exceeds 8 MiB")
    return encoded


class TelemetryHub:
    """Create ROS subscriptions only while at least one client needs them."""

    def __init__(self, node):
        self.node = node
        self.lock = threading.RLock()
        self.clients = {"map": 0, "pointcloud": 0}
        self.subscriptions = {}
        self.latest = {}
        self.seq = 0
        self.last_received = {}

    def acquire(self, stream):
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import PointCloud2
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        with self.lock:
            if not self.clients[stream]:
                qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL) if stream == "map" else QoSProfile(
                                     depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
                topic = "/map" if stream == "map" else setting("TELEMETRY_POINTCLOUD_TOPIC", "/liorf_localization/mapping/cloud_registered_raw")
                self.subscriptions[stream] = self.node.create_subscription(
                    OccupancyGrid if stream == "map" else PointCloud2, topic,
                    lambda message: self.receive(stream, message), qos)
            self.clients[stream] += 1

    def release(self, stream):
        with self.lock:
            self.clients[stream] -= 1
            if not self.clients[stream]:
                self.node.destroy_subscription(self.subscriptions.pop(stream))
                self.latest.pop(stream, None)
                self.last_received.pop(stream, None)

    def receive(self, stream, message):
        # Discard superseded data before encoding. Bound input memory and CPU.
        with self.lock:
            if not self.clients[stream] or (stream == "pointcloud" and time.monotonic() - self.last_received.get(stream, 0) < 0.18):
                return
            size = len(message.data)
            if size > (1000000 if stream == "map" else 32 * 1024 * 1024):
                return
            self.seq += 1
            self.last_received[stream] = time.monotonic()
            self.latest[stream] = (self.seq, datetime.now(timezone.utc).isoformat(), message, time.monotonic())

    def snapshot(self, stream):
        with self.lock:
            value = self.latest.get(stream)
            if value and (stream == "map" or time.monotonic() - value[3] <= 3):
                return value[:3]
        return None


async def serve_telemetry(client, hub, robot_id, mode, auth_store, origins, connections):
    if client.request.path != f"/api/v1/robots/{robot_id}/telemetry/ws":
        await client.close(4404, "Unknown robot or endpoint")
        return
    if not allowed_origin(client.request.headers.get("Origin"), origins):
        await client.close(4403, "Origin denied")
        return
    token = None
    identity = None
    if mode == "local":
        cookie = SimpleCookie()
        try:
            cookie.load(client.request.headers.get("Cookie", ""))
            token = cookie[COOKIE_NAME].value
        except Exception:
            pass
        identity = auth_store.session(token)
        if identity is None or identity["robot_id"] != robot_id:
            await client.close(4401, "Login required for this robot")
            return
    if len(connections) >= 16:
        await client.close(1013, "Telemetry connection limit")
        return
    connections.add(client)
    subscriptions = {}
    last_seq, last_sent = {}, {}

    async def send(value):
        await asyncio.wait_for(client.send(value if isinstance(value, str) else json.dumps(value)), timeout=3)

    async def commands():
        async for raw in client:
            try:
                if not isinstance(raw, str):
                    raise ValueError("Text JSON messages required")
                message = json.loads(raw)
                if (isinstance(message, dict) and set(message) == {"type", "stream"}
                        and message["type"] == "unsubscribe" and message["stream"] in {"map", "pointcloud"}):
                    stream = message["stream"]
                    if stream in subscriptions:
                        subscriptions.pop(stream)
                        hub.release(stream)
                    await send({"type": "unsubscribed", "stream": stream})
                    continue
                options = subscription(message)
                stream = options["stream"]
                if stream not in subscriptions:
                    hub.acquire(stream)
                subscriptions[stream] = options
                last_seq.pop(stream, None)
                await send({"type": "subscribed", **options, "schema_version": SCHEMA})
            except (ValueError, TypeError, UnicodeDecodeError) as error:
                await send({"type": "error", "message": str(error)})

    async def frames():
        while True:
            if mode == "local":
                current = auth_store.session(token)
                if current is None or any(current[key] != identity[key] for key in ("username", "role", "robot_id")):
                    await client.close(4401, "Session expired, revoked, or changed")
                    return
            for stream, options in list(subscriptions.items()):
                if time.monotonic() - last_sent.get(stream, 0) < 1 / options["max_rate_hz"]:
                    continue
                latest = hub.snapshot(stream)
                if latest is None:
                    await send({"type": "stream_status", "stream": stream, "available": False})
                elif latest[0] != last_seq.get(stream):
                    try:
                        encoded = await asyncio.to_thread(frame, robot_id, stream, *latest, options)
                        await send(encoded)
                    except ValueError as error:
                        await send({"type": "error", "stream": stream, "message": str(error)})
                    last_seq[stream] = latest[0]
                last_sent[stream] = time.monotonic()
            await asyncio.sleep(0.1)

    tasks = [asyncio.create_task(commands()), asyncio.create_task(frames())]
    try:
        done, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
        for task in done:
            task.result()
    except (TimeoutError, asyncio.TimeoutError):
        await client.close(1013, "Slow telemetry client")
    except websockets.WebSocketException:
        pass
    finally:
        for task in tasks:
            task.cancel()
        await asyncio.gather(*tasks, return_exceptions=True)
        for stream in subscriptions:
            hub.release(stream)
        connections.discard(client)


class TelemetryServer:
    """Loopback upstream; expose through the same TLS proxy as the REST API."""

    def __init__(self, hub, robot_id, mode, auth_store):
        self.loop = asyncio.new_event_loop()
        self.thread = threading.Thread(target=self.loop.run_forever, daemon=True)
        self.thread.start()
        origins = {s.strip().rstrip("/") for s in setting("ALLOWED_ORIGINS", "http://127.0.0.1:3000,http://localhost:3000,http://127.0.0.1:5050,http://localhost:5050").split(",") if s.strip()}
        self.connections = set()

        async def start():
            return await websockets.serve(
                lambda client: serve_telemetry(client, hub, robot_id, mode, auth_store, origins, self.connections),
                "127.0.0.1", int(setting("TELEMETRY_PORT", "9092")), max_size=4096,
                compression=None, max_queue=4, write_limit=65536,
            )
        try:
            self.server = asyncio.run_coroutine_threadsafe(start(), self.loop).result(timeout=5)
        except Exception:
            self.loop.call_soon_threadsafe(self.loop.stop)
            self.thread.join(timeout=5)
            self.loop.close()
            raise

    def close(self):
        async def shutdown():
            self.server.close()
            await self.server.wait_closed()
        asyncio.run_coroutine_threadsafe(shutdown(), self.loop).result(timeout=10)
        self.loop.call_soon_threadsafe(self.loop.stop)
        self.thread.join(timeout=5)
        self.loop.close()
