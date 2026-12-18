"""Business telemetry validation, compression and WebSocket authorization."""
import asyncio
import base64
import gzip
import json
import struct
import unittest
from types import SimpleNamespace as Obj

import websockets
from websockets.asyncio.client import connect

from robotpilot_ui_package.telemetry import cloud_payload, frame, serve_telemetry, subscription, TelemetryHub


def cloud(big=False):
    raw = bytearray()
    # Organized cloud includes padding between rows and mixed FLOAT32/FLOAT64.
    for row in range(2):
        for col in range(2):
            raw.extend(struct.pack((">" if big else "<") + "ffd", col, row, 3.0))
        raw.extend(b"padding!")
    return Obj(width=2, height=2, point_step=16, row_step=40, is_bigendian=big, data=raw,
               fields=[Obj(name="x", datatype=7, count=1, offset=0),
                       Obj(name="y", datatype=7, count=1, offset=4),
                       Obj(name="z", datatype=8, count=1, offset=8)],
               header=Obj(frame_id="lidar", stamp=Obj(sec=5, nanosec=0)))


class PayloadTest(unittest.TestCase):
    def test_organized_endian_sampling_and_compression_round_trip(self):
        for big in (False, True):
            value = cloud_payload(cloud(big), 3)
            self.assertEqual(value["points"], [[0, 0, 3], [0, 1, 3]])
            encoded = json.loads(frame("robot-001", "pointcloud", 2, "timestamp", cloud(big),
                                       {"max_points": 3, "encoding": "gzip+base64"}))
            decoded = json.loads(gzip.decompress(base64.b64decode(encoded["data"])))
            self.assertEqual(decoded, value)
            self.assertEqual(encoded["stream"], "pointcloud")

    def test_bad_layout_and_nan_are_not_transmitted(self):
        message = cloud()
        message.row_step = 1
        with self.assertRaises(ValueError):
            cloud_payload(message, 100)
        message = cloud()
        struct.pack_into("<f", message.data, 0, float("nan"))
        self.assertEqual(len(cloud_payload(message, 100)["points"]), 3)

    def test_no_ros_topic_or_unbounded_subscriptions(self):
        for update in ({"topic": "/anything"}, {"max_rate_hz": 100}, {"max_points": 100000}, {"max_rate_hz": True}):
            with self.assertRaises(ValueError):
                subscription({"type": "subscribe", "stream": "pointcloud", **update})

    def test_hub_subscribes_only_on_demand_and_releases_last_client(self):
        class Node:
            calls = []
            destroyed = []
            def create_subscription(self, *args):
                self.calls.append(args)
                return object()
            def destroy_subscription(self, sub):
                self.destroyed.append(sub)
        node = Node()
        hub = TelemetryHub(node)
        self.assertEqual(node.calls, [])
        hub.acquire("pointcloud")
        hub.acquire("pointcloud")
        self.assertEqual(len(node.calls), 1)
        hub.release("pointcloud")
        self.assertEqual(node.destroyed, [])
        hub.release("pointcloud")
        self.assertEqual(len(node.destroyed), 1)


class SocketTest(unittest.IsolatedAsyncioTestCase):
    async def asyncSetUp(self):
        self.acquired = []
        self.released = []
        self.hub = Obj(acquire=self.acquired.append, release=self.released.append,
                       snapshot=lambda stream: (1, "timestamp", cloud()))
        self.auth = Obj(identity={"username": "user", "role": "Viewer", "robot_id": "robot-001"})
        self.auth.session = lambda token: self.auth.identity if token == "good-token" else None
        self.clients = set()
        self.server = await websockets.serve(
            lambda ws: serve_telemetry(ws, self.hub, "robot-001", "local", self.auth,
                                      {"https://company.test"}, self.clients), "127.0.0.1", 0)
        self.port = self.server.sockets[0].getsockname()[1]
        self.url = f"ws://127.0.0.1:{self.port}/api/v1/robots/robot-001/telemetry/ws"

    async def asyncTearDown(self):
        self.server.close()
        await self.server.wait_closed()

    async def test_authorization_origin_robot_and_subscription(self):
        async with connect(self.url, origin="https://company.test", proxy=None) as ws:
            with self.assertRaises(websockets.ConnectionClosed) as caught:
                await ws.recv()
            self.assertEqual(caught.exception.rcvd.code, 4401)
        async with connect(self.url, origin="https://evil.test", additional_headers={"Cookie": "robotpilot_session=good-token"}, proxy=None) as ws:
            with self.assertRaises(websockets.ConnectionClosed) as caught:
                await ws.recv()
            self.assertEqual(caught.exception.rcvd.code, 4403)
        async with connect(self.url.replace("robot-001", "other"), origin="https://company.test", proxy=None) as ws:
            with self.assertRaises(websockets.ConnectionClosed) as caught:
                await ws.recv()
            self.assertEqual(caught.exception.rcvd.code, 4404)
        async with connect(self.url, origin="https://company.test", additional_headers={"Cookie": "robotpilot_session=good-token"}, proxy=None) as ws:
            await ws.send(json.dumps({"type": "subscribe", "stream": "pointcloud", "encoding": "json"}))
            messages = [json.loads(await asyncio.wait_for(ws.recv(), 2)) for _ in range(2)]
            self.assertEqual({m["type"] for m in messages}, {"telemetry", "subscribed"})
            telemetry = next(m for m in messages if m["type"] == "telemetry")
            self.assertEqual(len(telemetry["data"]["points"]), 4)
            await ws.send(json.dumps({"type": "unsubscribe", "stream": "pointcloud"}))
            self.assertEqual(json.loads(await ws.recv())["type"], "unsubscribed")
        self.assertEqual(self.acquired, ["pointcloud"])
        self.assertEqual(self.released, ["pointcloud"])
        self.server.close()
        await self.server.wait_closed()
        self.assertEqual(self.clients, set())
