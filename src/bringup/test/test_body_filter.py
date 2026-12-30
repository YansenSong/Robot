import importlib.util
import math
from pathlib import Path
import struct
import unittest

import numpy as np
from geometry_msgs.msg import Transform
from sensor_msgs.msg import PointCloud2, PointField

path = Path(__file__).resolve().parents[1] / 'scripts/body_filter.py'
spec = importlib.util.spec_from_file_location('body_filter', path)
body = importlib.util.module_from_spec(spec)
spec.loader.exec_module(body)


class BodyFilterTest(unittest.TestCase):
    def test_only_own_surfaces_and_occluded_returns(self):
        points = np.array([
            [.21, .2, .23], [0, .1, .35], [.13, 0, .325], [0, 0, .8],
            [.1, 0, .60], [.16, .268, .20],  # behind the opaque top
            [.271, 0, .24], [.16, .261, .25], [.24, .24, .40],
            [.18, .27, .228], [.5, 0, .08],
        ])
        mask = body.body_returns(points, [.16, 0, .60445])
        self.assertEqual(mask.tolist(), [True]*6 + [False]*5)

    def test_short_returns_above_front_deck_and_camera(self):
        points = np.array([
            [.218, -.111, .324], [.174, .077, .346], [.145, .068, .366],
            [.146, -.027, .405], [.153, .02, .455],
            [.271, 0, .324], [.17, .261, .346], [.22, .11, .41], [.15, .02, .5],
        ])
        mask = body.body_returns(points, [.16, 0, .60445])
        self.assertEqual(mask.tolist(), [True]*5 + [False]*4)

    def test_forward_mount_front_lip(self):
        points = np.array([[.264, .1, .125], [.263, 0, .327], [.22, 0, .60445],
                           [.271, .1, .125], [.264, .261, .125], [.264, 0, .01]])
        mask = body.body_returns(points, [.283, 0, .60445])
        self.assertEqual(mask.tolist(), [True]*3 + [False]*3)

    def test_simulation_floor_keeps_clusters_and_tall_returns(self):
        points = np.array([[.4, .1, .08], [.41, .1, .09], [.42, .1, .10],
                           [.4, -.1, .08], [.4, -.2, .20], [1.3, 0, .09]])
        self.assertEqual(body.isolated_floor_noise(points).tolist(),
                         [False, False, False, True, False, False])

    def test_simulation_lip_and_floor_support(self):
        transform = Transform()
        transform.rotation.w = 1.
        # Two chassis returns used to make the isolated floor peak look solid.
        points = np.array([[.264, .244, .08], [.265, .249, .09], [.277, .221, .077],
                           [.271, -.209, .177], [.28, -.209, .177],
                           [.271, .209, .24]], dtype='<f4')
        fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                  for i, k in enumerate('xyz')]
        def cloud():
            return PointCloud2(width=len(points), height=1, point_step=12,
                               row_step=points.nbytes, fields=fields, data=points.tobytes())
        self.assertEqual(bytes(body.filter_cloud(cloud(), transform, True).data),
                         points[4:].tobytes())
        self.assertEqual(bytes(body.filter_cloud(cloud(), transform, False).data),
                         points[2:].tobytes())

    def test_pitched_cloud_preserves_bytes_and_row_padding_is_skipped(self):
        transform = Transform()
        transform.translation.x = .16
        transform.translation.z = .60445
        transform.rotation.y = transform.rotation.w = math.sqrt(.5)
        for endian in ('<', '>'):
            def record(x, y, z):
                return struct.pack(endian + 'ffffHf', .60445-z, y, x-.16, 17., 32, .087)
            external = record(.28, 0., .25)
            raw = record(.2, .2, .229) + b'pad' + external + b'pad'
            fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                      for i, k in enumerate('xyz')]
            msg = PointCloud2(width=1, height=2, point_step=22, row_step=25,
                              is_bigendian=endian == '>', fields=fields, data=raw)
            msg.header.frame_id = 'laser_link'
            output = body.filter_cloud(msg, transform)
            self.assertEqual(bytes(output.data), external)
            self.assertEqual((output.width, output.height, output.row_step), (1, 1, 22))
            self.assertEqual(output.header.frame_id, 'laser_link')
