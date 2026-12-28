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

    def test_simulation_floor_keeps_clusters_and_tall_returns(self):
        points = np.array([[.4, .1, .08], [.41, .1, .09], [.42, .1, .10],
                           [.4, -.1, .08], [.4, -.2, .20], [1.3, 0, .09]])
        self.assertEqual(body.isolated_floor_noise(points).tolist(),
                         [False, False, False, True, False, False])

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
