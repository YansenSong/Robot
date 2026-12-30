"""The two FAST-LIO2 modes share the same physical MID-360 assembly."""
from pathlib import Path
import unittest

import yaml


SRC = Path(__file__).resolve().parents[2]


def params(path):
    return yaml.safe_load((SRC / path).read_text())['/**']['ros__parameters']


class Mid360LocalizationTest(unittest.TestCase):
    def test_internal_imu_matches_mapping(self):
        loc = params('bringup/config/fastlio2_localization.yaml')
        mapping = params('mapping/better_fastlio2/config/mid360_sim.yaml')
        self.assertEqual(loc['common.lid_topic'], '/points_filtered')
        self.assertEqual(loc['common.imu_topic'], '/livox/imu')
        self.assertEqual(loc['frames.body'], 'livox_imu_link')
        # The chassis pitch applies to the entire sensor, not the internal extrinsic.
        self.assertEqual(loc['mapping.extrinsic_R'], [1, 0, 0, 0, 1, 0, 0, 0, 1])
        for key in ('common.lid_topic', 'preprocess.lidar_type', 'preprocess.time_unit',
                    'preprocess.scan_line', 'common.imu_topic', 'frames.body', 'frames.body_in_child_pitch',
                    'frames.body_in_child_T', 'mapping.initial_imu_position',
                    'mapping.extrinsic_T', 'mapping.extrinsic_R'):
            with self.subTest(key=key):
                self.assertEqual(loc[key], mapping[key])
