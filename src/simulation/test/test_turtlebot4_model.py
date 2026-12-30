"""Validate the new body, shared sensors, and installed model resources."""
from pathlib import Path
import unittest
import math
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import xacro


class TurtleBot4ModelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.share = Path(get_package_share_directory('simulation'))
        cls.robot = ET.fromstring(xacro.process_file(str(cls.share / 'robot/turtlebot4/robot.xacro')).toxml())

    def test_links_form_one_tree_without_duplicate_or_stock_sensor_frames(self):
        links = [link.get('name') for link in self.robot.findall('link')]
        self.assertEqual(len(links), len(set(links)))
        parents = {}
        for joint in self.robot.findall('joint'):
            parent = joint.find('parent').get('link')
            child = joint.find('child').get('link')
            self.assertIn(parent, links)
            self.assertIn(child, links)
            self.assertNotIn(child, parents)
            parents[child] = parent
        self.assertEqual(set(links) - parents.keys(), {'base_link'})
        for child in parents:
            visited = set()
            while child in parents:
                self.assertNotIn(child, visited)
                visited.add(child)
                child = parents[child]
            self.assertEqual(child, 'base_link')
        self.assertTrue({'laser_link', 'gyro_link', 'camera_link', 'camera_optical_link', 'livox_imu_link'} <= set(links))
        self.assertFalse(any(name.startswith(('oakd', 'rplidar')) or name == 'imu_link' for name in links))

    def test_every_mesh_resolves_inside_the_simulation_package(self):
        meshes = self.robot.findall('.//mesh')
        self.assertTrue(meshes)
        for mesh in meshes:
            uri = mesh.get('filename')
            self.assertTrue(uri.startswith('package://simulation/'), uri)
            self.assertTrue((self.share / uri.removeprefix('package://simulation/')).is_file(), uri)

    def test_level_lidar_shares_pitched_sensor_origin(self):
        def mount(name):
            joint = self.robot.find(f"joint[@name='{name}']")
            self.assertEqual(joint.get('type'), 'fixed')
            self.assertEqual(joint.find('parent').get('link'), 'base_link')
            origin = joint.find('origin')
            return tuple(float(v) for v in origin.get('xyz').split()), tuple(
                float(v) for v in origin.get('rpy').split())

        raw, angles = mount('laser_joint')
        level, level_angles = mount('laser_level_joint')
        imu, imu_angles = mount('gyro_joint')
        self.assertEqual(raw, level)
        base = self.robot.find("link[@name='laser_link']/collision")
        center = float(base.find("origin").get("xyz").split()[2])
        depth = float(base.find("geometry/box").get("size").split()[2])
        self.assertAlmostEqual(raw[0] + center + depth / 2, .27)
        self.assertEqual(angles, (0., math.pi / 2, 0.))
        self.assertEqual(level_angles, (0., 0., 0.))
        self.assertEqual(imu_angles, level_angles)
        for a, b, offset in zip(imu, level, (-.283, 0., -.42)):
            self.assertAlmostEqual(a - b, offset)

    def test_imu_inside_chassis(self):
        origin = self.robot.find("joint[@name='gyro_joint']/origin")
        x, y, z = map(float, origin.get('xyz').split())
        self.assertEqual((x, y), (0, 0))
        self.assertAlmostEqual(z - .00445, .18)
        mesh = self.share / 'robot/meshes/top_akm_bs_robot_meshes/gyro_link.STL'
        heights = [z + face[i] for face in struct.iter_unpack('<12fH', mesh.read_bytes()[84:])
                   for i in (5, 8, 11)]
        self.assertGreater(min(heights), .147)
        self.assertLess(max(heights), .232)

    def test_simulation_commands_only_the_two_drive_wheels(self):
        robot = ET.fromstring(xacro.process_file(
            str(self.share / 'robot/turtlebot4/robot.xacro'),
            mappings={'simulation': 'true'}).toxml())
        control = robot.find('ros2_control')
        self.assertIsNotNone(control)
        self.assertEqual({joint.get('name') for joint in control.findall('joint')},
                         {'left_wheel_joint', 'right_wheel_joint'})
        for joint in control.findall('joint'):
            self.assertEqual(joint.find('command_interface').get('name'), 'velocity')

    def test_mast_and_forward_lidar_from_wheel_contact(self):
        def origin(name):
            return self.robot.find(f"joint[@name='{name}']/origin")

        def z(name):
            return float(origin(name).get('xyz').split()[2])

        wheel = self.robot.find("link[@name='left_wheel']/collision/geometry/cylinder")
        ground = z('wheel_drop_left_joint') - float(wheel.get('radius'))
        cap = self.robot.find("link[@name='mast_cap']/visual/geometry/box")
        self.assertAlmostEqual(z('mast_cap_joint') + float(cap.get('size').split()[2])/2 - ground, 1.)
        self.assertAlmostEqual(z('laser_joint') - ground, .6)
        self.assertEqual(list(map(float, origin('laser_joint').get('rpy').split())), [0, math.pi/2, 0])

    def test_sensor_configuration_is_shared_and_only_mounts_are_overridden(self):
        def mount(robot, name):
            return robot.find(f"joint[@name='{name}']/origin").get('xyz')
        original = ET.fromstring(xacro.process_file(str(self.share / 'robot/xacro/robot.xacro')).toxml())
        self.assertEqual(mount(original, 'laser_joint'), '-0.07777 0.00081 0.3842')
        self.assertEqual(mount(original, 'camera_joint'), '0.31239 -3.77e-05 0.1347')
        self.assertEqual(mount(self.robot, 'laser_joint'), '0.283 0 0.60445')
        self.assertEqual(mount(self.robot, 'camera_joint'), '0.13 0 0.325')
        for name in ['mid360_lidar', 'mid360_internal_imu', 'depth_camera_controller', 'imu_plugin']:
            source = original.find(f".//plugin[@name='{name}']")
            target = self.robot.find(f".//plugin[@name='{name}']")
            self.assertIsNotNone(source)
            self.assertIsNotNone(target)
            self.assertEqual(ET.canonicalize(ET.tostring(source, encoding='unicode')), ET.canonicalize(ET.tostring(target, encoding='unicode')))
        self.assertIsNone(self.robot.find('ros2_control'))


if __name__ == '__main__':
    unittest.main()
