"""Exercise key transitions without starting a ROS graph or requiring a TTY."""
import importlib.util
from pathlib import Path
import unittest

script = Path(__file__).resolve().parents[1] / 'arrow_key_control.py'
spec = importlib.util.spec_from_file_location('arrow_key_control', script)
teleop = importlib.util.module_from_spec(spec)
spec.loader.exec_module(teleop)


class TestKeyboard(unittest.TestCase):
    def setUp(self):
        node = self.node = object.__new__(teleop.ArrowKeyTeleop)
        node.max_linear, node.max_reverse, node.max_angular = 1.0, 0.5, 2.0
        node.linear_step, node.angular_step = 0.1, 0.2
        node.speed, node.yaw, node.key_timeout = 0.3, 0.8, 0.4

    def check(self, key, linear, angular):
        self.node.handle_key(key)
        cmd = self.node.command()
        self.assertEqual((cmd.linear.x, cmd.angular.z), (linear, angular))

    def test_turn_cancels_throttle(self):
        self.check(b'\x1b[A', 0.3, 0.0)
        self.check(b'\x1b[D', 0.0, 0.8)
        self.check(b'\x1b[C', 0.0, -0.8)
        self.check(b'\x1b[B', -0.3, 0.0)
        self.check(b' ', 0.0, 0.0)

    def test_limits_and_key_timeout(self):
        for _ in range(20):
            self.node.handle_key(b'+')
            self.node.handle_key(b']')
        self.check(b'u', 1.0, 2.0)
        self.check(b'l', -0.5, -2.0)
        self.node.deadline = 0.0
        cmd = self.node.command()
        self.assertEqual((cmd.linear.x, cmd.angular.z), (0.0, 0.0))
