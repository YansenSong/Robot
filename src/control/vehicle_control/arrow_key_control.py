#!/usr/bin/env python3
"""Terminal differential-drive control. Publish Twist on /cmd_vel through the mux."""
import os
import select
import sys
import termios
import time
import tty

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

# Each motion key selects both axes. Steering cannot retain a previous throttle.
MOTION = {
    b'w': (1, 0), b's': (-1, 0), b'a': (0, 1), b'd': (0, -1),
    b'\x1b[A': (1, 0), b'\x1b[B': (-1, 0),
    b'\x1b[D': (0, 1), b'\x1b[C': (0, -1),
    b'u': (1, 1), b'o': (1, -1), b'j': (-1, 1), b'l': (-1, -1),
}


class ArrowKeyTeleop(Node):
    def __init__(self):
        super().__init__('arrow_key_teleop')
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.max_linear = self.declare_parameter('max_linear', 1.0).value
        self.max_reverse = self.declare_parameter('max_reverse', 0.5).value
        self.max_angular = self.declare_parameter('max_angular', 2.0).value
        self.linear_step = self.declare_parameter('linear_step', 0.1).value
        self.angular_step = self.declare_parameter('angular_step', 0.2).value
        self.key_timeout = self.declare_parameter('key_timeout', 0.4).value
        self.speed = min(0.3, self.max_linear)
        self.yaw = min(0.8, self.max_angular)
        self.direction = (0, 0)
        self.deadline = 0.0
        self.running = True
        self.pending = b''
        self.settings = None
        self.status = None
        owner = os.environ.get('MAPPING_LAUNCH_PID')
        self.owner_path = f'/proc/{int(owner)}' if owner else None
        if owner:
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_sensor_data
            self.get_logger().info('Waiting for FAST-LIO /Odometry. Keep the robot still.')
            self.ready_sub = self.create_subscription(
                Odometry, '/Odometry', self.mapping_ready, qos_profile_sensor_data)
        else:
            self.start_keyboard()

    def mapping_ready(self, _msg):
        self.destroy_subscription(self.ready_sub)
        self.start_keyboard()

    def start_keyboard(self):
        print(f"""
  DIFFERENTIAL DRIVE   |   hold a motion key to drive
  ↑ W / ↓ S   forward / reverse       ← A / → D   spin left / right
  U / O       forward arcs            J / L       reverse arcs
  + / -       speed (m/s)             ] / [       yaw rate (rad/s)
  Space       stop                    Q           quit
  Limits: +{self.max_linear:.1f} / -{self.max_reverse:.1f} m/s, ±{self.max_angular:.1f} rad/s
  Stop command after {self.key_timeout:.2f} s without repeated input.
""", flush=True)
        self.fd = sys.stdin.fileno()
        self.settings = termios.tcgetattr(self.fd)
        tty.setcbreak(self.fd)
        self.timer = self.create_timer(0.05, self.tick)

    def handle_key(self, key):
        key = key if key.startswith(b'\x1b') else key.lower()
        if key in MOTION:
            self.direction = MOTION[key]
            self.deadline = time.monotonic() + self.key_timeout
        elif key in (b'+', b'=', b'-'):
            step = -self.linear_step if key == b'-' else self.linear_step
            self.speed = min(self.max_linear, max(self.linear_step, round(self.speed + step, 6)))
        elif key in (b'[', b']'):
            step = -self.angular_step if key == b'[' else self.angular_step
            self.yaw = min(self.max_angular, max(self.angular_step, round(self.yaw + step, 6)))
        else:
            self.direction = (0, 0)
            if key in (b'q', b'\x03', b''):
                self.running = False

    def command(self):
        if time.monotonic() >= self.deadline:
            self.direction = (0, 0)
        linear, turn = self.direction
        msg = Twist()
        msg.linear.x = max(-self.max_reverse, linear * self.speed)
        msg.angular.z = turn * self.yaw
        return msg

    def tick(self):
        if select.select([self.fd], [], [], 0)[0]:
            data = os.read(self.fd, 128)
            if not data:
                self.running = False
                return
            for byte in data:
                self.pending += bytes([byte])
                if self.pending in (b'\x1b', b'\x1b['):
                    continue
                self.handle_key(self.pending)
                self.pending = b''
                if not self.running:
                    break
        msg = self.command()
        self.pub.publish(msg)
        status = (f'  SET {self.speed:.1f} m/s | {self.yaw:.1f} rad/s    '
                  f'CMD v={msg.linear.x:+.1f} m/s   ω={msg.angular.z:+.1f} rad/s')
        if self.status != status:
            print('\r' + status, end='', flush=True)
            self.status = status


def main():
    rclpy.init()
    node = ArrowKeyTeleop()
    try:
        while rclpy.ok() and node.running and (not node.owner_path or os.path.exists(node.owner_path)):
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        if node.settings is not None:
            termios.tcsetattr(node.fd, termios.TCSADRAIN, node.settings)
            if rclpy.ok():
                node.pub.publish(Twist())
            print()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
