#!/usr/bin/env python3
"""Publish validated S21C frames as six distances in millimeters."""

from contextlib import ExitStack
import os
import select
import termios
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import UInt16MultiArray

from s21c_serial_check import decode_frames, open_serial


class S21CUltrasonicNode(Node):
    def __init__(self):
        super().__init__('s21c_ultrasonic')
        self.port = self.declare_parameter('port', '/dev/ttyACM0').value
        self.publisher = self.create_publisher(
            UInt16MultiArray, 'ultrasonic/distances_mm', qos_profile_sensor_data
        )
        self.serial = ExitStack()
        self.fd = None
        self.buffer = bytearray()
        self.retry_at = 0.0
        self.create_timer(0.01, self.poll_serial)

    def poll_serial(self):
        now = time.monotonic()
        if now < self.retry_at:
            return

        try:
            if self.fd is None:
                self.fd = self.serial.enter_context(open_serial(self.port))
                self.get_logger().info(f'Opened {self.port} at 115200 8N1')

            if not select.select([self.fd], [], [], 0)[0]:
                return
            chunk = os.read(self.fd, 4096)
            if not chunk:
                raise OSError('serial device disconnected')
        except (OSError, termios.error) as error:
            self.get_logger().warning(f'{self.port}: {error}; retrying in 1 s')
            self.close_serial()
            self.retry_at = now + 1.0
            return

        self.buffer.extend(chunk)
        for distances in decode_frames(self.buffer):
            self.publisher.publish(UInt16MultiArray(data=list(distances)))

    def close_serial(self):
        self.fd = None
        self.buffer.clear()
        try:
            self.serial.close()
        except (OSError, termios.error) as error:
            self.get_logger().warning(f'{self.port}: {error}')


def main():
    rclpy.init()
    node = S21CUltrasonicNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close_serial()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
