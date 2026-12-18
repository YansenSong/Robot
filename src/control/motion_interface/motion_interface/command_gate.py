#!/usr/bin/env python3
"""Gate planner commands and publish the canonical real-vehicle Ackermann command.

Input contract (default: /neupan_cmd_vel_raw):
  - linear.x: longitudinal speed in m/s
  - angular.z: front-wheel steering angle in radians

Output contract (default: /ackermann_cmd):
  - linear.x: longitudinal speed in m/s
  - angular.z: front-wheel steering angle in radians

The gate provides the centralized /stop override and a ROS-layer command
watchdog. Hardware limits and STM32 protocol encoding belong to the downstream
STM32 bridge in this package.
"""

import copy
from datetime import datetime, timezone
import os
from pathlib import Path
import uuid
import json
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Bool, String


class MotionCommandGate(Node):
    """Gate planner commands and publish the canonical real-vehicle command."""

    def __init__(self):
        super().__init__('motion_command_gate')

        self.declare_parameter('input_topic', '/neupan_cmd_vel_raw')
        self.declare_parameter('output_topic', '/ackermann_cmd')
        self.declare_parameter('publish_rate', 20.0)
        self.declare_parameter('command_timeout', 0.5)
        self.declare_parameter('navigation_rules_required', False)

        self.input_topic = self.get_parameter('input_topic').value
        self.output_topic = self.get_parameter('output_topic').value
        self.publish_rate = float(self.get_parameter('publish_rate').value)
        self.command_timeout = float(self.get_parameter('command_timeout').value)

        if self.publish_rate <= 0.0:
            raise ValueError('publish_rate must be greater than zero')
        if self.command_timeout <= 0.0:
            raise ValueError('command_timeout must be greater than zero')

        self.pub = self.create_publisher(Twist, self.output_topic, 10)
        self.command_sub = self.create_subscription(
            Twist, self.input_topic, self.command_callback, 10
        )
        self.stop_sub = self.create_subscription(
            Bool, '/stop', self.stop_callback, 10
        )

        self.navigation_rules_required = bool(self.get_parameter('navigation_rules_required').value)
        self.area_control = None
        self.area_received = None
        self.rules_hold = True
        self.rules_received = None
        self.mission_hold = False
        self.create_subscription(String, '/area_rules/control', self.area_callback, 10)
        self.create_subscription(Bool, '/navigation/rules_hold', self.rules_callback, 10)
        self.create_subscription(Bool, '/mission/hold', self.mission_callback, 10)

        self.command_msg: Twist | None = None
        self.last_command_time: Time | None = None
        self.software_stop_request_sub = self.create_subscription(
            String, '/safety/software_stop/request',
            self.software_stop_request_callback, 10
        )
        self.software_stop_state_pub = self.create_publisher(
            String, '/safety/software_stop/state', 10
        )
        self.declare_parameter(
            'software_stop_state_file',
            os.environ.get(
                'SOFTWARE_STOP_STATE_FILE',
                str(Path.home() / '.ros' / 'software_stop.json'),
            ),
        )
        self.software_stop_state_file = Path(
            self.get_parameter('software_stop_state_file').value
        ).expanduser()
        self.software_stop_state = self.load_software_stop_state()
        self.stop_requested = bool(self.software_stop_state['active'])
        self.last_stop_state_publish = 0.0
        self.timeout_active = False

        self.timer = self.create_timer(1.0 / self.publish_rate, self.timer_callback)

        self.get_logger().info(
            f'Motion command gate: {self.input_topic} + /stop -> '
            f'{self.output_topic} (linear.x=speed, angular.z=steering angle)'
        )

    def command_callback(self, msg: Twist):
        if self.stop_requested:
            return
        speed = float(msg.linear.x)
        steering = float(msg.angular.z)
        if not math.isfinite(speed) or not math.isfinite(steering):
            self.get_logger().error(
                'Received non-finite Ackermann command; replacing it with stop'
            )
            self.command_msg = Twist()
        else:
            self.command_msg = msg

        self.last_command_time = self.get_clock().now()
        self.timeout_active = False

    def stop_callback(self, msg: Bool):
        requested = bool(msg.data)
        self.set_software_stop(
            active=requested,
            source='ros_stop_topic',
            reason=(
                'Software stop asserted via /stop=true'
                if requested
                else 'Software stop released via /stop=false'
            ),
            request_id=str(uuid.uuid4()),
        )

    def load_software_stop_state(self):
        try:
            state = json.loads(self.software_stop_state_file.read_text(encoding='utf-8'))
            if not isinstance(state, dict) or not isinstance(state.get('active'), bool):
                raise ValueError('invalid state shape')
            return {
                'active': state['active'],
                'source': str(state.get('source') or 'persistent_state'),
                'reason': str(state.get('reason') or ''),
                'request_id': str(state.get('request_id') or ''),
                'observed_at': str(state.get('observed_at') or ''),
                'result': 'confirmed' if state.get('durable', True) else 'degraded',
                'durable': state.get('durable', True) is True,
            }
        except FileNotFoundError:
            return {
                'active': False,
                'source': 'startup',
                'reason': 'No persisted software stop is active',
                'request_id': '',
                'observed_at': self.utc_now(),
                'result': 'confirmed',
                'durable': True,
            }
        except (OSError, ValueError, TypeError, json.JSONDecodeError) as exc:
            # A damaged/unreadable latch must fail closed. Do not silently
            # resume motion because persistent safety state could not be read.
            return {
                'active': True,
                'source': 'startup_safety_fallback',
                'reason': f'Persisted stop state unavailable: {exc}',
                'request_id': 'startup-state-unreadable',
                'observed_at': self.utc_now(),
                'result': 'degraded',
                'durable': False,
            }

    @staticmethod
    def utc_now():
        return datetime.now(timezone.utc).isoformat().replace('+00:00', 'Z')

    def persist_software_stop_state(self):
        path = self.software_stop_state_file
        path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
        temporary = path.with_name(f'.{path.name}.{uuid.uuid4().hex}.tmp')
        try:
            descriptor = os.open(temporary, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600)
            with os.fdopen(descriptor, 'w', encoding='utf-8') as stream:
                json.dump(self.software_stop_state, stream, sort_keys=True)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temporary, path)
            os.chmod(path, 0o600)
            directory_fd = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            try:
                temporary.unlink()
            except FileNotFoundError:
                pass

    def set_software_stop(self, *, active, source, reason, request_id, result='confirmed'):
        next_state = {
            'active': active,
            'source': source,
            'reason': reason,
            'request_id': request_id,
            'observed_at': self.utc_now(),
            'result': result,
            'durable': True,
        }
        previous_state = self.software_stop_state
        if active:
            # Assert in memory before disk IO so a storage failure never
            # delays the immediate zero-velocity override.
            self.stop_requested = True
            self.command_msg = None
            self.last_command_time = None
            self.pub.publish(Twist())
            self.software_stop_state = next_state
        try:
            self.software_stop_state = next_state
            self.persist_software_stop_state()
        except OSError as exc:
            if not active:
                # A release only takes effect after the cleared state has
                # reached durable storage. Keep the previous stop asserted.
                self.software_stop_state = previous_state
                self.software_stop_state.update({
                    'request_id': request_id,
                    'observed_at': self.utc_now(),
                    'result': 'rejected',
                    'reason': f'Stop remains active; release persistence failed: {exc}',
                })
                self.publish_software_stop_state(force=True)
                self.get_logger().error(f'Software stop release was not persisted: {exc}')
                return
            self.software_stop_state.update({
                'durable': False,
                'result': 'degraded',
                'reason': f'{reason}; stop state persistence failed: {exc}',
            })
            self.get_logger().error(
                f'Software stop state could not be persisted: {exc}'
            )
        else:
            self.software_stop_state = next_state
            self.stop_requested = active
        self.publish_software_stop_state(force=True)
        self.get_logger().warn(
            f'Software stop {"ACTIVE" if active else "RELEASED"}: {reason}'
        )

    def software_stop_request_callback(self, msg: String):
        try:
            request = json.loads(msg.data)
            action = request.get('action')
            request_id = request.get('request_id')
            if action not in {'get_state', 'request_stop', 'request_release'}:
                raise ValueError('Unsupported software stop action')
            if not isinstance(request_id, str) or not request_id or len(request_id) > 128:
                raise ValueError('request_id must be a non-empty string up to 128 characters')
        except (json.JSONDecodeError, AttributeError, TypeError, ValueError) as exc:
            self.get_logger().warn(f'Invalid software stop request: {exc}')
            return

        if action == 'get_state':
            self.software_stop_state['request_id'] = request_id
            self.software_stop_state['result'] = 'confirmed'
            self.software_stop_state['observed_at'] = self.utc_now()
            self.publish_software_stop_state(force=True)
            return

        source = str(request.get('source') or 'web')[:100]
        reason = str(request.get('reason') or '')[:500]
        if action == 'request_stop':
            self.set_software_stop(
                active=True,
                source=source,
                reason=reason or 'Operator requested software stop',
                request_id=request_id,
            )
            return

        self.set_software_stop(
            active=False,
            source=source,
            reason=reason or 'Software stop released by request',
            request_id=request_id,
        )

    def publish_software_stop_state(self, force=False):
        now = time.monotonic()
        if not force and now - self.last_stop_state_publish < 1.0:
            return
        self.last_stop_state_publish = now
        state = dict(self.software_stop_state)
        state['active'] = self.stop_requested
        state['observed_at'] = self.utc_now()
        state['physical_estop'] = {'available': False, 'active': None}
        self.software_stop_state_pub.publish(String(data=json.dumps(state, sort_keys=True)))

    def area_callback(self, msg):
        try:
            control = json.loads(msg.data)
            if not isinstance(control.get('ready'), bool) or not isinstance(control.get('stop'), bool):
                raise ValueError('invalid area state')
            limit = control.get('speed_limit')
            if limit is not None and (isinstance(limit, bool) or not isinstance(limit, (int, float))
                                      or not math.isfinite(limit) or limit <= 0):
                raise ValueError('invalid speed limit')
        except (ValueError, TypeError, AttributeError):
            self.area_control = None
            return
        self.area_control = control
        self.area_received = time.monotonic()

    def rules_callback(self, msg):
        self.rules_hold = bool(msg.data)
        self.rules_received = time.monotonic()

    def mission_callback(self, msg):
        self.mission_hold = bool(msg.data)

    def navigation_blocked(self):
        now = time.monotonic()
        area_required = self.navigation_rules_required or self.area_received is not None
        rules_required = self.navigation_rules_required or self.rules_received is not None
        return (
            self.mission_hold
            or (area_required and (self.area_control is None or self.area_received is None
                or now - self.area_received > 0.5 or not self.area_control['ready']
                or self.area_control['stop']))
            or (rules_required and (self.rules_received is None
                or now - self.rules_received > 0.5 or self.rules_hold))
        )

    def timer_callback(self):
        self.publish_software_stop_state()
        if self.stop_requested or self.navigation_blocked():
            command = Twist()
            source = 'stop'
        elif self.command_msg is None or self.last_command_time is None:
            return
        else:
            age = (
                self.get_clock().now() - self.last_command_time
            ).nanoseconds * 1e-9
            if age > self.command_timeout:
                command = Twist()
                source = 'timeout'
                if not self.timeout_active:
                    self.get_logger().warn(
                        f'Ackermann command timeout ({age:.2f}s > '
                        f'{self.command_timeout:.2f}s); publishing stop'
                    )
                    self.timeout_active = True
            else:
                command = self.command_msg
                source = 'planner'
                self.timeout_active = False

        if source == 'planner' and self.area_control is not None:
            limit = self.area_control['speed_limit']
            if limit is not None and abs(command.linear.x) > limit:
                command = copy.deepcopy(command)
                command.linear.x = math.copysign(limit, command.linear.x)
                # angular.z is a steering angle; preserve it when limiting speed.
        self.pub.publish(command)
        self.get_logger().debug(
            f'[{source}] v={command.linear.x:.2f} m/s, '
            f'steer={command.angular.z:.3f} rad',
            throttle_duration_sec=10.0,
        )


def main(args=None):
    rclpy.init(args=args)
    node = MotionCommandGate()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
