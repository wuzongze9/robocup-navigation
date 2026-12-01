"""Leased, mode-exclusive velocity output for the RoboCup console.

This software gate is not evidence of a tested hardware watchdog or emergency
stop. The base driver must subscribe only to /robocup/base_cmd_vel.
"""

from __future__ import annotations

import json
import math
import threading
import time

from .teleop_policy import guard_mode_limits

try:
    import rclpy
    from rclpy.node import Node
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String
except ImportError as import_error:
    _ROS_ERROR = str(import_error)
    _ROS_AVAILABLE = False
else:
    _ROS_ERROR = None
    _ROS_AVAILABLE = True


class VelocityGuard(Node if _ROS_AVAILABLE else object):
    """One explicit mode and one fresh input may reach the base at a time."""

    def __init__(self):
        if not _ROS_AVAILABLE:
            raise RuntimeError('VelocityGuard requires ROS 2 Humble: ' + str(_ROS_ERROR))
        super().__init__('robocup_velocity_guard')
        defaults = {
            'mode_timeout': 0.50,
            'nav_timeout': 0.35,
            'manual_timeout': 0.50,
            'max_linear_x': 0.15,
            'max_linear_y': 0.10,
            'max_angular_z': 0.40,
            'manual_max_linear_x': 0.40,
            'manual_max_linear_y': 0.10,
            'manual_max_angular_z': 0.80,
            'publish_rate': 20.0,
        }
        self._settings = {}
        for name, default in defaults.items():
            value = float(self.declare_parameter(name, default).value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError(name + ' must be finite and positive')
            self._settings[name] = value
        self._lock = threading.RLock()
        self._depth_required = False
        self._depth_received = None
        self._depth_ready = False
        self._mode = 'idle'
        self._mode_at = None
        self._inputs = {'nav': None, 'manual': None}
        self._input_at = {'nav': None, 'manual': None}
        self._invalid_input = {'nav': False, 'manual': False}
        self._last_output = (0.0, 0.0, 0.0)
        self._sequence = 0
        self.output = self.create_publisher(Twist, '/robocup/base_cmd_vel', 1)
        self.status = self.create_publisher(String, '/robocup/guard_status', 1)
        self.create_subscription(String, '/robocup/control_mode', self.on_mode, 1)
        self.create_subscription(String, '/robocup/depth/status', self.on_depth, 1)
        self.create_subscription(Twist, '/robocup/nav_cmd_vel',
                                 lambda message: self.on_velocity('nav', message), 1)
        self.create_subscription(Twist, '/robocup/manual_cmd_vel',
                                 lambda message: self.on_velocity('manual', message), 1)
        self.timer = self.create_timer(1.0 / self._settings['publish_rate'], self.tick)
        self.publish_zero()

    def _clear_inputs(self):
        for mode in self._inputs:
            self._inputs[mode] = None
            self._input_at[mode] = None
            self._invalid_input[mode] = False

    def on_depth(self, message):
        try:
            status=json.loads(message.data)
            if not isinstance(status,dict) or status.get("protocol")!=1:return
        except (ValueError,TypeError):return
        with self._lock:
            self._depth_received=time.monotonic()
            self._depth_ready=status.get("ready") is True and status.get("calibration_verified") is True

    def on_mode(self, message):
        requested = message.data.strip()
        with self._lock:
            self._depth_required = requested in ('nav_depth', 'manual_depth')
            normalized = requested[:-6] if self._depth_required else requested
            mode = normalized if normalized in ('idle', 'nav', 'manual') else 'idle'
            if mode != self._mode or mode == 'idle':
                self._clear_inputs()
            self._mode = mode
            self._mode_at = time.monotonic()
            if mode == 'idle':
                self.publish_zero()

    def on_velocity(self, mode, message):
        values = (float(message.linear.x), float(message.linear.y), float(message.angular.z))
        with self._lock:
            # Never retain a command from an inactive source for a later takeover.
            if mode != self._mode:
                return
            if not all(math.isfinite(value) for value in values):
                self._inputs[mode] = None
                self._input_at[mode] = None
                self._invalid_input[mode] = True
                self.publish_zero()
                return
            self._inputs[mode] = values
            self._input_at[mode] = time.monotonic()
            self._invalid_input[mode] = False

    @staticmethod
    def _age(timestamp, now):
        return None if timestamp is None else max(0.0, now - timestamp)

    def publish_zero(self):
        self._last_output = (0.0, 0.0, 0.0)
        self.output.publish(Twist())

    def tick(self):
        with self._lock:
            now = time.monotonic()
            mode_age = self._age(self._mode_at, now)
            nav_age = self._age(self._input_at['nav'], now)
            manual_age = self._age(self._input_at['manual'], now)
            effective = self._mode
            reason = 'permitted'
            depth_age = self._age(getattr(self, '_depth_received', None), now)
            depth_ok = bool(getattr(self, '_depth_ready', False) and depth_age is not None and depth_age <= .5)
            requires_depth = getattr(self, '_depth_required', False)
            if mode_age is None or mode_age > self._settings['mode_timeout']:
                effective = 'idle'
                reason = 'mode_heartbeat_expired'
                self._mode = 'idle'
                self._clear_inputs()
            elif requires_depth and not depth_ok:
                effective = 'idle'
                reason = 'depth_not_ready'
                self._clear_inputs()
            elif effective == 'idle':
                reason = 'idle'
            elif self._invalid_input[effective]:
                effective = 'idle'
                reason = 'non_finite_velocity'
            elif self._inputs[effective] is None:
                effective = 'idle'
                reason = 'awaiting_fresh_velocity'
            else:
                input_age = self._age(self._input_at[effective], now)
                if input_age is None or input_age > self._settings[effective + '_timeout']:
                    self._inputs[effective] = None
                    self._input_at[effective] = None
                    reason = effective + '_velocity_expired'
                    effective = 'idle'
            if effective == 'idle':
                self.publish_zero()
            else:
                values = self._inputs[effective]
                active_limits = guard_mode_limits(self._settings)[effective]
                limits = tuple(active_limits[axis] for axis in ('x', 'y', 'yaw'))
                output = tuple(max(-limit, min(limit, value))
                               for value, limit in zip(values, limits))
                message = Twist()
                message.linear.x, message.linear.y, message.angular.z = output
                self.output.publish(message)
                self._last_output = output
            self._sequence += 1
            status = String()
            status.data = json.dumps({
                'protocol': 1, 'ready': not requires_depth or depth_ok,
                'depth_required': requires_depth, 'depth_ready': depth_ok, 'sequence': self._sequence,
                'mode': effective, 'requested_mode': self._mode,
                'reason': reason, 'mode_age': mode_age,
                'nav_age': nav_age, 'manual_age': manual_age,
                'output': {'x': self._last_output[0], 'y': self._last_output[1],
                           'yaw': self._last_output[2]},
                'limits': self._settings,
                'mode_limits': guard_mode_limits(self._settings),
                'hardware_watchdog_verified': False,
            }, allow_nan=False, separators=(',', ':'))
            self.status.publish(status)


def main(args=None):
    if not _ROS_AVAILABLE:
        raise RuntimeError('VelocityGuard requires ROS 2 Humble: ' + str(_ROS_ERROR))
    rclpy.init(args=args)
    node = None
    try:
        node = VelocityGuard()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.publish_zero()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
