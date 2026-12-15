"""Redgear input monitor or explicitly enabled, fail-closed commissioning adapter."""
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

from .canonical import load_kinematics
from .joystick import DEFAULT_DEVICE, InputError, Joystick
from .policy import ControllerPolicy


class GamepadNode(Node):
    def __init__(self):
        super().__init__('amr_gamepad')
        self.declare_parameter('device_path', DEFAULT_DEVICE)
        self.declare_parameter('enable_commands', False)
        self.declare_parameter('mapping_verified', False)
        self.declare_parameter('monitor_seconds', 0.0)
        self.enabled = self.get_parameter('enable_commands').value
        verified = self.get_parameter('mapping_verified').value
        self.monitor_seconds = self.get_parameter('monitor_seconds').value
        if self.enabled and not verified:
            raise RuntimeError('Commands blocked: verify physical mapping in monitor mode first')
        if (not math.isfinite(self.monitor_seconds) or self.monitor_seconds < 0
                or self.monitor_seconds > 3600 or (self.enabled and self.monitor_seconds != 0)):
            raise RuntimeError('monitor_seconds must be 0..3600 and zero in command mode')
        self.reader = Joystick(self.get_parameter('device_path').value)
        self.policy = ControllerPolicy(load_kinematics())
        self.failed = False
        self.started = time.monotonic()
        self.last_report = 0.
        self.previous_report = None
        self.live_events = 0
        self.raw = self.create_publisher(Joy, '/amr/gamepad/joy', 10)
        self.diagnostics = self.create_publisher(String, '/amr/gamepad/status', 10)
        self.velocity = self.arm = self.stop = None
        if self.enabled:
            self.velocity = self.create_publisher(Twist, '/amr/gamepad/cmd_vel', 1)
            self.arm = self.create_publisher(Bool, '/amr/gamepad/arm', 1)
            self.stop = self.create_publisher(Bool, '/amr/gamepad/stop', 1)
            self.bridge_sub = self.create_subscription(
                String, '/amr/gamepad/bridge_status',
                lambda msg: self.policy.bridge_status(msg.data, time.monotonic()), 10)
        self.get_logger().info(
            'COMMAND MODE: explicit LB + A required; no automatic arm'
            if self.enabled else
            'MONITOR ONLY: no cmd_vel, arm or stop publishers; no serial access')
        self.get_logger().info('Device: ' + self.reader.name + '; ' + str(self.reader.path))
        self.timer = self.create_timer(0.05, self.tick)

    def send(self, output):
        if not self.enabled:
            return
        msg = Twist()
        msg.linear.x, msg.angular.z = output.linear, output.angular
        # Fresh zero must reach the bridge before the explicit arm edge.
        self.velocity.publish(msg)
        if output.stop:
            self.stop.publish(Bool(data=True))
        if output.arm is not None:
            self.arm.publish(Bool(data=output.arm))

    def tick(self):
        now = time.monotonic()
        self.policy.expire(now)
        updates = []
        if not self.failed:
            try:
                updates = self.reader.poll(now)
                for axes, buttons, live, physical_at in updates:
                    self.policy.update(axes, buttons, physical_at, live=live)
                    self.live_events += int(live)
            except (InputError, OSError) as exc:
                self.failed = True
                self.reader.close()
                self.policy.lock(str(exc) + '; restart required')
                self.get_logger().error(self.policy.reason)
        # Do not replay a pre-read timestamp after an unexpected input-I/O stall.
        now = time.monotonic()
        self.send(self.policy.step(now))
        if updates:
            raw = Joy()
            raw.header.stamp = self.get_clock().now().to_msg()
            raw.axes = list(self.reader.axes)
            raw.buttons = list(self.reader.buttons)
            self.raw.publish(raw)
        if now - self.last_report >= 0.5:
            report = {
                'mode': 'commands' if self.enabled else 'monitor',
                'state': self.policy.stage, 'reason': self.policy.reason,
                'device_failed': self.failed,
                'live_control_events': self.live_events,
                'physical_age_s': (None if self.policy.physical_at is None
                                   else round(now - self.policy.physical_at, 3)),
                'axes': [round(x, 3) for x in self.reader.axes],
                'buttons': self.reader.buttons,
            }
            self.diagnostics.publish(String(data=json.dumps(report)))
            summary = (report['state'], report['reason'], tuple(report['axes']),
                       tuple(report['buttons']), self.failed)
            if summary != self.previous_report:
                self.get_logger().info(json.dumps(report))
                self.previous_report = summary
            self.last_report = now
        if (not self.enabled and self.monitor_seconds > 0
                and now - self.started >= self.monitor_seconds):
            rclpy.shutdown()

    def close(self):
        self.timer.cancel()
        if self.enabled and rclpy.ok():
            self.policy.lock('Operator/process shutdown')
            self.send(self.policy.step(time.monotonic()))
        self.reader.close()


def main(args=None):
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = GamepadNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
