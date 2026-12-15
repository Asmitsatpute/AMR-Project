#!/usr/bin/env python3
"""Explicitly operator-triggered diagnostic input for one guarded forward pulse.

This is NOT a teleoperation service. The independent outer guard enforces the
same forward-only cap and deadline. No reconnect/retry, calibration or clearing.
"""
import argparse
from dataclasses import dataclass
import json
import time


@dataclass(frozen=True)
class Action:
    linear: float = 0.0
    arm: object = None
    stop: bool = False


class Sequence:
    def __init__(self, now):
        self.stage = 'WAIT_IDLE'
        self.due = now + 12
        self.stop_pending = False
        self.failure = ''
        self.forward_start = None

    def abort(self, reason):
        self.failure = reason
        self.stage = 'DONE'
        self.stop_pending = True

    def status(self, text, now):
        if self.stage == 'WAIT_IDLE' and text.startswith('IDLE:'):
            self.stage = 'COUNTDOWN'
            self.due = now + 3.0
        elif self.stage == 'WAIT_ARM' and text.startswith('ARMED_IDLE:'):
            self.stage = 'ARMED_DELAY'
            self.due = now + .25
        elif text.startswith(('ARM REJECTED:', 'BLOCKED:')):
            self.abort(text)
        elif (self.stage in ('ARMED_DELAY', 'FORWARD')
              and text.startswith(('DISARMED:', 'WAITING:', 'IDLE:'))):
            self.abort('Bridge disarmed/restarted before completion: ' + text)

    def tick(self, now):
        if self.stop_pending:
            self.stop_pending = False
            return Action(stop=True)
        if self.stage == 'WAIT_IDLE' and now >= self.due:
            self.abort('No idle owned bridge session')
            return self.tick(now)
        if self.stage == 'COUNTDOWN' and now >= self.due:
            self.stage = 'ARM_LOW'
            self.due = now + .2
            return Action(arm=False)
        if self.stage == 'ARM_LOW' and now >= self.due:
            self.stage = 'WAIT_ARM'
            self.due = now + 1.5
            return Action(arm=True)
        if self.stage == 'WAIT_ARM' and now >= self.due:
            self.abort('Arming acknowledgement timeout')
            return self.tick(now)
        if self.stage == 'ARMED_DELAY' and now >= self.due:
            self.stage = 'FORWARD'
            self.forward_start = now
            self.due = now + 1.0
        if self.stage == 'FORWARD':
            if now >= self.due:
                self.stage = 'DONE'
                return Action(stop=True)
            return Action(linear=.05)
        return Action()


def self_test():
    import unittest

    class Tests(unittest.TestCase):
        def armed(self):
            s = Sequence(0.)
            s.status('IDLE: session owned', 0.)
            self.assertIs(s.tick(3.).arm, False)
            self.assertIsNone(s.tick(3.1).arm)
            self.assertIs(s.tick(3.21).arm, True)
            s.status('ARMED_IDLE: acknowledged', 3.4)
            return s

        def test_no_motion_before_status_or_arm(self):
            s = Sequence(0.)
            self.assertEqual(s.tick(1.).linear, 0)
            s = self.armed()
            self.assertEqual(s.tick(3.5).linear, 0)

        def test_one_forward_pulse_and_no_repeat(self):
            s = self.armed()
            self.assertEqual(s.tick(3.66).linear, .05)
            self.assertEqual(s.tick(3.8).linear, .05)
            self.assertEqual(s.tick(4.65).linear, .05)
            self.assertTrue(s.tick(4.67).stop)
            self.assertEqual(s.tick(8.).linear, 0)
            s.status('IDLE: restarted', 9.)
            s.status('ARMED_IDLE: late', 10.)
            self.assertEqual(s.tick(11.).linear, 0)
            self.assertEqual(s.stage, 'DONE')

        def test_arm_timeout_and_no_retry(self):
            s = Sequence(0.); s.status('IDLE: owned', 0.)
            s.tick(3.); s.tick(3.21)
            self.assertTrue(s.tick(5.).stop)
            s.status('ARMED_IDLE: late', 5.1)
            self.assertEqual(s.tick(5.5).linear, 0)

        def test_rejection_and_session_change_stop(self):
            for text in ('ARM REJECTED: fault', 'BLOCKED: owner', 'DISARMED: telemetry stale'):
                s = self.armed(); s.status(text, 3.5)
                self.assertTrue(s.tick(3.6).stop)
                self.assertEqual(s.tick(3.8).linear, 0)

        def test_no_idle_session_never_arms(self):
            s = Sequence(0.)
            self.assertTrue(s.tick(13.).stop)
            self.assertIsNone(s.tick(14.).arm)

    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Tests))
    return 0 if result.wasSuccessful() else 1


def live():
    import rclpy
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String

    class Input(Node):
        def __init__(self):
            super().__init__('amr_explicit_single_forward_input')
            self.sequence = Sequence(time.monotonic())
            self.velocity = self.create_publisher(Twist, '/amr/gamepad/forward_test/raw_cmd_vel', 1)
            self.arm = self.create_publisher(Bool, '/amr/gamepad/arm', 1)
            self.stop = self.create_publisher(Bool, '/amr/gamepad/stop', 1)
            self.report = self.create_publisher(String, '/amr/gamepad/status', 10)
            self.create_subscription(String, '/amr/gamepad/bridge_status',
                lambda msg: self.sequence.status(msg.data, time.monotonic()), 10)
            # A one-time volatile bridge notice can precede DDS discovery. The
            # independent guard repeats only fresh, owned, zero-output readiness.
            self.create_subscription(String, '/amr/gamepad/forward_test/verified_bridge_status',
                lambda msg: self.sequence.status(msg.data, time.monotonic()), 10)
            self.timer = self.create_timer(.02, self.tick)
            self.last_report = 0.

        def tick(self):
            now = time.monotonic()
            action = self.sequence.tick(now)
            msg = Twist(); msg.linear.x = action.linear
            self.velocity.publish(msg)
            if action.stop:self.stop.publish(Bool(data=True))
            if action.arm is not None:self.arm.publish(Bool(data=action.arm))
            if now - self.last_report >= .1:
                self.report.publish(String(data=json.dumps({'mode':'explicit-operator-single-pulse',
                    'state':self.sequence.stage,'reason':self.sequence.failure,
                    'device_failed':False,'linear_request':action.linear})))
                self.last_report = now

        def close(self):
            self.timer.cancel()
            self.velocity.publish(Twist())
            self.stop.publish(Bool(data=True))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Input()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        if rclpy.ok():node.close()
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test',action='store_true')
    parser.add_argument('--operator-triggered',action='store_true')
    args = parser.parse_args()
    if args.self_test:return self_test()
    if not args.operator_triggered:parser.error('Explicit operator-triggered guarded diagnostic required')
    live()
    return 0


if __name__=='__main__':raise SystemExit(main())
