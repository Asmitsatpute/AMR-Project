#!/usr/bin/env python3
"""Explicit battery-OFF ZERO-only adapter/MCU watchdog validation. Never requests wheel motion."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from protocol import parse


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--battery-disconnected', action='store_true')
    args = parser.parse_args()
    if not args.battery_disconnected: parser.error('Require --battery-disconnected')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String, Bool
    from geometry_msgs.msg import Twist
    rclpy.init(); node = rclpy.create_node('amr_live_zero_test')
    observed = {}; records = []; commands = []; notices = []; received = 0.
    def feedback(msg):
        nonlocal received
        kind, data = parse(msg.data)
        if kind != 'B1': return
        observed.update(data); received = time.monotonic(); records.append(data)
        if data['left_pwm'] != 0 or data['right_pwm'] != 0:
            raise RuntimeError('NONZERO PWM DURING ZERO TEST: cut motor power')
    def command(msg):
        commands.append(msg.data)
        if ' WHEELS ' in msg.data or ' ANGLE ' in msg.data:
            raise RuntimeError('Unexpected motion request during zero test')
    sub = node.create_subscription(String, '/amr/base/feedback', feedback, qos_profile_sensor_data)
    cmd = node.create_subscription(String, '/amr/base/command', command, qos_profile_sensor_data)
    status = node.create_subscription(String, '/amr/teleop/status', lambda m: notices.append(m.data), 10)
    twist = node.create_publisher(Twist, '/amr/test_zero_twist', 1)
    arm = node.create_publisher(Bool, '/amr/teleop/arm', 1)
    root = Path(__file__).resolve().parents[1]
    log = root/'results'/f'live-teleop-zero-{time.strftime("%Y%m%d-%H%M%S")}.json'
    bridge_log = log.with_suffix('.bridge.log')
    stream = bridge_log.open('w')
    process = subprocess.Popen([sys.executable, str(root/'tools/teleop_bridge.py'),
                                '--cmd-topic', '/amr/test_zero_twist'], stdout=stream, stderr=subprocess.STDOUT)
    def pump(seconds, zeros=True):
        end = time.monotonic()+seconds; next_zero = 0
        while time.monotonic() < end:
            if zeros and time.monotonic() >= next_zero:
                twist.publish(Twist()); next_zero = time.monotonic()+.05
            rclpy.spin_once(node, timeout_sec=.01)
    def wait(predicate, seconds=4, zeros=True):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            pump(.05, zeros)
            if time.monotonic()-received < .3 and predicate(): return
        raise RuntimeError('Expected fresh zero-test state was not acknowledged: '+str(observed))
    try:
        wait(lambda: any('IDLE: session owned' in n for n in notices), 5)
        arm.publish(Bool(data=False)); pump(.2)
        arm.publish(Bool(data=True)); wait(lambda: observed.get('state') == 5)
        pump(.3)
        assert all(r['left_target'] == r['right_target'] == 0 for r in records)
        wait(lambda: observed.get('state') == 4, 2, zeros=False)
        assert any('Teleop input stale' in n for n in notices)
        print('PASS: real MCU zero-only arm handshake; stale Twist disarms, PWM0 throughout', flush=True)
        pump(.3)
        arm.publish(Bool(data=False)); pump(.2)
        arm.publish(Bool(data=True)); wait(lambda: observed.get('state') == 5)
        os.kill(process.pid, signal.SIGSTOP)
        wait(lambda: observed.get('state') == 7 and observed.get('fault') == 1, 2)
        print('PASS: paused bridge triggers real MCU COMMAND_TIMEOUT; ZERO targets/PWM throughout', flush=True)
        os.kill(process.pid, signal.SIGCONT); pump(.4)
        log.write_text(json.dumps({'passed': True, 'commands': commands, 'notices': notices,
                                   'feedback': records}, indent=2)+'\n')
        print('Evidence:', log)
    finally:
        os.kill(process.pid, signal.SIGCONT)
        process.send_signal(signal.SIGINT); pump(1, zeros=False)
        try: process.wait(timeout=3)
        except subprocess.TimeoutExpired: process.terminate(); process.wait(timeout=3)
        stream.close(); node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
