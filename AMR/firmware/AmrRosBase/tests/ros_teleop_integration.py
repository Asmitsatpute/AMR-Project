#!/usr/bin/env python3
"""Isolated ROS2 adapter integration test. FAKE firmware; never uses real Agent/hardware.
Run explicitly with ROS_DOMAIN_ID=221 and source /opt/ros/jazzy/setup.bash.
"""
import os
import signal
import subprocess
import sys
import time
from pathlib import Path
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String, Bool
from geometry_msgs.msg import Twist
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from protocol import FEEDBACK, STATUS


def main():
    # This dedicated domain must not contain a micro-ROS Agent or another robot.
    if os.environ.get('ROS_DOMAIN_ID') != '221':
        raise SystemExit('Require isolated ROS_DOMAIN_ID=221; no Agent/hardware in this domain')
    rclpy.init()
    node = rclpy.create_node('fake_amr_firmware_test')
    feedback = node.create_publisher(String, '/amr/base/feedback', qos_profile_sensor_data)
    status = node.create_publisher(String, '/amr/base/status', qos_profile_sensor_data)
    arm = node.create_publisher(Bool, '/amr/teleop/arm', 1)
    twist = node.create_publisher(Twist, '/cmd_vel', 1)
    commands = []; notices = []
    current = dict(token=123, session=0, sequence=0, state=4, fault=0)
    def command(msg):
        text = msg.data; commands.append(text)
        if text == 'STOP': current['state'] = 4; return
        words = text.split()
        if len(words) < 5: return
        token, owner, seq = map(int, words[1:4]); op = words[4]
        if token != current['token']: return
        if op == 'HELLO': current['session'] = owner; return
        if owner != current['session']: return
        current['sequence'] = seq
        if op == 'ARM': current['state'] = 4 if words[5] == '0' else 5
        elif op == 'WHEELS': current['state'] = 6
        elif op == 'RELEASE': current.update(session=0, token=124, sequence=0)
    sub = node.create_subscription(String, '/amr/base/command', command, qos_profile_sensor_data)
    notice = node.create_subscription(String, '/amr/teleop/status', lambda m: notices.append(m.data), 10)
    process = subprocess.Popen([sys.executable, str(Path(__file__).resolve().parents[1]/'tools/teleop_bridge.py'),
                                '--log', '/tmp/amr-fake-teleop-log.json'])
    def pump(seconds, v=None, omega=0):
        end = time.monotonic()+seconds; next_send = 0
        while time.monotonic() < end:
            if time.monotonic() >= next_send:
                f = dict.fromkeys(FEEDBACK, 0); f.update(current); f.update(heading_fresh=1)
                s = dict.fromkeys(STATUS, 0); s.update({k: v for k, v in current.items() if k in s})
                s.update(calibrated=1, healthy=1)
                feedback.publish(String(data='B1,'+','.join(str(f[k]) for k in FEEDBACK)))
                status.publish(String(data='S1,'+','.join(str(s[k]) for k in STATUS)))
                if v is not None:
                    msg = Twist(); msg.linear.x = float(v); msg.angular.z = float(omega); twist.publish(msg)
                next_send = time.monotonic()+.05
            rclpy.spin_once(node, timeout_sec=.01)
    try:
        pump(2, .1)
        assert current['session'] != 0, notices
        assert not any(' ARM ' in c or ' WHEELS ' in c for c in commands), commands
        pump(.3, 0)
        arm.publish(Bool(data=False)); pump(.2, 0)
        arm.publish(Bool(data=True)); pump(.8, 0)
        assert current['state'] == 5 and any('ARMED_IDLE:' in n for n in notices), notices
        pump(.4, .1)
        assert any(' WHEELS 0 ' in c for c in commands), commands
        # Stop Twist publisher, while fake firmware remains alive. Bridge must STOP.
        pump(.6)
        assert current['state'] == 4 and any('Teleop input stale' in n for n in notices), notices
        count = sum(' WHEELS ' in c for c in commands)
        pump(.3, .1)
        arm.publish(Bool(data=True)); pump(.3, .1)
        assert sum(' WHEELS ' in c for c in commands) == count, commands
        assert current['state'] == 4, current
        print('PASS: isolated fake ROS firmware, no startup motion, explicit zero/arm handshake, kinematics, input-loss STOP, no automatic rearm')
    finally:
        process.send_signal(signal.SIGINT)
        pump(1)
        try: process.wait(timeout=3)
        except subprocess.TimeoutExpired: process.terminate(); process.wait(timeout=3)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
