#!/usr/bin/env python3
"""Battery-OFF regression: queued ZERO after armed-idle expiry. Never requests wheel motion."""
import argparse
import json
from pathlib import Path
import secrets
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
    from std_msgs.msg import String
    rclpy.init(); node = rclpy.create_node('amr_late_zero_regression')
    feedback = {}; received = 0.; rows = []; commands = []
    owner = secrets.randbits(32) or 1; token = None; sequence = 0; passed = False
    pub = node.create_publisher(String, '/amr/base/command', qos_profile_sensor_data)
    def callback(msg):
        nonlocal received
        kind, data = parse(msg.data)
        if kind != 'B1': return
        feedback.update(data); received = time.monotonic(); rows.append(data)
        if data['left_pwm'] or data['right_pwm'] or data['left_target'] or data['right_target']:
            raise RuntimeError('NONZERO OUTPUT/TARGET in zero-only validation')
    sub = node.create_subscription(String, '/amr/base/feedback', callback, qos_profile_sensor_data)
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.02)
    def wait(predicate, seconds=3):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            spin(.02)
            if time.monotonic()-received < .3 and predicate(): return
        raise RuntimeError('Missing fresh acknowledgement: '+str(feedback))
    def send(text):
        commands.append({'time': time.monotonic(), 'text': text}); pub.publish(String(data=text))
    def request(op, ack=False):
        nonlocal sequence
        sequence += 1; send(f'V1 {token} {owner} {sequence} {op}')
        if ack: wait(lambda: feedback['sequence'] >= sequence)
    def arm_zero():
        request('ARM 0', True); assert feedback['state'] == 4
        request('ARM 1', True); assert feedback['state'] == 5
        request('ZERO', True); assert feedback['state'] == 5
    try:
        wait(lambda: bool(feedback) and pub.get_subscription_count() > 0, 8)
        if feedback['fault'] or feedback['state'] != 4 or not feedback['heading_fresh'] or feedback['session']:
            raise RuntimeError('Fresh calibrated disarmed owner-free firmware required')
        token = feedback['token']; send(f'V1 {token} {owner} 0 HELLO')
        wait(lambda: feedback['session'] == owner)
        arm_zero(); started = time.monotonic(); saw_expiry = False
        while time.monotonic()-started < 5.5:
            request('ZERO'); spin(.08)
            if feedback['fault'] != 0: raise RuntimeError('Idle expiry latched a fault: '+str(feedback))
            if feedback['state'] == 4: saw_expiry = True
        assert saw_expiry and feedback['state'] == 4
        # Ack a specifically late packet AFTER confirmed expiry, not only packets near the boundary.
        request('ZERO', True)
        assert feedback['state'] == 4 and feedback['fault'] == 0
        spin(.3); assert feedback['state'] == 4
        print('PASS:5s idle expiry retained; queued/late ZERO acknowledged without fault, permission or output', flush=True)
        arm_zero()
        print('PASS: a NEW explicit ARM0/ARM1/ZERO handshake still works; targets/PWM0 throughout', flush=True)
        passed = True
    finally:
        send('STOP'); spin(.3)
        if feedback.get('session') == owner and feedback.get('state') in (2, 4, 7):
            sequence = feedback['sequence']; request('RELEASE'); spin(.7)
        path = Path(__file__).resolve().parents[1]/'results'/f'late-zero-{time.strftime("%Y%m%d-%H%M%S")}.json'
        path.write_text(json.dumps({'passed': passed, 'commands': commands, 'feedback': rows}, indent=2)+'\n')
        print('Evidence:', path)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
