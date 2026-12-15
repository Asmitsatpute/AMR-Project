#!/usr/bin/env python3
"""Battery-OFF test for generated forced-zero full-firmware diagnostics only.
Injects TX-ready/TX-completion faults and a CPU hang. Never arms or requests wheels.
"""
import argparse
import json
from pathlib import Path
import secrets
import sys
import time
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'tools'))
from protocol import parse


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--battery-disconnected', action='store_true')
    args = p.parse_args()
    if not args.battery_disconnected: p.error('Require --battery-disconnected; diagnostic firmware must force outputsLOW')
    import rclpy
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(); node = rclpy.create_node('amr_tx_recovery_test')
    latest = {}; received = {}; records = []; observations = []
    owner = secrets.randbits(32) or 1; sequence = 0; token = None
    pub = node.create_publisher(String, '/amr/base/command', qos_profile_sensor_data)
    def callback(msg):
        kind, data = parse(msg.data)
        latest[kind] = data; received[kind] = time.monotonic()
        records.append({'received': time.monotonic(), 'kind': kind, 'data': data})
        if kind == 'B1' and (data['left_pwm'] or data['right_pwm'] or data['state'] in (5, 6)):
            raise RuntimeError('Unexpected armed/nonzero output in zero-only test')
    subs = [node.create_subscription(String, '/amr/base/'+name, callback, qos_profile_sensor_data)
            for name in ('feedback', 'status', 'imu')]
    def wait(predicate, seconds=8, after=None):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.03)
            if all(time.monotonic()-received.get(k, 0) < 1 for k in ('B1', 'I1', 'S1')):
                if (after is None or received['S1'] > after) and predicate(): return
        raise RuntimeError('Expected fresh diagnostic state not received; last='+str(latest))
    def send(text):
        records.append({'sent': time.monotonic(), 'command': text}); pub.publish(String(data=text))
    def claim():
        nonlocal token, sequence
        wait(lambda: latest['I1']['valid'] == 1)
        token = latest['B1']['token']; session = latest['B1']['session']
        if session not in (0, owner): raise RuntimeError('Foreign command owner; no takeover')
        if session == 0:
            sequence = 0; send(f'V1 {token} {owner} 0 HELLO')
            wait(lambda: latest['B1']['session'] == owner)
        else: sequence = latest['B1']['sequence']
    def request(op):
        nonlocal sequence
        sequence += 1; send(f'V1 {token} {owner} {sequence} {op}')
    path = Path(__file__).resolve().parents[1]/'results'/f'tx-recovery-{time.strftime("%Y%m%d-%H%M%S")}.json'
    passed = False
    try:
        claim()
        if latest['B1']['fault'] != 0: raise RuntimeError('Initial fault requires separate inspection')
        for operation, detail in (('DIAG_TX_READY', 3), ('DIAG_TX_COMPLETE', 4)):
            start = time.monotonic(); request(operation)
            wait(lambda: latest['B1']['fault'] == 26 and latest['S1']['first_fault'] == 26
                 and latest['S1']['detail'] == detail, after=start)
            observations.append({'test': operation, 'telemetry_return_s': time.monotonic()-start,
                                 'status': latest['S1'].copy(), 'feedback': latest['B1'].copy()})
            print(f'PASS: {operation} returns/reports TRANSPORT_TX detail{detail}; disarmed/PWM0', flush=True)
            claim() # A logical transport recovery may have renewed the token.
            request('CLEAR') # Explicit acknowledgement of this exact deliberate diagnostic fault.
            wait(lambda: latest['B1']['fault'] == 0)
        claim(); old_token = token; start = time.monotonic(); request('DIAG_HANG')
        wait(lambda: latest['B1']['token'] != old_token and latest['S1']['fault'] == 23
             and int(latest['S1']['reset_bits']) & 2, seconds=15, after=start)
        observations.append({'test': 'DIAG_HANG', 'telemetry_return_s': time.monotonic()-start,
                             'status': latest['S1'].copy(), 'feedback': latest['B1'].copy()})
        print('PASS: FULL micro-ROS firmware recovers after watchdog reset; WATCHDOG_RESET latched, session0/PWM0', flush=True)
        assert latest['B1']['session'] == 0 and latest['B1']['left_target'] == latest['B1']['right_target'] == 0
        passed = True
    finally:
        send('STOP')
        for _ in range(6): rclpy.spin_once(node, timeout_sec=.05)
        if latest.get('B1', {}).get('session') == owner:
            sequence = latest['B1']['sequence']; request('RELEASE')
            for _ in range(12): rclpy.spin_once(node, timeout_sec=.05)
        path.parent.mkdir(exist_ok=True)
        path.write_text(json.dumps({'passed': passed, 'observations': observations, 'records': records}, indent=2)+'\n')
        print('Evidence:', path)
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
