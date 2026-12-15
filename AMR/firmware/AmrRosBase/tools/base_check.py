#!/usr/bin/env python3
"""Monitor by default. Optional battery-OFF calibration/explicit fault clear. Never arms."""
import argparse
import json
from pathlib import Path
import secrets
import time
from protocol import parse, STATES, FAULTS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--calibrate', action='store_true')
    group.add_argument('--clear-fault', action='store_true', help='Acknowledge an INSPECTED fault; never arms')
    group.add_argument('--stop', action='store_true', help='Send STOP only; never claims ownership')
    parser.add_argument('--battery-disconnected', action='store_true')
    parser.add_argument('--seconds', type=float, default=8)
    parser.add_argument('--log', type=Path)
    args = parser.parse_args()
    if (args.calibrate or args.clear_fault) and not args.battery_disconnected:
        parser.error('Calibration/clear require --battery-disconnected')
    if not 1 <= args.seconds <= 120:
        parser.error('--seconds must be1..120')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from std_msgs.msg import String
    rclpy.init()
    node = rclpy.create_node('amr_ros_base_check')
    latest = {}; received = {}; rows = []
    def callback(msg):
        try:
            kind, data = parse(msg.data)
        except ValueError as exc:
            node.get_logger().error(str(exc)); return
        latest[kind] = data; received[kind] = time.monotonic()
        rows.append({'received_monotonic': time.monotonic(), 'kind': kind, 'data': data})
    subscriptions = [node.create_subscription(String, f'/amr/base/{topic}', callback, qos_profile_sensor_data)
                     for topic in ('feedback', 'imu', 'status')]
    publisher = node.create_publisher(String, '/amr/base/command', qos_profile_sensor_data)
    def send(text):
        publisher.publish(String(data=text))
    def wait(predicate, seconds=4):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)
            if predicate(): return
        raise RuntimeError('Expected fresh acknowledgement not received')
    def fresh(kind):
        return kind in received and time.monotonic()-received[kind] < 1
    owner = secrets.randbits(32) or 1
    sequence = 0; token = None; claimed = False
    def request(operation):
        nonlocal sequence
        sequence += 1
        send(f'V1 {token} {owner} {sequence} {operation}')
    try:
        wait(lambda: fresh('S1') and fresh('B1'), 10)
        status = latest['S1']; feedback = latest['B1']
        print(f"State={STATES[int(status['state'])]} fault={FAULTS[int(status['fault'])]} "
              f"calibrated={int(status['calibrated'])} healthy={int(status['healthy'])}", flush=True)
        if args.stop:
            send('STOP')
            wait(lambda: fresh('B1') and latest['B1']['state'] in (2, 4, 7)
                 and latest['B1']['left_pwm'] == latest['B1']['right_pwm'] == 0)
            print('STOP acknowledged: outputs disabled (coasting, not a brake).')
        elif args.calibrate or args.clear_fault:
            if feedback['state'] not in (2, 4, 7) or feedback['left_pwm'] or feedback['right_pwm']:
                raise RuntimeError('Outputs are not disarmed/zero')
            if status['session'] != 0:
                raise RuntimeError('Another session owns firmware; do not take over. Owner must RELEASE or MCU must reset.')
            token = status['token']
            send(f'V1 {token} {owner} 0 HELLO')
            wait(lambda: fresh('S1') and latest['S1']['session'] == owner)
            claimed = True
            if args.clear_fault:
                request('CLEAR')
                wait(lambda: fresh('S1') and latest['S1']['fault'] == 0)
                print('Fault cleared; outputs remain disabled. Calibration may still be required.')
            else:
                if status['fault'] != 0:
                    raise RuntimeError('Inspect fault, then explicitly --clear-fault. No automatic acknowledgement.')
                print('Keep sensor/chassis stationary, level, +Z up.', flush=True)
                request('CAL')
                wait(lambda: fresh('S1') and latest['S1']['state'] == 3)
                wait(lambda: fresh('S1') and (latest['S1']['state'] == 7 or latest['S1']['calibrated'] == 1), 6)
                if latest['S1']['fault'] != 0:
                    raise RuntimeError(FAULTS[int(latest['S1']['fault'])])
                print('Calibration passed. No ARM, wheel or angle command sent.')
        else:
            end = time.monotonic()+args.seconds
            while time.monotonic() < end:
                rclpy.spin_once(node, timeout_sec=.1)
            if not fresh('S1') or not fresh('B1'):
                raise RuntimeError('Telemetry stale; monitor sent no commands')
        return 0
    except (RuntimeError, KeyboardInterrupt) as exc:
        print(f'FAILED: {exc}', flush=True)
        return 1
    finally:
        if claimed:
            # No motion is ever requested. STOP cancels any pending calibration.
            send('STOP')
            for _ in range(5): rclpy.spin_once(node, timeout_sec=.05)
            request('RELEASE')
            for _ in range(12): rclpy.spin_once(node, timeout_sec=.05)
        path = args.log or Path(__file__).resolve().parents[1]/'results'/f'check-{time.strftime("%Y%m%d-%H%M%S")}.json'
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(rows, indent=2, allow_nan=True)+'\n')
        print(f'Log: {path}')
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
