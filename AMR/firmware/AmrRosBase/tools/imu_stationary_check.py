#!/usr/bin/env python3
"""Read-only battery-OFF IMU evidence capture. Does not normalize/calibrate or move hardware."""
import argparse
import json
import math
from pathlib import Path
import statistics
import time
from protocol import parse


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--battery-disconnected', action='store_true')
    p.add_argument('--seconds', type=float, default=10)
    args = p.parse_args()
    if not args.battery_disconnected: p.error('Require --battery-disconnected')
    if not 3 <= args.seconds <= 60: p.error('--seconds must be3..60')
    import rclpy
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(); node = rclpy.create_node('amr_stationary_imu_check')
    rows = []; feedback = []; statuses = []; seen = set(); invalid = 0
    def on_imu(msg):
        nonlocal invalid
        kind, data = parse(msg.data)
        if kind != 'I1': return
        if not data['valid'] or not all(math.isfinite(v) for v in data.values()):
            invalid += 1; return
        key = (data['sample_ms'], data['sequence'])
        if key not in seen: seen.add(key); rows.append(data)
    def on_feedback(msg):
        kind, data = parse(msg.data)
        if kind == 'B1':
            feedback.append(data)
            if data['state'] in (5, 6) or data['left_pwm'] or data['right_pwm']:
                raise RuntimeError('Read-only stationary check requires disarmed zero outputs')
    def on_status(msg):
        kind, data = parse(msg.data)
        if kind == 'S1': statuses.append(data)
    subs = [node.create_subscription(String, '/amr/base/imu', on_imu, qos_profile_sensor_data),
            node.create_subscription(String, '/amr/base/feedback', on_feedback, qos_profile_sensor_data),
            node.create_subscription(String, '/amr/base/status', on_status, qos_profile_sensor_data)]
    try:
        end = time.monotonic()+args.seconds
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.05)
        if len(rows) < args.seconds*10 or not feedback or not statuses:
            raise RuntimeError('Insufficient unique IMU/feedback/status observations')
        magnitudes = [math.sqrt(sum(r[k]**2 for k in ('ax', 'ay', 'az'))) for r in rows]
        summary = {'unique_samples': len(rows), 'invalid_messages': invalid,
                   'mean_acceleration_m_s2': statistics.mean(magnitudes),
                   'std_acceleration_m_s2': statistics.pstdev(magnitudes),
                   'mean_acceleration_g': statistics.mean(magnitudes)/9.80665,
                   'raw_means': {k: statistics.mean(r[k] for r in rows) for k in ('ax', 'ay', 'az', 'gx', 'gy', 'gz')},
                   'raw_std': {k: statistics.pstdev(r[k] for r in rows) for k in ('ax', 'ay', 'az', 'gx', 'gy', 'gz')},
                   'max_i2c_errors': max(r['errors'] for r in rows),
                   'max_sensor_interval_ms': max(s['max_sample_ms'] for s in statuses),
                   'actual_watchdog_ms': statuses[-1]['watchdog_ms'],
                   'final_feedback': feedback[-1], 'final_status': statuses[-1],
                   'interpretation': 'Single stationary pose cannot distinguish accelerometer bias from scale error. No correction applied.'}
        root = Path(__file__).resolve().parents[1]/'results'
        root.mkdir(exist_ok=True)
        path = root/f'imu-stationary-{time.strftime("%Y%m%d-%H%M%S")}.json'
        path.write_text(json.dumps({'summary': summary, 'samples': rows}, indent=2)+'\n')
        print(json.dumps(summary, indent=2)); print('Evidence:', path)
    finally:
        node.destroy_node(); rclpy.shutdown()


if __name__ == '__main__': main()
