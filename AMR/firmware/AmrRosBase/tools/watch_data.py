#!/usr/bin/env python3
"""Read-only named encoder or IMU display. Does not publish or claim ownership."""
import argparse
import json
import time
from protocol import parse, STATES, FAULTS


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('data', choices=('encoders', 'imu'))
    args = parser.parse_args()
    import rclpy
    from std_msgs.msg import String
    from rclpy.qos import qos_profile_sensor_data
    rclpy.init(); node = rclpy.create_node('amr_watch_'+args.data)
    latest = None; received = 0.
    topic = '/amr/base/feedback' if args.data == 'encoders' else '/amr/base/imu'
    def callback(msg):
        nonlocal latest, received
        try: kind, latest = parse(msg.data)
        except ValueError as exc:
            print('INVALID:', exc, flush=True); latest = None; return
        received = time.monotonic()
    def display():
        if latest is None or time.monotonic()-received > 1:
            print('STALE / WAITING: '+topic, flush=True); return
        d = latest
        if args.data == 'encoders':
            output = {'time_ms': d['time_ms'], 'left_ticks': d['left_ticks'], 'right_ticks': d['right_ticks'],
                      'left_rad_s': d['left_rad_s'], 'right_rad_s': d['right_rad_s'],
                      'left_pwm': d['left_pwm'], 'right_pwm': d['right_pwm'],
                      'state': STATES[int(d['state'])], 'fault': FAULTS[int(d['fault'])]}
        else:
            output = {'sample_ms': d['sample_ms'], 'valid': d['valid'], 'sequence': d['sequence'],
                      'acceleration_m_s2': [d['ax'], d['ay'], d['az']],
                      'gyro_rad_s': [d['gx'], d['gy'], d['gz']], 'temperature_C': d['temperature'],
                      'errors': d['errors']}
        print(json.dumps(output), flush=True)
    sub = node.create_subscription(String, topic, callback, qos_profile_sensor_data)
    timer = node.create_timer(.5, display)
    print('READ ONLY: '+topic, flush=True)
    if args.data == 'imu': print('Acceleration is uncalibrated and includes gravity.', flush=True)
    try: rclpy.spin(node)
    except KeyboardInterrupt: pass
    finally:
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
