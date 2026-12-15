"""Read-only UNO checks. Stop the ROS bridge before running."""
import argparse
import math
import serial
import statistics as stats
import time
from pathlib import Path
import yaml

parser = argparse.ArgumentParser()
parser.add_argument('mode', choices=['gyro', 'wheels'])
parser.add_argument('--port', default='/dev/serial/by-id/usb-Arduino_UNO_WiFi_R4_CMSIS-DAP_B43A45355BE4-if01')
args = parser.parse_args()
with serial.Serial(args.port, 115200, timeout=1, exclusive=True) as port:
    port.reset_input_buffer()

    def sample(seconds):
        ticks, imu = [], []
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            f = port.readline().split()
            if len(f)==3 and f[0]==b'E':
                ticks.append(tuple(map(int, f[1:])))
            if len(f)==7 and f[0]==b'I':
                imu.append(tuple(map(float, f[1:])))
        if len(ticks)<15*seconds or len(imu)<15*seconds:
            raise SystemExit('Missing sensor samples')
        return ticks, imu

    if args.mode == 'wheels':
        for side, expected in [('left',(96,0)), ('right',(0,96))]:
            input(f'Press Enter, then turn ONLY the {side} wheel forward ONE revolution in 12 seconds: ')
            ticks, _ = sample(12)
            delta = tuple(b-a for a,b in zip(ticks[0],ticks[-1]))
            print(side, 'measured', delta, 'expected', expected,
                  'PASS' if all(abs(a-b)<=2 for a,b in zip(delta,expected)) else 'CHECK')
    else:
        ticks, imu = sample(12)
        axes = list(zip(*imu))
        means = list(map(stats.mean, axes))
        std = list(map(stats.stdev, axes))
        print(len(imu), 'samples; ticks', ticks[0], ticks[-1], 'mean', means, 'std', std)
        if len(set(ticks))!=1 or max(std[3:])>.01 or max(std[:3])>.2 or max(map(abs,means[3:]))>.15:
            raise SystemExit('Not stationary; calibration not saved')
        data = {'amr_serial': {'ros__parameters': {'gyro_bias': means[3:]}}}
        Path(__file__).with_name('gyro.yaml').write_text(yaml.safe_dump(data))
        _, check = sample(4)
        print('Independent corrected gyro mean rad/s:',
              [stats.mean(col)-bias for col,bias in zip(list(zip(*check))[3:], means[3:])])
        print('Gravity magnitude:', math.hypot(*means[:3]), 'm/s^2; acceleration excluded from EKF')
