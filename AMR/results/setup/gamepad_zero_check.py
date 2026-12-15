#!/usr/bin/env python3
"""Battery-off controller integration: forward ONLY zero Twist, never motion.

Operator supplies physical A/LB/B inputs. This harness never publishes ARM,
calibration, fault-clear, wheel or angle commands. It stops both child nodes on
completion/error/timeout and preserves telemetry and protocol evidence.
"""
import json
import math
import os
from pathlib import Path
import runpy
import signal
import subprocess
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Joy
from std_msgs.msg import Bool, String

# Noninteractive shell background jobs may inherit SIGINT ignored. Restore it
# in this supervisor and in each child so shutdown reaches the existing finally.
signal.signal(signal.SIGINT, signal.default_int_handler)

RAW = '/amr/gamepad/commissioning/raw_cmd_vel'
ZERO = '/amr/gamepad/commissioning/zero_cmd_vel'


def is_zero(msg):
    values = (msg.linear.x, msg.linear.y, msg.linear.z,
              msg.angular.x, msg.angular.y, msg.angular.z)
    return all(math.isfinite(x) and x == 0 for x in values)


# Prove the guard predicate without creating any ROS nodes or publishers.
assert is_zero(Twist())
for value in (.01, -.01, float('nan'), float('inf')):
    msg = Twist(); msg.linear.x = value
    assert not is_zero(msg)
msg = Twist(); msg.angular.z = .01
assert not is_zero(msg)

ROOT = Path.home() / 'AMR/results/setup'
STAMP = time.strftime('%Y%m%d-%H%M%S')
EVENTS = ROOT / ('gamepad-zero-events-' + STAMP + '.jsonl')
RESULT = ROOT / ('gamepad-zero-result-' + STAMP + '.json')
CURRENT = ROOT / 'gamepad-zero-current-status.json'
TOOLS = Path(get_package_share_directory('amr_base_ros')) / 'tools'
parse = runpy.run_path(str(TOOLS / 'protocol.py'))['parse']


class Guard(Node):
    def __init__(self):
        super().__init__('amr_gamepad_zero_only_guard')
        self.log = EVENTS.open('w')
        self.latest = {}
        self.received = {}
        self.last_buttons = [0] * 11
        self.armed_count = 0
        self.episode_stops = {}
        self.blocked_nonzero = 0
        self.unsafe_commands = []
        self.failures = []
        self.bridge = ''
        self.mapper = {}
        self.previous_report = 0.
        self.started = time.monotonic()
        self.finished = False
        self.zero = self.create_publisher(Twist, ZERO, 1)
        self.stop = self.create_publisher(Bool, '/amr/gamepad/stop', 1)
        self.create_subscription(Twist, RAW, self.on_twist, 1)
        self.create_subscription(Joy, '/amr/gamepad/joy', self.on_joy, 10)
        self.create_subscription(String, '/amr/gamepad/status', self.on_mapper, 10)
        self.create_subscription(String, '/amr/gamepad/bridge_status', self.on_bridge, 10)
        self.create_subscription(String, '/amr/base/command', self.on_command, qos_profile_sensor_data)
        for kind, topic in [('B1', 'feedback'), ('S1', 'status')]:
            self.create_subscription(String, '/amr/base/' + topic,
                                     lambda msg, k=kind: self.on_telemetry(k, msg), qos_profile_sensor_data)

    def record(self, kind, value):
        self.log.write(json.dumps({'monotonic': time.monotonic(), 'kind': kind, 'value': value}) + '\n')
        self.log.flush()

    def fail(self, reason):
        if reason not in self.failures:
            self.failures.append(reason)
            self.record('failure', reason)
        self.stop.publish(Bool(data=True))
        self.finished = True

    def on_twist(self, msg):
        if is_zero(msg):
            self.zero.publish(Twist())
        else:
            self.blocked_nonzero += 1
            self.record('blocked_nonzero', [msg.linear.x, msg.angular.z])
            self.stop.publish(Bool(data=True))
            # No nonzero value is ever copied to the bridge input.

    def on_joy(self, msg):
        self.record('joy', {'axes': list(msg.axes), 'buttons': list(msg.buttons)})
        if len(msg.buttons) != 11:
            self.fail('Unexpected Joy layout')
            return
        if self.armed_count and str(self.armed_count) not in self.episode_stops:
            if self.last_buttons[4] and not msg.buttons[4]:
                self.episode_stops[str(self.armed_count)] = 'LB release'
            elif not self.last_buttons[1] and msg.buttons[1]:
                self.episode_stops[str(self.armed_count)] = 'B STOP'
        self.last_buttons = list(msg.buttons)

    def on_mapper(self, msg):
        self.mapper = json.loads(msg.data)
        self.record('mapper', self.mapper)
        if self.mapper.get('device_failed'):
            self.fail('Controller reader failed')

    def on_bridge(self, msg):
        self.bridge = msg.data
        self.record('bridge', msg.data)
        if msg.data.startswith('ARMED_IDLE:'):
            self.armed_count += 1
        if msg.data.startswith(('ARM REJECTED:', 'BLOCKED:')):
            self.fail(msg.data)

    def on_command(self, msg):
        self.record('firmware_command', msg.data)
        parts = msg.data.split()
        op = parts[4] if len(parts) >= 5 and parts[0] == 'V1' else parts[0] if parts else ''
        if op not in {'HELLO', 'ARM', 'ZERO', 'STOP', 'RELEASE'}:
            self.unsafe_commands.append(msg.data)
            self.fail('Unexpected operation in zero-only check: ' + op)

    def on_telemetry(self, kind, msg):
        try:
            got, data = parse(msg.data)
            assert got == kind
        except (ValueError, AssertionError):
            self.fail('Invalid firmware telemetry')
            return
        self.latest[kind] = data
        self.received[kind] = time.monotonic()
        self.record(kind, data)
        if data['fault'] != 0:
            self.fail('Firmware fault ' + str(data['fault']))
        if kind == 'B1' and (data['state'] == 6 or any(data[k] != 0 for k in
                ('left_target', 'right_target', 'left_pwm', 'right_pwm'))):
            self.fail('Nonzero/ACTIVE firmware state observed')

    def status(self):
        b = self.latest.get('B1', {})
        return {'read_only_motion_guard': True,
                'elapsed_s': round(time.monotonic() - self.started, 1),
                'handshakes': self.armed_count, 'stop_events': self.episode_stops,
                'blocked_nonzero_requests': self.blocked_nonzero,
                'unsafe_firmware_commands': self.unsafe_commands,
                'failures': self.failures, 'bridge': self.bridge,
                'mapper': self.mapper, 'feedback': b,
                'events_file': str(EVENTS), 'result_file': str(RESULT)}

    def check(self):
        now = time.monotonic()
        if now - self.started > 15:
            if any(kind not in self.received or now - self.received[kind] > limit
                   for kind, limit in [('B1', .6), ('S1', 1.5)]):
                self.fail('Firmware telemetry stale')
        if self.armed_count >= 2 and {'LB release', 'B STOP'} <= set(self.episode_stops.values()):
            if self.latest.get('B1', {}).get('state') == 4:
                self.finished = True
        if now - self.previous_report >= .5:
            tmp = CURRENT.with_suffix('.tmp')
            tmp.write_text(json.dumps(self.status(), indent=2) + '\n')
            tmp.replace(CURRENT)
            self.previous_report = now


def executable(package, name):
    return str(Path(get_package_prefix(package)) / 'lib' / package / name)


if os.environ.get('ROS_DOMAIN_ID', '0') != '0':
    raise RuntimeError('MCU requires ROS_DOMAIN_ID=0 for this check')
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
node = Guard()
children = []
handles = []
try:
    # Discovery check before creating the one permitted firmware command owner.
    until = time.monotonic() + 10
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)
        now = time.monotonic()
        if all(k in node.received and now - node.received[k] < age
               for k, age in [('B1', .6), ('S1', 1.5)]):
            break
    s, b = node.latest.get('S1', {}), node.latest.get('B1', {})
    if (node.failures or s.get('state') != 4 or b.get('state') != 4
            or s.get('calibrated') != 1 or s.get('healthy') != 1
            or s.get('session') != 0 or b.get('session') != 0):
        raise RuntimeError('Fresh healthy/calibrated/disarmed/unowned firmware required')
    pubs = node.get_publishers_info_by_topic('/amr/base/command')
    if pubs:
        raise RuntimeError('Existing firmware command publisher: ' + str([p.node_name for p in pubs]))
    for package, name, args in [
        ('amr_gamepad_teleop', 'gamepad', [
            '--ros-args', '-p', 'enable_commands:=true', '-p', 'mapping_verified:=true',
            '-r', '/amr/gamepad/cmd_vel:=' + RAW]),
        ('amr_base_ros', 'teleop_bridge', [
            '--cmd-topic', ZERO, '--log', str(ROOT / ('gamepad-zero-bridge-' + STAMP + '.json')),
            '--ros-args', '-r', '/amr/teleop/arm:=/amr/gamepad/arm',
            '-r', '/amr/teleop/stop:=/amr/gamepad/stop',
            '-r', '/amr/teleop/status:=/amr/gamepad/bridge_status']),
    ]:
        handle = (ROOT / ('gamepad-zero-' + name + '-' + STAMP + '.log')).open('w')
        handles.append(handle)
        child = subprocess.Popen(['env', '--default-signal=INT', executable(package, name)] + args,
                                 stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
        children.append(child)
        until = time.monotonic() + 1.5
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.05)
    (ROOT / 'gamepad-zero-supervisor.pid').write_text(str(os.getpid()) + '\n')
    print('ZERO-ONLY CONTROLLER CHECK READY', flush=True)
    while not node.finished and time.monotonic() - node.started < 600:
        rclpy.spin_once(node, timeout_sec=.05)
        node.check()
        if any(child.poll() is not None for child in children):
            node.fail('A controller/bridge child exited')
    if not node.finished:
        node.fail('Operator test timeout')
except (KeyboardInterrupt, Exception) as exc:
    node.fail(str(exc) or type(exc).__name__)
finally:
    node.stop.publish(Bool(data=True))
    for child in children:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGINT)
    until = time.monotonic() + 4
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.05)
        if all(c.poll() is not None for c in children) and node.latest.get('S1', {}).get('session') == 0:
            break
    for child in children:
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGTERM)
            child.wait(timeout=3)
    for h in handles:
        h.close()
    result = node.status()
    result['children_stopped'] = all(c.poll() is not None for c in children)
    result['latest_status'] = node.latest.get('S1', {})
    result['passed'] = (not node.failures and not node.unsafe_commands
                        and node.armed_count >= 2
                        and {'LB release', 'B STOP'} <= set(node.episode_stops.values())
                        and node.latest.get('B1', {}).get('state') == 4
                        and node.latest.get('S1', {}).get('session') == 0)
    RESULT.write_text(json.dumps(result, indent=2) + '\n')
    CURRENT.write_text(json.dumps(result, indent=2) + '\n')
    node.log.close()
    node.destroy_node()
    rclpy.shutdown()
    print(json.dumps({'passed': result['passed'], 'result_file': str(RESULT)}), flush=True)
