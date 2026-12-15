#!/usr/bin/env python3
"""ROS2 Twist to AmrRosBase adapter. Explicit arm; no automatic calibration, clear or rearm."""
import argparse
import json
import secrets
import time
from pathlib import Path
from protocol import parse, FAULTS
from teleop_policy import convert_twist, compatible


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cmd-topic', default='/cmd_vel')
    parser.add_argument('--input-timeout', type=float, default=.3)
    parser.add_argument('--log', type=Path)
    import rclpy
    from rclpy.utilities import remove_ros_args
    # Parse application flags only; preserve sys.argv for rclpy.init remappings.
    args = parser.parse_args(remove_ros_args()[1:])
    if not .1 <= args.input_timeout <= .4:
        parser.error('--input-timeout must be0.1..0.4seconds; MCU watchdog remains500ms')
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from rclpy.qos import qos_profile_sensor_data, QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import String, Bool

    class Bridge(Node):
        def __init__(self):
            super().__init__('amr_teleop_bridge')
            self.owner = secrets.randbits(32) or 1
            self.token = None
            self.sequence = 0
            self.stage = 'WAITING'
            self.pending = None
            self.feedback = None
            self.status = None
            self.feedback_at = self.status_at = 0.
            self.input_at = 0.
            self.input = None
            self.arm_level = False
            self.ready_after = 0.
            self.motion = None
            self.last_send = 0.
            self.rows = []
            self.last_notice = None
            self.last_snapshot = None
            self.publisher = self.create_publisher(String, '/amr/base/command', qos_profile_sensor_data)
            self.state_publisher = self.create_publisher(String, '/amr/teleop/status', 10)
            self.create_subscription(String, '/amr/base/feedback', self.on_feedback, qos_profile_sensor_data)
            self.create_subscription(String, '/amr/base/status', self.on_status, qos_profile_sensor_data)
            # Keep-last1/volatile prevents a backlog or latched command from starting motion.
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(Twist, args.cmd_topic, self.on_twist, qos)
            self.create_subscription(Bool, '/amr/teleop/arm', self.on_arm, qos)
            self.create_subscription(Bool, '/amr/teleop/stop', self.on_stop, qos)
            self.create_timer(.05, self.tick)
            self.notice('WAITING: explicit ARM false/true and fresh zero Twist required; no motion on startup')

        def notice(self, text):
            self.state_publisher.publish(String(data=text))
            if text != self.last_notice:
                self.get_logger().info(text)
                self.last_notice = text
                self.rows.append({'host_monotonic': time.monotonic(), 'event': text})

        def publish(self, text):
            self.publisher.publish(String(data=text))
            self.last_send = time.monotonic()
            self.rows.append({'host_monotonic': self.last_send, 'command': text})

        def request(self, operation, acknowledgement=False):
            if self.token is None or self.sequence >= 4294967295:
                self.disable('Session unavailable/exhausted; restart bridge after RELEASE')
                return
            self.sequence += 1
            self.publish(f'V1 {self.token} {self.owner} {self.sequence} {operation}')
            if acknowledgement:
                self.pending = (self.sequence, time.monotonic())

        def on_feedback(self, msg):
            try:
                kind, data = parse(msg.data)
            except ValueError:
                self.disable('Malformed firmware feedback')
                return
            if kind != 'B1': return
            self.feedback = data
            self.feedback_at = time.monotonic()
            # Bounded evidence recording, not an unbounded20Hz memory leak.
            snapshot = (data['state'], data['fault'], data['left_pwm'], data['right_pwm'])
            if snapshot != self.last_snapshot:
                self.rows.append({'host_monotonic': self.feedback_at, 'feedback': data})
                self.last_snapshot = snapshot
            if len(self.rows) > 4000: del self.rows[:1000]

        def on_status(self, msg):
            try:
                kind, data = parse(msg.data)
            except ValueError:
                self.disable('Malformed firmware status')
                return
            if kind == 'S1':
                self.status = data
                self.status_at = time.monotonic()

        def on_twist(self, msg):
            values = (msg.linear.x, msg.linear.y, msg.linear.z,
                      msg.angular.x, msg.angular.y, msg.angular.z)
            try:
                command = convert_twist(values)
            except ValueError as exc:
                self.input = None
                self.disable(str(exc))
                return
            self.input = command
            self.input_at = time.monotonic()
            if command.zero and self.stage == 'RUNNING' and self.motion is not None:
                self.disable('Zero Twist: stopped/disarmed; explicit arm required for another segment')

        def fresh(self):
            now = time.monotonic()
            return (self.feedback is not None and self.status is not None
                    and now-self.feedback_at < .4 and now-self.status_at < 1.2)

        def owned(self):
            return (self.fresh() and self.token == self.feedback['token']
                    and self.feedback['session'] == self.owner)

        def disable(self, reason):
            # STOP is unconditional; it cannot arm, clear a fault or move the robot.
            # Do not repeatedly stop another owner merely because this bridge is monitoring.
            if self.stage in ('ARM0', 'ARM1', 'ZERO', 'RUNNING'):
                self.publish('STOP')
            self.pending = None
            self.motion = None
            self.stage = 'IDLE' if self.token is not None else 'WAITING'
            # A continuously true arm publisher cannot automatically rearm after any stop.
            self.arm_level = True
            self.notice('DISARMED: '+reason)

        def on_stop(self, msg):
            if msg.data:
                self.publish('STOP')
                self.disable('Explicit stop request')

        def on_arm(self, msg):
            rising = bool(msg.data) and not self.arm_level
            self.arm_level = bool(msg.data)
            if not msg.data:
                self.publish('STOP')
                self.disable('Explicit arm=false')
                self.arm_level = False
                return
            if not rising: return
            if self.stage != 'IDLE' or not self.owned():
                self.notice('ARM REJECTED: bridge not idle with fresh owned firmware session')
                return
            f, s = self.feedback, self.status
            if f['fault'] != 0 or s['fault'] != 0 or not s['calibrated'] or not s['healthy']:
                self.notice('ARM REJECTED: inspect fault/calibrate battery-off; bridge never clears/calibrates automatically')
                return
            if f['state'] != 4 or abs(f['left_rad_s']) >= .2 or abs(f['right_rad_s']) >= .2 or abs(f['rate_rad_s']) >= .05:
                self.notice('ARM REJECTED: stationary disarmed firmware required')
                return
            if self.input is None or not self.input.zero or time.monotonic()-self.input_at >= args.input_timeout:
                self.notice('ARM REJECTED: publish fresh ZERO Twist first and remain still')
                return
            self.stage = 'ARM0'
            self.request('ARM 0', True)
            self.notice('ARMING: remain at zero through ARM0/ARM1/ZERO acknowledgements')

        def tick(self):
            now = time.monotonic()
            if not self.fresh():
                if self.stage in ('ARM0', 'ARM1', 'ZERO', 'RUNNING'):
                    self.disable('Telemetry stale; MCU watchdog remains backup')
                return
            f, s = self.feedback, self.status
            if self.token is None:
                if f['state'] in (5, 6) or s['session'] != 0:
                    self.notice('BLOCKED: firmware is armed or another session owns it; no automatic takeover')
                    return
                self.token = s['token']
                self.stage = 'CLAIMING'
                self.publish(f'V1 {self.token} {self.owner} 0 HELLO')
                return
            if f['token'] != self.token:
                self.disable('MCU/session changed; explicit bridge restart and fresh arm required')
                self.stage = 'BLOCKED'
                return
            if self.stage == 'BLOCKED': return
            if self.stage == 'CLAIMING':
                if f['session'] == self.owner:
                    self.stage = 'IDLE'
                    self.notice('IDLE: session owned; no arming or motor command sent')
                elif now-self.last_send > 2:
                    self.stage = 'BLOCKED'
                    self.notice('BLOCKED: HELLO was not acknowledged; no automatic retry/takeover')
                return
            if self.stage == 'IDLE': return
            if not self.owned() or f['fault'] != 0 or s['fault'] != 0:
                self.disable('Firmware fault/session loss: '+FAULTS[int(f['fault'])])
                return
            if self.input is None or now-self.input_at >= args.input_timeout:
                self.disable('Teleop input stale; last target will not be replayed')
                return
            if self.stage in ('ARM0', 'ARM1', 'ZERO'):
                if not self.input.zero:
                    self.disable('Nonzero Twist during arming; wait for ARMED_IDLE before motion')
                    return
                if self.pending is None: return
                seq, sent_at = self.pending
                if f['sequence'] >= seq:
                    if self.stage == 'ARM0' and f['state'] == 4:
                        self.stage = 'ARM1'; self.request('ARM 1', True)
                    elif self.stage == 'ARM1' and f['state'] == 5:
                        self.stage = 'ZERO'; self.request('ZERO', True)
                    elif self.stage == 'ZERO' and f['state'] == 5:
                        self.pending = None; self.stage = 'RUNNING'; self.ready_after = now
                        self.notice('ARMED_IDLE: send a NEW nonzero Twist;5s to start; zero after movement disarms')
                    else:
                        self.disable('Arming acknowledgement/state mismatch')
                elif now-sent_at > .3:
                    self.disable('Arming acknowledgement timeout')
                return
            if self.stage != 'RUNNING': return
            if f['state'] not in (5, 6):
                self.disable('Firmware disarmed/deadline reached; no automatic rearm')
                return
            if now-self.last_send < .1: return
            if self.input_at <= self.ready_after or self.input.zero:
                if self.motion is not None:
                    self.disable('Stop requested')
                elif f['state'] == 5:
                    self.request('ZERO')
                else:
                    self.disable('Unexpected active firmware while bridge awaits motion')
                return
            if not compatible(self.motion, self.input):
                self.disable('Mode/direction change: STOP, settle, publish zero and explicitly rearm')
                return
            self.motion = self.input
            self.request(f'WHEELS {self.input.mode} {self.input.left:.7g} {self.input.right:.7g}')

        def close(self):
            if self.token is not None and self.stage != 'BLOCKED':
                self.publish('STOP')
                # Spin permits stop acknowledgement but the timer is disabled before close.
                for _ in range(6): rclpy.spin_once(self, timeout_sec=.05)
                if self.feedback and self.feedback['session'] == self.owner and self.feedback['state'] in (2, 4, 7):
                    self.request('RELEASE')
                    for _ in range(12): rclpy.spin_once(self, timeout_sec=.05)
            path = args.log or Path(__file__).resolve().parents[1]/'results'/f'teleop-{time.strftime("%Y%m%d-%H%M%S")}.json'
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text(json.dumps(self.rows, indent=2)+'\n')
            print(f'Teleop log: {path}', flush=True)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # rclpy's SIGINT handler may already have shut down; MCU command watchdog
        # remains the fallback. Prefer /amr/teleop/stop for acknowledged shutdown.
        if rclpy.ok():
            for timer in tuple(node.timers): timer.cancel()
            node.close()
        node.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__': main()
