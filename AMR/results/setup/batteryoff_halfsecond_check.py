#!/usr/bin/env python3
"""One authorized battery-OFF, 0.5-second forward/PWM/STOP validation.

Default invocation is inert. --self-test creates no ROS nodes. Execution
requires explicit operator approval, secured wheels and motor battery physically
disconnected. This can request nonzero PWM, but it is NOT a powered-motion test.
There is no automatic reconnect/retry, calibration, fault clearing or upload.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

MAX_REQUEST = 0.05
WINDOW = 0.5


class PulsePolicy:
    def __init__(self):
        self.started = None
        self.deadline = None
        self.finished = False
        self.reason = ''
        self.failure = ''
        self.forwarded = []

    def stop(self, reason, failure=False):
        if not self.finished:
            self.finished = True
            self.reason = reason
            if failure:
                self.failure = reason

    def tick(self, now):
        if self.started is not None and now < self.started:
            self.stop('Host clock moved backward', True)
        if not self.finished and self.deadline is not None and now >= self.deadline:
            self.stop('500 ms command window complete')
        return self.finished

    def accept(self, values, now, ready):
        self.tick(now)
        if self.finished:
            return 0.0
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            self.stop('Invalid/nonfinite request', True)
            return 0.0
        if all(v == 0 for v in values):
            if self.started is not None:
                self.stop('Controller returned zero before deadline')
            return 0.0
        if values[0] <= 0 or any(v != 0 for v in values[1:]):
            self.stop('Only straight forward input is permitted', True)
            return 0.0
        if not ready:
            self.stop('Fresh healthy owned ARMED_IDLE feedback required', True)
            return 0.0
        if self.started is None:
            self.started = now
            self.deadline = now + WINDOW
        bounded = min(MAX_REQUEST, values[0])
        self.forwarded.append({'monotonic': now, 'linear_x': bounded})
        return bounded


def verified_readiness(bridge, latest, received, owner, now):
    """Repeat only a fresh, owned, zero-output readiness observation."""
    b, s = latest.get('B1', {}), latest.get('S1', {})
    if (not owner or b.get('session') != owner or s.get('session') != owner
            or b.get('token') != s.get('token') or not b.get('token')
            or b.get('fault') != 0 or s.get('fault') != 0
            or s.get('healthy') != 1 or s.get('calibrated') != 1
            or any(k not in received or now-received[k] >= age
                   for k, age in [('B1', .4), ('S1', 1.2)])
            or any(b.get(k) != 0 for k in ('left_target','right_target','left_pwm','right_pwm'))):
        return None
    if b.get('state') == s.get('state') == 4:
        return 'IDLE: verified fresh owned disarmed telemetry'
    if b.get('state') == s.get('state') == 5 and bridge.startswith('ARMED_IDLE:'):
        return 'ARMED_IDLE: verified bridge zero handshake and fresh firmware state'
    return None


def self_test():
    import unittest

    class Tests(unittest.TestCase):
        def test_no_automatic_pulse(self):
            p = PulsePolicy()
            for t in (0., 1., 100.):
                self.assertEqual(p.accept((0.,)*6, t, True), 0)
            self.assertIsNone(p.started)

        def test_forward_cap_and_smaller_request(self):
            for requested, expected in ((.1, .05), (.02, .02), (100., .05)):
                p = PulsePolicy()
                self.assertEqual(p.accept((requested, 0, 0, 0, 0, 0), 1., True), expected)

        def test_deadline_exact_and_no_replay(self):
            p = PulsePolicy()
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 1., True), .05)
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 1.499, True), .05)
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 1.5, True), 0)
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 5., True), 0)
            self.assertEqual(len(p.forwarded), 2)

        def test_timer_stops_without_another_input(self):
            p = PulsePolicy(); p.accept((.1, 0, 0, 0, 0, 0), 1., True)
            self.assertTrue(p.tick(1.5))

        def test_release_stops_early_without_rearm(self):
            p = PulsePolicy(); p.accept((.1, 0, 0, 0, 0, 0), 1., True)
            self.assertEqual(p.accept((0.,)*6, 1.05, True), 0)
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 1.1, True), 0)

        def test_not_ready_never_forwards(self):
            p = PulsePolicy()
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 1., False), 0)
            self.assertTrue(p.failure)
            self.assertFalse(p.forwarded)

        def test_reverse_and_other_axes_rejected(self):
            cases = [(-.01, 0, 0, 0, 0, 0)]
            for i in range(1, 6):
                v = [.1, 0, 0, 0, 0, 0]; v[i] = .01; cases.append(tuple(v))
            for values in cases:
                p = PulsePolicy()
                self.assertEqual(p.accept(values, 1., True), 0)
                self.assertTrue(p.failure)
                self.assertFalse(p.forwarded)

        def test_nonfinite_and_bad_lengths(self):
            for values in [(float('nan'),)*6, (float('inf'),)*6, (), (0.,)*7]:
                p = PulsePolicy()
                self.assertEqual(p.accept(values, 1., True), 0)
                self.assertTrue(p.failure)

        def test_failure_never_restarts(self):
            p = PulsePolicy(); p.accept((-.1, 0, 0, 0, 0, 0), 1., True)
            self.assertEqual(p.accept((.1, 0, 0, 0, 0, 0), 2., True), 0)

        def test_clock_reversal_is_fail_closed(self):
            p = PulsePolicy(); p.accept((.1, 0, 0, 0, 0, 0), 1., True)
            self.assertTrue(p.tick(.9)); self.assertTrue(p.failure)

        def test_verified_readiness_recovers_missed_idle_notice(self):
            b = {'state':4,'session':9,'token':42,'fault':0,
                 'left_target':0,'right_target':0,'left_pwm':0,'right_pwm':0}
            s = {'state':4,'session':9,'token':42,'fault':0,'healthy':1,'calibrated':1}
            latest = {'B1':b,'S1':s}; received = {'B1':1.,'S1':1.}
            self.assertTrue(verified_readiness('',latest,received,9,1.1).startswith('IDLE:'))
            self.assertIsNone(verified_readiness('',latest,received,8,1.1))
            self.assertIsNone(verified_readiness('',latest,received,9,2.))
            b['left_pwm'] = 20
            self.assertIsNone(verified_readiness('',latest,received,9,1.1))

        def test_armed_readiness_requires_actual_zero_ack_and_health(self):
            b = {'state':5,'session':9,'token':42,'fault':0,
                 'left_target':0,'right_target':0,'left_pwm':0,'right_pwm':0}
            s = {'state':5,'session':9,'token':42,'fault':0,'healthy':1,'calibrated':1}
            latest = {'B1':b,'S1':s}; received = {'B1':1.,'S1':1.}
            self.assertIsNone(verified_readiness('ARMING:',latest,received,9,1.1))
            self.assertTrue(verified_readiness('ARMED_IDLE:',latest,received,9,1.1).startswith('ARMED_IDLE:'))
            s['healthy'] = 0
            self.assertIsNone(verified_readiness('ARMED_IDLE:',latest,received,9,1.1))

    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(Tests))
    return 0 if result.wasSuccessful() else 1


def live():
    # Import/initialize ROS only after all live operator confirmations were checked.
    import runpy
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Bool, String

    signal.signal(signal.SIGINT, signal.default_int_handler)
    root = Path.home() / 'AMR/results/setup'
    stamp = time.strftime('%Y%m%d-%H%M%S')
    event_path = root / ('batteryoff-halfsecond-events-' + stamp + '.jsonl')
    result_path = root / ('batteryoff-halfsecond-result-' + stamp + '.json')
    current = root / 'batteryoff-halfsecond-current-status.json'
    parse = runpy.run_path(str(Path(get_package_share_directory('amr_base_ros'))/'tools/protocol.py'))['parse']
    raw_topic = '/amr/gamepad/forward_test/raw_cmd_vel'
    guarded_topic = '/amr/gamepad/forward_test/guarded_cmd_vel'

    class Guard(Node):
        def __init__(self):
            super().__init__('amr_single_forward_pulse_guard')
            self.policy = PulsePolicy()
            self.events = event_path.open('w')
            self.latest = {}; self.received = {}; self.failures = []
            self.mapper = {}; self.bridge = ''; self.owner = None
            self.started = time.monotonic(); self.stop_at = None; self.last_stop = 0.
            self.last_report = 0.; self.finished = False; self.feedback_rows = []
            self.last_verified = 0.
            self.verified = self.create_publisher(String, '/amr/gamepad/forward_test/verified_bridge_status', 10)
            self.velocity = self.create_publisher(Twist, guarded_topic, 1)
            self.stop_pub = self.create_publisher(Bool, '/amr/gamepad/stop', 1)
            self.create_subscription(Twist, raw_topic, self.on_twist, 1)
            self.create_subscription(String, '/amr/gamepad/status', self.on_mapper, 10)
            self.create_subscription(String, '/amr/gamepad/bridge_status', self.on_bridge, 10)
            self.create_subscription(String, '/amr/base/command', self.on_command, qos_profile_sensor_data)
            for kind, topic in [('B1', 'feedback'), ('S1', 'status')]:
                self.create_subscription(String, '/amr/base/'+topic,
                    lambda msg, k=kind: self.on_telemetry(k, msg), qos_profile_sensor_data)
            self.timer = self.create_timer(.01, self.check)

        def record(self, kind, value):
            self.events.write(json.dumps({'monotonic':time.monotonic(),'kind':kind,'value':value})+'\n')
            self.events.flush()

        def fail(self, reason):
            if reason not in self.failures:
                self.failures.append(reason); self.record('failure', reason)
            self.policy.stop(reason, True)
            self.send_stop()

        def send_stop(self):
            now = time.monotonic()
            if self.stop_at is None:
                self.stop_at = now; self.record('stop_requested', self.policy.reason)
            self.velocity.publish(Twist())
            self.stop_pub.publish(Bool(data=True))
            self.last_stop = now

        def ready(self, now):
            b, s = self.latest.get('B1', {}), self.latest.get('S1', {})
            return (self.bridge.startswith('ARMED_IDLE:') and b.get('state') in (5,6)
                    and b.get('fault') == s.get('fault') == 0
                    and s.get('calibrated') == s.get('healthy') == 1
                    and self.owner is not None and b.get('session') == s.get('session') == self.owner
                    and all(k in self.received and now-self.received[k] < age
                            for k, age in [('B1',.4),('S1',1.2)]))

        def on_twist(self, msg):
            values = (msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)
            now = time.monotonic()
            value = self.policy.accept(values, now, self.ready(now))
            if self.policy.finished:
                self.send_stop()
                return
            out = Twist(); out.linear.x = value
            self.velocity.publish(out)
            if value:
                self.record('forwarded_forward_request', {'linear_x':value,'deadline':self.policy.deadline})

        def on_mapper(self, msg):
            self.mapper = json.loads(msg.data); self.record('mapper',self.mapper)
            if self.mapper.get('device_failed'):
                self.fail('Controller reader failed')

        def on_bridge(self, msg):
            self.bridge = msg.data; self.record('bridge',msg.data)
            if msg.data.startswith(('ARM REJECTED:','BLOCKED:')):
                self.fail(msg.data)

        def on_command(self, msg):
            self.record('firmware_command',msg.data)
            p = msg.data.split()
            if not p:
                self.fail('Empty firmware command'); return
            op = p[4] if len(p)>=5 and p[0]=='V1' else p[0]
            if op == 'HELLO':
                owner = int(p[2])
                if self.owner is not None and owner != self.owner:
                    self.fail('Another session attempted ownership')
                self.owner = owner
            elif op == 'WHEELS':
                try:
                    left,right=float(p[6]),float(p[7])
                    valid=(self.policy.started is not None and p[5]=='0' and
                           all(math.isfinite(x) and 0<=x<=1.00001 for x in (left,right))
                           and abs(left-right)<1e-5)
                except (ValueError,IndexError): valid=False
                if not valid:self.fail('Non-forward/out-of-bound firmware wheel command')
            elif op not in {'ARM','ZERO','STOP','RELEASE'}:
                self.fail('Unexpected firmware operation: '+op)

        def on_telemetry(self, kind, msg):
            try:
                got,data=parse(msg.data)
                assert got==kind
            except (ValueError,AssertionError):
                self.fail('Invalid telemetry'); return
            self.latest[kind]=data;self.received[kind]=time.monotonic();self.record(kind,data)
            if data['fault'] != 0:self.fail('Firmware fault '+str(data['fault']))
            if kind=='B1':
                self.feedback_rows.append(data)
                if any(not 0<=data[k]<=1.00001 for k in ('left_target','right_target')):
                    self.fail('Firmware target outside forward pulse envelope')
                if any(not 0<=data[k]<=35 for k in ('left_pwm','right_pwm')):
                    self.fail('Firmware PWM outside existing forward envelope')
                if self.policy.started is None and (data['state']==6 or any(data[k]!=0 for k in
                        ('left_target','right_target','left_pwm','right_pwm'))):
                    self.fail('Unexpected actuation before operator pulse')

        def report(self):
            return {'elapsed_s':round(time.monotonic()-self.started,2),'phase':
                    'STOPPING' if self.policy.finished else 'PULSE' if self.policy.started is not None else 'WAITING',
                    'started':self.policy.started,'deadline':self.policy.deadline,
                    'reason':self.policy.reason,'failures':self.failures,'policy_failure':self.policy.failure,
                    'forwarded_requests':self.policy.forwarded,'stop_requested_at':self.stop_at,
                    'mapper':self.mapper,'bridge':self.bridge,'feedback':self.latest.get('B1',{}),
                    'status':self.latest.get('S1',{}),'events_file':str(event_path),'result_file':str(result_path)}

        def check(self):
            now=time.monotonic()
            if now-self.last_verified >= .1:
                status = verified_readiness(self.bridge,self.latest,self.received,self.owner,now)
                if status:self.verified.publish(String(data=status))
                self.last_verified = now
            if self.policy.tick(now) and now-self.last_stop>=.05:self.send_stop()
            if now-self.started>15 and any(k not in self.received or now-self.received[k]>age
                    for k,age in [('B1',.6),('S1',1.5)]):self.fail('Telemetry stale; use physical disconnect')
            if self.stop_at is not None:
                b=self.latest.get('B1',{})
                if (self.received.get('B1',0)>self.stop_at and b.get('state') in (4,7)
                        and all(b.get(k)==0 for k in ('left_target','right_target','left_pwm','right_pwm'))):
                    self.finished=True
                elif now-self.stop_at>1.5:
                    self.fail('STOP not acknowledged; disconnect motor battery immediately')
                    self.finished=True
            if now-self.last_report>=.25:
                tmp=current.with_suffix('.tmp');tmp.write_text(json.dumps(self.report(),indent=2)+'\n');tmp.replace(current)
                self.last_report=now

    def exe(package,name):
        return str(Path(get_package_prefix(package))/'lib'/package/name)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node=Guard();children=[];handles=[]
    try:
        end=time.monotonic()+10
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
            if all(k in node.received and time.monotonic()-node.received[k]<age
                   for k,age in [('B1',.4),('S1',1.2)]):break
        s,b=node.latest.get('S1',{}),node.latest.get('B1',{})
        if (node.failures or s.get('state')!=4 or b.get('state')!=4 or s.get('calibrated')!=1
                or s.get('healthy')!=1 or s.get('session')!=0 or b.get('session')!=0):
            raise RuntimeError('Healthy calibrated disarmed unowned firmware required')
        if node.get_publishers_info_by_topic('/amr/base/command'):
            raise RuntimeError('Competing firmware command publisher')
        for package,name,args in [
            ('diagnostic','direct_forward_input',['--operator-triggered']),
            ('amr_base_ros','teleop_bridge',['--cmd-topic',guarded_topic,'--log',str(root/('batteryoff-halfsecond-bridge-'+stamp+'.json')),
                '--ros-args','-r','/amr/teleop/arm:=/amr/gamepad/arm','-r','/amr/teleop/stop:=/amr/gamepad/stop',
                '-r','/amr/teleop/status:=/amr/gamepad/bridge_status']),
        ]:
            h=(root/('batteryoff-halfsecond-'+name+'-'+stamp+'.log')).open('w');handles.append(h)
            command = ([sys.executable, str(root/'direct_forward_halfsecond_input.py')]
                       if package=='diagnostic' else [exe(package,name)])
            children.append(subprocess.Popen(['env','--default-signal=INT']+command+args,
                                             stdout=h,stderr=subprocess.STDOUT,start_new_session=True))
            end=time.monotonic()+1.5
            while time.monotonic()<end:rclpy.spin_once(node,timeout_sec=.05)
        (root/'batteryoff-halfsecond-supervisor.pid').write_text(str(os.getpid())+'\n')
        while not node.finished and time.monotonic()-node.started<30:
            rclpy.spin_once(node,timeout_sec=.01)
            if any(c.poll() is not None for c in children):node.fail('Controller/bridge child exited')
        if not node.finished:node.fail('Operator input timeout')
    except (Exception,KeyboardInterrupt) as exc:
        node.fail(str(exc) or type(exc).__name__)
    finally:
        node.policy.stop('Test shutdown');node.send_stop()
        for c in children:
            if c.poll() is None:os.killpg(c.pid,signal.SIGINT)
        end=time.monotonic()+4
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.05)
            if all(c.poll() is not None for c in children) and node.latest.get('S1',{}).get('session')==0:break
        for c in children:
            if c.poll() is None:
                os.killpg(c.pid,signal.SIGTERM);c.wait(timeout=3)
        for h in handles:h.close()
        result=node.report();result['children_stopped']=all(c.poll() is not None for c in children)
        b,s=node.latest.get('B1',{}),node.latest.get('S1',{})
        result['passed_command_and_stop_check']=(bool(node.policy.forwarded) and not node.failures and not node.policy.failure
            and b.get('state')==s.get('state')==4 and b.get('fault')==s.get('fault')==0 and b.get('session')==s.get('session')==0)
        result['pwm_nonzero_observed']=any(x['left_pwm'] or x['right_pwm'] for x in node.feedback_rows)
        if node.feedback_rows:
            result['encoder_delta']={k:node.feedback_rows[-1][k]-node.feedback_rows[0][k] for k in ('left_ticks','right_ticks')}
        result['physical_stopping_time_qualified']=False
        result_path.write_text(json.dumps(result,indent=2)+'\n');current.write_text(json.dumps(result,indent=2)+'\n')
        node.events.close();node.destroy_node();rclpy.shutdown()
        print(json.dumps({'result_file':str(result_path),'passed_command_and_stop_check':result['passed_command_and_stop_check']}),flush=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--self-test',action='store_true')
    parser.add_argument('--operator-approved-battery-off-test',action='store_true')
    parser.add_argument('--secured-wheels-confirmed',action='store_true')
    parser.add_argument('--battery-disconnected-confirmed',action='store_true')
    args=parser.parse_args()
    if args.self_test:return self_test()
    if not all((args.operator_approved_battery_off_test,args.secured_wheels_confirmed,args.battery_disconnected_confirmed)):
        parser.error('Test blocked: explicit battery-off test, secured-wheels and battery-disconnected confirmations required')
    if os.environ.get('ROS_DOMAIN_ID','0')!='0':parser.error('MCU uses ROS domain 0')
    live()
    return 0


if __name__=='__main__':
    raise SystemExit(main())
