#!/usr/bin/env python3
"""Battery-off keyboard handshake test. Forward only zero Twist; no motion."""
import json
import math
import os
from pathlib import Path
import runpy
import signal
import subprocess
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool, String

signal.signal(signal.SIGINT, signal.default_int_handler)
r=Path.home()/'AMR/results/setup';stamp=time.strftime('%Y%m%d-%H%M%S')
parse=runpy.run_path(str(Path(get_package_share_directory('amr_base_ros'))/'tools/protocol.py'))['parse']
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
n=rclpy.create_node('amr_keyboard_zero_only_guard')
latest={};received={};events=[];failures=[];armed_seen=False;stopped_seen=False;blocked=0
zero=n.create_publisher(Twist,'/amr/keyboard_check/zero_cmd_vel',1)
stop=n.create_publisher(Bool,'/amr/teleop/stop',1)
def record(kind,value):events.append({'monotonic':time.monotonic(),'kind':kind,'value':value})
def fail(reason):
 if reason not in failures:failures.append(reason);record('failure',reason)
 stop.publish(Bool(data=True))
def twist(msg):
 global blocked
 v=(msg.linear.x,msg.linear.y,msg.linear.z,msg.angular.x,msg.angular.y,msg.angular.z)
 if all(math.isfinite(x) and x==0 for x in v):zero.publish(Twist())
 else:blocked+=1;stop.publish(Bool(data=True));record('blocked_movement',v)
def telemetry(msg):
 global armed_seen,stopped_seen
 kind,d=parse(msg.data);latest[kind]=d;received[kind]=time.monotonic();record(kind,d)
 if d['fault']!=0:fail('Firmware fault '+str(d['fault']))
 if kind=='B1':
  if d['state']==5:armed_seen=True
  if armed_seen and d['state']==4:stopped_seen=True
  if d['state']==6 or any(d[k]!=0 for k in ('left_target','right_target','left_pwm','right_pwm')):fail('Unexpected nonzero/ACTIVE feedback')
def command(msg):
 p=msg.data.split();record('command',msg.data)
 op=p[4] if len(p)>=5 and p[0]=='V1' else p[0] if p else ''
 if op not in {'HELLO','ARM','ZERO','STOP','RELEASE'}:fail('Unexpected command '+op)
subs=[n.create_subscription(Twist,'/cmd_vel',twist,1),n.create_subscription(String,'/amr/base/command',command,qos_profile_sensor_data),n.create_subscription(String,'/amr/teleop/status',lambda m:record('bridge',m.data),10)]
for topic in ('feedback','status'):subs.append(n.create_subscription(String,'/amr/base/'+topic,telemetry,qos_profile_sensor_data))
child=None;handle=None;started=time.monotonic()
try:
 end=time.monotonic()+10
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.05)
  if all(k in latest for k in ('B1','S1')):break
 b,s=latest.get('B1',{}),latest.get('S1',{})
 assert b.get('state')==s.get('state')==4 and b.get('session')==s.get('session')==0
 assert s.get('healthy')==s.get('calibrated')==1 and not failures
 assert not n.get_publishers_info_by_topic('/amr/base/command'),'Existing command owner'
 exe=Path(get_package_prefix('amr_base_ros'))/'lib/amr_base_ros/teleop_bridge'
 handle=(r/('keyboard-zero-bridge-'+stamp+'.log')).open('w')
 child=subprocess.Popen(['env','--default-signal=INT',str(exe),'--cmd-topic','/amr/keyboard_check/zero_cmd_vel','--log',str(r/('keyboard-zero-bridge-'+stamp+'.json'))],stdout=handle,stderr=subprocess.STDOUT,start_new_session=True)
 while time.monotonic()-started<180 and not failures and not stopped_seen:
  rclpy.spin_once(n,timeout_sec=.05)
  now=time.monotonic()
  if now-started>12 and any(k not in received or now-received[k]>age for k,age in [('B1',.6),('S1',1.5)]):fail('Telemetry stale')
  if child.poll() is not None:fail('Bridge exited')
  data={'running':True,'armed_seen':armed_seen,'stop_seen':stopped_seen,'blocked_movement_requests':blocked,'failures':failures,'feedback':latest.get('B1',{}),'bridge':[e['value'] for e in events if e['kind']=='bridge'][-1:]}
  tmp=r/'keyboard-zero-current.tmp';tmp.write_text(json.dumps(data,indent=2)+'\n');tmp.replace(r/'keyboard-zero-current.json')
except (Exception,KeyboardInterrupt) as exc:fail(str(exc) or type(exc).__name__)
finally:
 stop.publish(Bool(data=True))
 if child and child.poll() is None:os.killpg(child.pid,signal.SIGINT)
 end=time.monotonic()+4
 while time.monotonic()<end:
  rclpy.spin_once(n,timeout_sec=.05)
  if child and child.poll() is not None and latest.get('S1',{}).get('session')==0:break
 if child and child.poll() is None:os.killpg(child.pid,signal.SIGTERM);child.wait(timeout=3)
 if handle:handle.close()
 result={'running':False,'passed':armed_seen and stopped_seen and not failures and latest.get('S1',{}).get('session')==0,'armed_seen':armed_seen,'stop_seen':stopped_seen,'failures':failures,'blocked_movement_requests':blocked,'latest':latest,'bridge_stopped':child is None or child.poll() is not None,'events':events}
 path=r/('keyboard-zero-result-'+stamp+'.json');path.write_text(json.dumps(result,indent=2)+'\n')
 summary={k:v for k,v in result.items() if k!='events'};summary['result_file']=str(path)
 (r/'keyboard-zero-current.json').write_text(json.dumps(summary,indent=2)+'\n')
 n.destroy_node();rclpy.shutdown()
