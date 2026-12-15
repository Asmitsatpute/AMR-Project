#!/usr/bin/env python3
"""Battery-off encoder observation. Subscribers only; no command publishers."""
import json
from pathlib import Path
import runpy
import time
import rclpy
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import String
from ament_index_python.packages import get_package_share_directory

root=Path.home()/'AMR/results/setup'
stamp=time.strftime('%Y%m%d-%H%M%S')
events=root/('encoder-passive-events-'+stamp+'.jsonl')
current=root/'encoder-passive-current.json'
parse=runpy.run_path(str(Path(get_package_share_directory('amr_base_ros'))/'tools/protocol.py'))['parse']
rclpy.init();node=rclpy.create_node('amr_encoder_passive_capture')
started=time.monotonic();first=None;last=None;minimum={};maximum={};samples=0;changes=[];error=None
log=events.open('w')
def callback(msg):
 global first,last,samples,error
 kind,data=parse(msg.data)
 if kind!='B1':return
 samples+=1
 if first is None:first=data.copy()
 for key in ('left_ticks','right_ticks'):
  minimum[key]=min(minimum.get(key,data[key]),data[key]);maximum[key]=max(maximum.get(key,data[key]),data[key])
 if last is None or any(last[k]!=data[k] for k in ('left_ticks','right_ticks')):
  changes.append({'elapsed_s':round(time.monotonic()-started,3),'left_ticks':data['left_ticks'],'right_ticks':data['right_ticks']})
 last=data
 if data['state'] in (5,6) or any(data[k]!=0 for k in ('left_target','right_target','left_pwm','right_pwm')):
  error='Unexpected armed/nonzero state: stop physical handling and investigate'
 log.write(json.dumps({'monotonic':time.monotonic(),'data':data})+'\n');log.flush()
def report(running):
 d={'read_only':True,'running':running,'elapsed_s':round(time.monotonic()-started,2),'samples':samples,
    'first':first,'latest':last,'minimum':minimum,'maximum':maximum,'changes':changes[-50:],
    'error':error,'events_file':str(events)}
 tmp=current.with_suffix('.tmp');tmp.write_text(json.dumps(d,indent=2)+'\n');tmp.replace(current)
sub=node.create_subscription(String,'/amr/base/feedback',callback,qos_profile_sensor_data)
try:
 while time.monotonic()-started<600 and error is None:
  rclpy.spin_once(node,timeout_sec=.1);report(True)
finally:
 report(False);log.close();node.destroy_node();rclpy.shutdown()
