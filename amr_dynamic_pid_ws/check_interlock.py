import os,subprocess as sp,signal,time,rclpy
from std_srvs.srv import Trigger
from std_msgs.msg import Bool
from rclpy.action import ActionClient
from nav2_msgs.action import NavigateToPose
assert os.environ.get('ROS_DOMAIN_ID')=='216' and os.environ.get('ROS_AUTOMATIC_DISCOVERY_RANGE')=='LOCALHOST' and not os.environ.get('ROS_STATIC_PEERS')
rclpy.init();n=rclpy.create_node('check_interlock');p=[];log=open('dry-interlock.log','w')
def run(*args):p.append(sp.Popen(args,stdout=log,stderr=log,stdin=sp.DEVNULL,start_new_session=True))
def wait(f,t):rclpy.spin_until_future_complete(n,f,timeout_sec=t);assert f.done();return f.result()
try:
 for a,b in [('map','odom'),('odom','base_link')]:run('/opt/ros/jazzy/lib/tf2_ros/static_transform_publisher','--frame-id',a,'--child-frame-id',b)
 run('ros2','launch','./robot.launch.py','hardware:=false');cli=n.create_client(Trigger,'/dynamic_manager/is_active');assert cli.wait_for_service(timeout_sec=10)
 time.sleep(6)
 assert wait(cli.call_async(Trigger.Request()),5).success
 assert not n.count_subscribers('/cmd_vel') and 'amr_serial' not in n.get_node_names();print('DRY active no motors')
 pub=n.create_publisher(Bool,'drive_available',1);ac=ActionClient(n,NavigateToPose,'navigate_to_pose');assert ac.wait_for_server(timeout_sec=2)
 for i in range(10):pub.publish(Bool(data=False));time.sleep(.05)
 assert pub.get_subscription_count()>0
 g=NavigateToPose.Goal();g.pose.header.frame_id='map';g.pose.pose.orientation.w=1.;g.pose.pose.position.x=.5;h=wait(ac.send_goal_async(g),3);assert h.accepted;res=wait(h.get_result_async(),3);print('offline inhibited goal status',res.status);assert res.status==6
finally:
 for q in p:
  if q.poll() is None:os.killpg(q.pid,signal.SIGINT)
 for q in p:
  try:q.wait(timeout=3)
  except sp.TimeoutExpired:os.killpg(q.pid,signal.SIGTERM)
