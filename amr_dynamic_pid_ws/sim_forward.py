"""Offline DWB only: ideal differential-drive odometry and synthetic corridor."""
import os, math, time, signal, subprocess as sp, statistics
import rclpy
from rclpy.action import ActionClient
from nav2_msgs.action import FollowPath
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist, TransformStamped, PoseStamped
from tf2_ros import TransformBroadcaster
assert os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE']=='LOCALHOST' and not os.getenv('ROS_STATIC_PEERS')
clock=time.monotonic

def run(domain,cap):
    os.environ['ROS_DOMAIN_ID']=str(domain)
    rclpy.init(); n=rclpy.create_node('offline_dwb_trial'); tf=TransformBroadcaster(n)
    v=w=x=y=yaw=0.; last=clock(); log=[]; topic='/speed_preview/cmd_vel'
    def cmd(m):
        nonlocal v,w
        v=m.linear.x;w=m.angular.z;log.append((clock(),v,w))
    n.create_subscription(Twist,topic,cmd,10)
    odom=n.create_publisher(Odometry,'odom',10); laser=n.create_publisher(LaserScan,'scan',10)
    def step():
        nonlocal x,y,yaw,last
        now=clock();dt=now-last;last=now
        x+=v*math.cos(yaw)*dt;y+=v*math.sin(yaw)*dt;yaw+=w*dt
        t=TransformStamped();t.header.frame_id='odom';t.child_frame_id='base_link';t.header.stamp=n.get_clock().now().to_msg()
        t.transform.translation.x=x;t.transform.translation.y=y;t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2);tf.sendTransform(t)
        m=Odometry();m.header=t.header;m.child_frame_id='base_link';m.pose.pose.position.x=x;m.pose.pose.position.y=y;m.pose.pose.orientation=t.transform.rotation;m.twist.twist.linear.x=v;m.twist.twist.angular.z=w;odom.publish(m)
    def scan():
        m=LaserScan();m.header.frame_id='base_link';m.header.stamp=n.get_clock().now().to_msg();m.angle_min=-math.pi;m.angle_increment=math.pi/180;m.angle_max=math.pi-m.angle_increment;m.range_min=.15;m.range_max=12.;m.scan_time=.1
        m.ranges=[min(9.,(1.1-math.copysign(1.,s)*y)/max(abs(s),1e-6)) for s in (math.sin(yaw+i*math.pi/180) for i in range(-180,180))];laser.publish(m)
    n.create_timer(.02,step);n.create_timer(.1,scan)
    def spin(sec):
        end=clock()+sec
        while clock()<end:rclpy.spin_once(n,timeout_sec=.01)
    def wait(f):
        rclpy.spin_until_future_complete(n,f,timeout_sec=10);assert f.done();return f.result()
    out=open('offline-dwb-'+str(cap)+'.log','w')
    proc=sp.Popen(['/opt/ros/jazzy/lib/nav2_controller/controller_server','--ros-args','--params-file','nav.yaml','-p','FollowPath.max_vel_x:='+str(cap),'-p','FollowPath.max_speed_xy:='+str(cap),'-r','/cmd_vel:='+topic],start_new_session=True,stdout=out,stderr=out,stdin=sp.DEVNULL)
    try:
        cli=n.create_client(ChangeState,'/controller_server/change_state');assert cli.wait_for_service(timeout_sec=7)
        for tr in (1,3):
            req=ChangeState.Request();req.transition.id=tr;assert wait(cli.call_async(req)).success;spin(.6)
        ac=ActionClient(n,FollowPath,'/follow_path');assert ac.wait_for_server(timeout_sec=3)
        assert 'amr_serial' not in n.get_node_names() and n.count_subscribers('/cmd_vel')==0 and n.count_publishers('/cmd_vel')==0 and n.count_subscribers(topic)==1 and n.count_publishers(topic)==1
        goal=FollowPath.Goal();goal.controller_id='FollowPath';goal.goal_checker_id='goal_checker';goal.progress_checker_id='progress_checker';goal.path.header.frame_id='odom';goal.path.header.stamp=n.get_clock().now().to_msg()
        for i in range(81):
            p=PoseStamped();p.header=goal.path.header;p.pose.position.x=.05*i;p.pose.orientation.w=1.;goal.path.poses.append(p)
        path=list(goal.path.poses);start=clock();refresh=start
        while clock()-start<15.:
            goal.path.header.stamp=n.get_clock().now().to_msg()
            goal.path.poses=path[max(0,int(x/.05)):]
            h=wait(ac.send_goal_async(goal));assert h.accepted;result=h.get_result_async()
            refresh+=1/3
            spin(min(refresh,start+15.)-clock())
            if result.done():break
        distance=x;active=not result.done();readings=[row for row in log if row[0]>=start];steady=[row[1] for row in readings if row[0]>start+1]
        if active:wait(h.cancel_goal_async())
        spin(.5);print('cap',cap,'running at 15s',active,'samples',len(readings),'x',round(distance,4),'y',round(y,4),'peak',max((row[1] for row in readings),default=None),'mean after 1s',statistics.mean(steady) if steady else None,'stop',v,w,flush=True)
        assert active and len(steady)>120 and max(row[1] for row in readings)<=cap+.00001 and abs(v)+abs(w)<1e-6
    finally:
        if proc.poll() is None:os.killpg(proc.pid,signal.SIGINT)
        try:proc.wait(timeout=5)
        except sp.TimeoutExpired:os.killpg(proc.pid,signal.SIGTERM)
        out.close();n.destroy_node();rclpy.shutdown()
for domain,cap in [(216,.12),(217,.15)]:run(domain,cap)
