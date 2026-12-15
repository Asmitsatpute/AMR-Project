"""Isolated end-to-end test: ray-cast a room; never open physical devices."""
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import numpy as np
import rclpy
from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path as Plan
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster

ROOT = Path(__file__).resolve().parent
os.environ.update(ROS_DOMAIN_ID='153', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
os.environ.pop('ROS_STATIC_PEERS', None)
os.environ.pop('ROS_LOCALHOST_ONLY', None)


class Room:
    def __init__(self):
        self.node = n = rclpy.create_node('synthetic_room')
        self.tf = TransformBroadcaster(n)
        self.laser = n.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.odom = n.create_publisher(Odometry, '/odom', 5)
        self.initial = n.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.nav = ActionClient(n, NavigateToPose, '/navigate_to_pose')
        self.x = self.y = self.yaw = 0.
        self.command = Twist()
        self.last_cmd = 0.
        self.waiting = False
        self.plans = []
        self.obstacle = 0.
        self.last = time.monotonic()
        self.steps = 0
        n.create_subscription(Twist, '/cmd_vel', self.move, 5)
        n.create_subscription(Plan, '/plan', self.plans.append, 5)
        n.create_subscription(GoalStatusArray, '/wait/_action/status', self.wait_status, 10)
        n.create_timer(.05, self.tick)

    def move(self, msg):
        self.last_cmd = time.monotonic()
        self.command = msg

    def wait_status(self, msg):
        if any(s.status in (1, 2) for s in msg.status_list):
            self.waiting = True

    def tick(self):
        t = time.monotonic()
        dt = min(t-self.last, .1)
        self.last = t
        v = self.command if t-self.last_cmd < .5 else Twist()
        self.x += v.linear.x*math.cos(self.yaw)*dt
        self.y += v.linear.x*math.sin(self.yaw)*dt
        self.yaw += v.angular.z*dt
        tf = TransformStamped()
        tf.header.frame_id = 'odom'
        tf.child_frame_id = 'base_link'
        tf.header.stamp = self.node.get_clock().now().to_msg()
        tf.transform.translation.x, tf.transform.translation.y = self.x, self.y
        tf.transform.rotation.z = math.sin(self.yaw/2)
        tf.transform.rotation.w = math.cos(self.yaw/2)
        self.tf.sendTransform(tf)
        od = Odometry(header=tf.header, child_frame_id='base_link')
        od.pose.pose.position.x, od.pose.pose.position.y = self.x, self.y
        od.pose.pose.orientation = tf.transform.rotation
        od.twist.twist = v
        self.odom.publish(od)
        self.steps += 1
        if self.steps % 40 == 0:
            print('pose x y yaw / cmd v w:', *(round(i,3) for i in
                  (self.x,self.y,self.yaw,v.linear.x,v.angular.z)), flush=True)
        if self.steps % 2:
            return
        scan = LaserScan()
        scan.header.stamp = tf.header.stamp
        scan.header.frame_id = 'laser_link'
        scan.angle_min, scan.angle_increment = -math.pi, math.tau/720
        scan.angle_max = scan.angle_min+719*scan.angle_increment
        scan.range_min, scan.range_max, scan.scan_time = .10, 12., .1
        a = self.yaw + scan.angle_min + scan.angle_increment*np.arange(720)
        dx, dy = np.cos(a), np.sin(a)
        x = self.x+.1225*math.cos(self.yaw)
        y = self.y+.1225*math.sin(self.yaw)
        with np.errstate(divide='ignore', invalid='ignore'):
            rx = (np.where(dx>0, 4.45, -1.45)-x)/dx
            ry = (np.where(dy>0, 1.95, -1.95)-y)/dy
            ranges = np.minimum(rx, ry)
            if self.obstacle:
                hit = (1.25-x)/dx
                ranges = np.where((hit>0) & (np.abs(y+hit*dy)<self.obstacle), np.minimum(hit, ranges), ranges)
        scan.ranges = ranges.tolist()
        self.laser.publish(scan)

    def until(self, fn, timeout, label):
        end = time.monotonic()+timeout
        while time.monotonic()<end:
            rclpy.spin_once(self.node, timeout_sec=.05)
            if fn():
                print('PASS', label, 'at', round(self.x,3), round(self.y,3), flush=True)
                return
        raise RuntimeError(f'{label} timeout: x={self.x}, y={self.y}, yaw={self.yaw}, plans={len(self.plans)}')

    def run(self):
        self.until(lambda:self.initial.get_subscription_count()>0, 15, 'AMCL discovery')
        t = time.monotonic()
        self.until(lambda:time.monotonic()-t>1.5, 3, 'scan warmup')
        pose = PoseWithCovarianceStamped()
        pose.header.frame_id='map'
        pose.pose.pose.orientation.w=1.
        self.initial.publish(pose)
        self.until(self.nav.server_is_ready, 15, 'navigation server')
        t = time.monotonic()
        self.until(lambda:time.monotonic()-t>2, 4, 'lifecycle activation')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id='map'
        goal.pose.pose.position.x=2.1
        goal.pose.pose.orientation.w=1.
        f = self.nav.send_goal_async(goal)
        self.until(f.done,5,'goal response')
        assert f.result().accepted
        result = f.result().get_result_async()
        self.until(lambda:self.x>.03 and len(self.plans)>0, 8, 'DWB commands motion')
        assert max(abs(p.pose.position.y) for p in self.plans[-1].poses)<.18
        self.plans.clear()
        self.obstacle=.27
        self.until(lambda:any(max(abs(p.pose.position.y) for p in plan.poses)>.4 for plan in self.plans if plan.poses), 5, 'new obstacle causes detour')
        self.obstacle=2.1
        self.until(lambda:self.waiting and not self.command.linear.x and not self.command.angular.z, 6, 'blocked route stops and waits')
        assert self.x < 1.25-.2075
        self.obstacle=.27  # wall clears but the central obstacle remains
        self.until(lambda:self.command.linear.x>.01, 8, 'clear route resumes')
        self.until(lambda:self.x>=1.25, 30, 'drove past central obstacle')
        assert abs(self.y) > .27+.19, 'insufficient lateral clearance'
        self.obstacle=0.
        self.until(result.done, 30, 'action finished')
        assert result.result().status==4 and math.hypot(self.x-2.1,self.y)<.2, result.result()
        print('PASS NavigateToPose succeeded',flush=True)


with tempfile.TemporaryDirectory() as td:
    path = Path(td)
    cells = np.full((80,120),254,dtype=np.uint8)
    cells[[0,-1],:] = 0
    cells[:,[0,-1]] = 0
    (path/'test.pgm').write_bytes(b'P5\n120 80\n255\n'+cells.tobytes())
    (path/'test.yaml').write_text('image: test.pgm\nresolution: 0.05\norigin: [-1.5, -2.0, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    rclpy.init()
    room = Room()
    with open(ROOT/'simulation.log','w') as log:
        proc = subprocess.Popen(['ros2','launch',str(ROOT/'robot.launch.py'),'hardware:=false','map:='+str(path/'test.yaml')], stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
        try:
            room.run()
        finally:
            proc.send_signal(signal.SIGINT)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid,signal.SIGTERM)
                proc.wait(timeout=5)
            room.node.destroy_node()
            rclpy.shutdown()
