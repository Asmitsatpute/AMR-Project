"""Offline ROS 2 integration test. Never opens a physical port."""
import os
import pty
import sys
import time
import math
from pathlib import Path
os.environ.update(ROS_DOMAIN_ID='217', ROS_AUTOMATIC_DISCOVERY_RANGE='OFF')
os.environ.pop('ROS_STATIC_PEERS', None)
sys.path.insert(0, str(Path(__file__).resolve().parent/'src/amr_serial'))
from bridge import LaserScan, Bridge, command, rclpy, Twist, Imu, Odometry, Int32MultiArray

assert command(0, 0) == b'N1 V 0 0\n'
assert command(.12, 0) == command(.15, 0) == b'N1 V 2400 2400\n'
assert command(.06, 0) == b'N1 V 1200 1200\n'
assert command(.12, 0, .08) == b'N1 V 1600 1600\n'
assert command(.06, .1) == b'N1 V 875 1525\n'
assert command(.01, .4) == b'N1 W -650 650\n'
assert command(0, -.4) == b'N1 W 650 -650\n'
for v,w in [(-.01,0), (float('nan'),0), (0,float('inf'))]:
    try:
        command(v,w)
        raise AssertionError('invalid command accepted')
    except ValueError:
        pass


def check(enabled):
    master,slave=pty.openpty()
    os.set_blocking(master,False)
    args=['--ros-args','-p','port:='+os.ttyname(slave),'-r','__ns:=/offline']
    if enabled:
        args+=['-p','drive_enabled:=true']
    rclpy.init(args=args)
    node=Bridge()
    pub=node.create_publisher(Twist,'cmd_vel',1)
    controls=[]; packets=[]
    node.create_subscription(Int32MultiArray,'wheel_control',controls.append,10)
    for topic,kind in [('odom',Odometry),('encoder_ticks',Int32MultiArray),('imu/data_raw',Imu)]:
        node.create_subscription(kind,topic,packets.append,10)
    msg=Twist(); msg.linear.x=.06
    def cycle(data=b'',duration=.045):
        if data:
            os.write(master,data)
        pub.publish(msg)
        end=time.monotonic()+duration
        while time.monotonic()<end:
            rclpy.spin_once(node,timeout_sec=.003)
        try:
            return os.read(master,4096)
        except BlockingIOError:
            return b''
    try:
        assert not cycle(b'P 0 0 0 0 0 0\n',.12)
        assert not cycle(b'R2 READY 0 0 0 0 0 0 0 0 1 0 0 ')
        assert not cycle(b'9810000 0 0 0 0 0 0 0 0 0 0\n')
        frame=b'R2 READY 96 96 1200 1200 1190 1180 13 14 1 0 0 9810000 0 0 500000 0 0 0 0 0 0 0\r\n'
        assert not cycle(frame)  # No scan, no motion.
        scan=LaserScan(range_min=.15,range_max=12.,angle_min=-math.pi,
                       angle_increment=math.pi/360,ranges=[3.]*720)
        scan.header.stamp=node.get_clock().now().to_msg()
        node.scan(scan)
        received=cycle(frame)+cycle(frame)
        assert any(list(m.data)==[1200,1200,1190,1180,13,14] for m in controls)
        assert any(isinstance(m,Imu) and m.angular_velocity.z==.5 for m in packets)
        assert any(isinstance(m,Odometry) and math.isclose(m.pose.pose.position.x,math.pi*.1) for m in packets)
        if not enabled:
            assert not received and node.count_subscribers('cmd_vel')==0
        else:
            assert b'N1 V 1200 1200\n' in received,received
            msg.linear.x=.12
            assert b'N1 V 2400 2400\n' in cycle(frame)
            msg.linear.x=0.;msg.angular.z=-.2
            assert b'N1 W 650 -650\n' in cycle(frame)
            assert b'N1 V 0 0\n' in cycle(duration=.23)
            assert not cycle(frame) and not node.enabled
            assert not cycle(frame.replace(b'READY', b'UNEVEN'))
            assert node.last_fault=='UNEVEN'
    finally:
        node.usb.close();node.destroy_node();rclpy.shutdown();os.close(slave);os.close(master)

check(False)
check(True)
print('PASS ROS Twist, preview isolation, limits, fragmented telemetry, wheel feedback, odometry, gyro and stale-link stop')
