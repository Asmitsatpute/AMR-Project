"""Offline test: isolated ROS graph, pseudo-terminal in place of Arduino."""
import os
import pty
import time
import math
import sys
from pathlib import Path

os.environ.update(ROS_DOMAIN_ID='217', ROS_AUTOMATIC_DISCOVERY_RANGE='OFF')
sys.path.insert(0, str(Path(__file__).resolve().parent / 'src/amr_serial'))
from bridge import Bridge, command, rclpy, Twist, Imu, Odometry, Int32MultiArray

assert command(0, 0) == b'V 0 0\n'
assert command(.06, 0) == b'V 1200 1200\n'
assert command(.15, 0) == b'V 3000 3000\n'
assert command(-.002, 0) == b'V -40 -40\n'
assert command(.06, .2) == b'V 550 1850\n'
assert command(.01, .4) == b'W -1300 1300\n'
assert command(0, -.4) == b'W 1300 -1300\n'
try:
    command(-.002, .1)
except ValueError:
    pass
else:
    raise AssertionError('Reverse arcs must be rejected')
master, slave = pty.openpty()
os.set_blocking(master, False)
rclpy.init(args=['--ros-args', '-p', 'port:='+os.ttyname(slave), '-r', '__ns:=/offline'])
node = Bridge()
packets = []
control = []
node.create_subscription(Int32MultiArray, 'wheel_control', control.append, 10)
for topic, kind in [('odom', Odometry), ('encoder_ticks', Int32MultiArray), ('imu/data_raw', Imu)]:
    node.create_subscription(kind, topic, packets.append, 10)
pub = node.create_publisher(Twist, 'cmd_vel', 1)
msg = Twist()
msg.angular.z = .4
received = b''
for i in range(60):
    if i == 30:
        msg.angular.z = 0.
        msg.linear.x = -.002
    pub.publish(msg)
    if i == 4:
        os.write(master, b'E 0 0\r\nI 0 0 9.')
    if i == 8:
        os.write(master, b'81 0 0 0.5\r\nE 96 96\r\nP 1200 1200 1190 1180 0 20\r\n')
    rclpy.spin_once(node, timeout_sec=.01)
    time.sleep(.005)
    try:
        received += os.read(master, 1024)
    except BlockingIOError:
        pass
assert b'W -1300 1300\n' in received, received
assert b'V -40 -40\n' in received, received
assert any(list(m.data)==[1200,1200,1190,1180,0,20] for m in control)
assert any(isinstance(p, Imu) and p.angular_velocity.z == .5 for p in packets)
assert any(isinstance(p, Int32MultiArray) and list(p.data)==[96,96] for p in packets)
assert any(isinstance(p, Odometry) and math.isclose(p.pose.pose.position.x, math.pi*.1) for p in packets)
node.usb.close()
node.destroy_node()
rclpy.shutdown()
print('PASS: wheel targets and PID telemetry, Twist to pseudo-USB, encoder counts, odometry, raw IMU')
