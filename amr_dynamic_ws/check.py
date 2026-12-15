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

assert command(0, 0) == b'D 0 0\n'
assert command(.001, 0) == b'D 20 20\n'
assert command(-.002, 0) == b'D -20 -20\n'
assert command(-.25, 0) == b'D -45 -45\n'
try:
    command(-.002, .1)
except ValueError:
    pass
else:
    raise AssertionError('Reverse arcs must be rejected')
assert command(.15, 0) == b'D 45 45\n'
assert command(0, .001) == b'T -45 45\n'
assert command(0, -.45) == b'T 65 -65\n'
assert command(.01, .3375) == b'T -60 60\n'
assert command(.01, -.3375) == b'T 60 -60\n'
assert command(.1, .2).startswith(b'D ')
master, slave = pty.openpty()
os.set_blocking(master, False)
rclpy.init(args=['--ros-args', '-p', 'port:='+os.ttyname(slave), '-r', '__ns:=/offline'])
node = Bridge()
packets = []
for topic, kind in [('odom', Odometry), ('encoder_ticks', Int32MultiArray), ('imu/data_raw', Imu)]:
    node.create_subscription(kind, topic, packets.append, 10)
pub = node.create_publisher(Twist, 'cmd_vel', 1)
msg = Twist()
msg.angular.z = .45
received = b''
for i in range(60):
    if i == 30:
        msg.angular.z = 0.
        msg.linear.x = -.002
    pub.publish(msg)
    if i == 4:
        os.write(master, b'E 0 0\r\nI 0 0 9.')
    if i == 8:
        os.write(master, b'81 0 0 0.5\r\nE 96 96\r\n')
    rclpy.spin_once(node, timeout_sec=.01)
    time.sleep(.005)
    try:
        received += os.read(master, 1024)
    except BlockingIOError:
        pass
assert b'T -65 65\n' in received, received
assert b'D -20 -20\n' in received, received
assert any(isinstance(p, Imu) and p.angular_velocity.z == .5 for p in packets)
assert any(isinstance(p, Int32MultiArray) and list(p.data)==[96,96] for p in packets)
assert any(isinstance(p, Odometry) and math.isclose(p.pose.pose.position.x, math.pi*.1) for p in packets)
node.usb.close()
node.destroy_node()
rclpy.shutdown()
print('PASS: PWM mapping, Twist to pseudo-USB, encoder counts, odometry, raw IMU')
