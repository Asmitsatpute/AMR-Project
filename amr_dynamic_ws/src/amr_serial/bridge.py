#!/usr/bin/env python3
import math
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Int32MultiArray
from nav_msgs.msg import Odometry
from teleop_policy import convert_twist, TRACK, RADIUS, MAX_WHEEL

PORT = '/dev/serial/by-id/usb-Arduino_UNO_WiFi_R4_CMSIS-DAP_B43A45355BE4-if01'


def command(v, w):
    wheels = convert_twist((v, 0, 0, 0, 0, w))
    if wheels.mode:
        mode, low, high, scale = 'T', 45, 65, .45 * TRACK / (2 * RADIUS)
    else:
        mode, low, high, scale = 'D', 20, 45, MAX_WHEEL

    def pwm(speed):
        if abs(speed) < 1e-8:
            return 0
        value = round(low + (high-low) * min(1, abs(speed)/scale))
        return value if speed > 0 else -value

    return f'{mode} {pwm(wheels.left)} {pwm(wheels.right)}\n'.encode()


class Bridge(Node):
    def __init__(self):
        super().__init__('amr_serial')
        port = self.declare_parameter('port', PORT).value
        self.usb = serial.Serial(port, 115200, timeout=0, write_timeout=.1)
        self.buffer = b''
        self.prev = None
        self.x = self.y = self.yaw = 0.
        self.ticks = self.create_publisher(Int32MultiArray, 'encoder_ticks', 10)
        self.imu = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.corrected = self.create_publisher(Imu, 'imu/data', 10)
        self.bias = self.declare_parameter('gyro_bias', [0., 0., 0.]).value
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Twist, 'cmd_vel', self.move, 1)
        self.create_timer(.01, self.receive)

    def move(self, msg):
        try:
            packet = command(msg.linear.x, msg.angular.z)
        except ValueError as err:
            self.get_logger().warning(str(err))
            packet = b'D 0 0\n'
        self.usb.write(packet)

    def receive(self):
        self.buffer += self.usb.read(4096)
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            fields = line.split()
            now = self.get_clock().now()
            try:
                if len(fields) == 3 and fields[0] == b'E':
                    self.encoders(now, int(fields[1]), int(fields[2]))
                elif len(fields) == 7 and fields[0] == b'I':
                    msg = Imu()
                    msg.header.stamp = now.to_msg()
                    msg.header.frame_id = 'imu_link'
                    msg.orientation_covariance[0] = -1.
                    a, g = msg.linear_acceleration, msg.angular_velocity
                    a.x, a.y, a.z, g.x, g.y, g.z = map(float, fields[1:])
                    self.imu.publish(msg)
                    g.x -= self.bias[0]
                    g.y -= self.bias[1]
                    g.z -= self.bias[2]
                    for i in (0, 4, 8):
                        msg.angular_velocity_covariance[i] = 0.0001
                    self.corrected.publish(msg)
            except ValueError:
                continue

    def encoders(self, now, left, right):
        self.ticks.publish(Int32MultiArray(data=[left, right]))
        old = self.prev
        self.prev = (now, left, right)
        if old is None or now <= old[0]:
            return
        dt = (now-old[0]).nanoseconds * 1e-9

        def distance(delta):
            signed = (delta + 2**31) % 2**32 - 2**31
            return signed * math.tau * RADIUS / 96

        dl, dr = distance(left-old[1]), distance(right-old[2])
        ds, da = (dl+dr)/2, (dr-dl)/TRACK
        self.x += ds * math.cos(self.yaw + da/2)
        self.y += ds * math.sin(self.yaw + da/2)
        self.yaw += da
        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id, msg.child_frame_id = 'odom', 'base_link'
        pose = msg.pose.pose
        pose.position.x, pose.position.y = self.x, self.y
        pose.orientation.z = math.sin(self.yaw/2)
        pose.orientation.w = math.cos(self.yaw/2)
        msg.twist.twist.linear.x = ds/dt
        msg.twist.twist.angular.z = da/dt
        # Initial twist variances: x, lateral nonholonomic constraint, yaw rate.
        msg.twist.covariance[0] = .0016
        msg.twist.covariance[7] = .0001
        msg.twist.covariance[35] = .04
        self.odom.publish(msg)


def main():
    rclpy.init()
    node = Bridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.usb.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
