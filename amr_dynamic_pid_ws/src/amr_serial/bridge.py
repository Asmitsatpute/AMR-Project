#!/usr/bin/env python3
import math
import time
import serial
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Int32MultiArray, String, Bool
from nav_msgs.msg import Odometry
from forward_guard import check_message
from teleop_policy import convert_twist, TRACK, RADIUS

PORT = '/dev/serial/by-id/usb-Arduino_UNO_WiFi_R4_CMSIS-DAP_B43A45355BE4-if01'


def command(v, w, cap=.12):
    if not math.isfinite(v) or not math.isfinite(w) or v < 0:
        raise ValueError('Forward-only: require finite nonnegative linear velocity')
    wheels = convert_twist((min(.12, cap, v), 0, 0, 0, 0, max(-.20, min(.20, w))))
    mode = 'W' if wheels.mode else 'V'
    return f'N1 {mode} {round(1000*wheels.left)} {round(1000*wheels.right)}\n'.encode()


class Bridge(Node):
    def __init__(self):
        super().__init__('amr_serial')
        port = self.declare_parameter('port', PORT).value
        self.usb = serial.Serial(port, 115200, timeout=0, write_timeout=.05, exclusive=True)
        self.enabled = self.declare_parameter('drive_enabled', False).value
        self.cap = self.declare_parameter('linear_cap', .12).value
        if not 0 < self.cap <= .12:
            raise ValueError('linear_cap must be in (0, 0.12]')
        self.status = self.create_publisher(String, 'drive_status', 10)
        self.available = self.create_publisher(Bool, 'drive_available', 1)
        self.fault = self.create_publisher(String, 'drive_fault', 1)
        self.last_fault = ''
        self.state = ''
        self.last_frame = 0.
        self.sent_motion = False
        self.last_scan = 0.
        self.buffer = b''
        self.prev = None
        self.x = self.y = self.yaw = 0.
        self.ticks = self.create_publisher(Int32MultiArray, 'encoder_ticks', 10)
        self.feedback = self.create_publisher(Int32MultiArray, 'wheel_control', 10)
        self.imu = self.create_publisher(Imu, 'imu/data_raw', 10)
        self.corrected = self.create_publisher(Imu, 'imu/data', 10)
        self.bias = self.declare_parameter('gyro_bias', [0., 0., 0.]).value
        self.odom = self.create_publisher(Odometry, 'odom', 10)
        if self.enabled:
            self.create_subscription(LaserScan, 'scan', self.scan, rclpy.qos.qos_profile_sensor_data)
            self.create_subscription(Twist, 'cmd_vel', self.move, 1)
        self.create_timer(.01, self.receive)

    def scan(self, msg):
        stamp = rclpy.time.Time.from_msg(msg.header.stamp)
        age = (self.get_clock().now()-stamp).nanoseconds*1e-9
        reason, _ = check_message(msg, age, .70)
        if reason != 'PASS':
            self.last_scan = 0.
            self.stop()
            return
        self.last_scan = time.monotonic()-age

    def stale(self):
        now = time.monotonic()
        return now-self.last_frame >= .15 or now-self.last_scan >= .32

    def stop(self, fault=True):
        if self.sent_motion:
            self.sent_motion = False
            if fault:
                self.enabled = False
            self.usb.write(command(0., 0.))

    def move(self, msg):
        if not self.enabled:
            return
        if self.state == 'WAIT':
            return
        if self.state not in ('READY', 'RUN') or self.stale():
            self.stop()
            return
        try:
            if any(x != 0 for x in (msg.linear.y, msg.linear.z, msg.angular.x, msg.angular.y)):
                raise ValueError('Unsupported Twist axis')
            packet = command(msg.linear.x, msg.angular.z, self.cap)
        except ValueError as err:
            self.get_logger().warning(str(err))
            self.stop()
            return
        if packet == command(0., 0.):
            self.stop(fault=False)
            return
        self.sent_motion = True
        self.usb.write(packet)

    def receive(self):
        if self.sent_motion and self.stale():
            self.stop()
        self.buffer += self.usb.read(4096)
        while b'\n' in self.buffer:
            line, self.buffer = self.buffer.split(b'\n', 1)
            fields = line.split()
            if len(fields) != 24 or fields[0] != b'R2':
                continue
            try:
                state = fields[1].decode('ascii')
                data = list(map(int, fields[2:]))
                if not all(-2**31 <= x < 2**31 for x in data):
                    continue
            except ValueError:
                continue
            now = self.get_clock().now()
            self.last_frame = time.monotonic()
            self.state = state if data[8] == 1 else 'IMU'
            if self.state == 'WAIT':
                self.stop(fault=False)
            elif self.state not in ('READY', 'RUN'):
                self.stop()
            healthy = self.state in ('WAIT', 'READY', 'RUN')
            self.available.publish(Bool(data=self.enabled and healthy and not self.stale()))
            if not healthy:
                report = (f'{self.state}: ticks={data[:2]} window={data[15:17]} '
                          f'expected_lead={data[17]/1000:.3f} targets={data[18:20]} '
                          f'pwm_before_stop={data[20:22]} gyro_z={data[14]*1e-6-self.bias[2]:.4f}')
                if self.last_fault != self.state:
                    self.get_logger().error(report)
                    self.last_fault = self.state
                    self.fault.publish(String(data=report))
            self.status.publish(String(data=self.state))
            self.encoders(now, *data[:2])
            self.feedback.publish(Int32MultiArray(data=data[2:8]))
            if data[8] != 1:
                continue
            msg = Imu()
            msg.header.stamp = now.to_msg()
            msg.header.frame_id = 'imu_link'
            msg.orientation_covariance[0] = -1.
            a, g = msg.linear_acceleration, msg.angular_velocity
            a.x, a.y, a.z, g.x, g.y, g.z = (x*1e-6 for x in data[9:15])
            self.imu.publish(msg)
            g.x -= self.bias[0]
            g.y -= self.bias[1]
            g.z -= self.bias[2]
            for i in (0, 4, 8):
                msg.angular_velocity_covariance[i] = .0001
            self.corrected.publish(msg)
        if len(self.buffer) > 256:
            self.buffer = b''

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
        try:
            node.stop()
        finally:
            node.usb.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
