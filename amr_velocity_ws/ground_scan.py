"""Relative scan check, independent of AMCL, wheel odometry and gyro."""
import math
import time
import numpy as np
from scipy.spatial import cKDTree


def points(scan):
    r = np.asarray(scan.ranges)
    a = scan.angle_min + np.arange(len(r))*scan.angle_increment
    ok = np.isfinite(r) & (r > max(.25,scan.range_min)) & (r < min(7.,scan.range_max))
    return np.column_stack((r[ok]*np.cos(a[ok])+.1225,r[ok]*np.sin(a[ok])))


def match(before, after):
    if min(len(before),len(after)) < 100:
        raise ValueError('insufficient scan points')
    tree = cKDTree(before)
    def rot(a):
        c,s = math.cos(a),math.sin(a)
        return np.array([[c,s],[-s,c]])
    def score(a):
        return np.minimum(tree.query(after@rot(a))[0],.25).mean()
    angle = min(np.deg2rad(np.arange(-26,27)),key=score)
    shift = np.zeros(2)
    for _ in range(35):
        dist, idx = tree.query(after@rot(angle)+shift)
        ok = dist < min(.35,np.quantile(dist,.85)+.002)
        if ok.sum()<80:
            raise ValueError('poor scan overlap')
        x,y = after[ok],before[idx[ok]]
        u,_,v = np.linalg.svd((x-x.mean(0)).T@(y-y.mean(0)))
        m = u@v
        if np.linalg.det(m)<0:
            raise ValueError('ambiguous scan')
        angle = math.atan2(m[0,1],m[0,0])
        shift = y.mean(0)-x.mean(0)@m
    d = tree.query(after@rot(angle)+shift)[0]
    return (*shift,math.degrees(angle),np.median(d),np.mean(d<.05))


if __name__=='__main__':
    import rclpy, serial
    from sensor_msgs.msg import LaserScan
    rclpy.init()
    node=rclpy.create_node('ground_idle_check')
    scans=[]
    node.create_subscription(LaserScan,'scan',lambda msg:scans.append(points(msg)),rclpy.qos.qos_profile_sensor_data)
    port='/dev/serial/by-id/usb-Arduino_UNO_WiFi_R4_CMSIS-DAP_B43A45355BE4-if01'
    with serial.Serial(port,115200,timeout=.45,exclusive=True) as usb:
        for i in range(10):
            end=time.monotonic()+.8
            while time.monotonic()<end:
                rclpy.spin_once(node,timeout_sec=.05)
            usb.write(b'?\n')
            print(usb.readline().decode().strip(),flush=True)
    print('scan count',len(scans))
    if len(scans)>=10:
        print('dx dy yaw_deg median_residual_m fraction_within_5cm',match(scans[-10],scans[-1]))
    node.destroy_node();rclpy.shutdown()
