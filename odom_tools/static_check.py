#!/usr/bin/env python3
"""Stationary sensor health check for the iRED robot.

Run while the robot is NOT moving. Collects N seconds of data and prints
rates, gyro bias/noise, integrated yaw drift, encoder noise, and how far
each odometry source drifts while standing still.

Usage: python3 static_check.py [seconds]
"""
import math
import statistics as st
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from ired_msgs.msg import MotorData, IMUdata


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Check(Node):
    def __init__(self):
        super().__init__('static_check')
        self.d = {k: [] for k in [
            'raw', 'imu', 'rpy', 'motor', 'speed', 'odom', 'odom_icp', 'filtered', 'scan', 'scan_f']}
        self.t = {k: [] for k in self.d}
        s = self.create_subscription
        s(Twist, '/ired/imu/raw', lambda m: self.add('raw', m), 50)
        s(Imu, '/ired/imu/data', lambda m: self.add('imu', m), 50)
        s(IMUdata, '/ired/imu/rollpitchyaw', lambda m: self.add('rpy', m), 50)
        s(MotorData, '/ired/motor/data', lambda m: self.add('motor', m), 50)
        s(TwistStamped, '/ired/speed', lambda m: self.add('speed', m), 50)
        s(Odometry, '/odom', lambda m: self.add('odom', m), 50)
        s(Odometry, '/odom_icp', lambda m: self.add('odom_icp', m), 50)
        s(Odometry, '/odometry/filtered', lambda m: self.add('filtered', m), 50)
        s(LaserScan, '/scan', lambda m: self.add('scan', m), qos_profile_sensor_data)
        s(LaserScan, '/scan_filtered', lambda m: self.add('scan_f', m), qos_profile_sensor_data)

    def add(self, k, m):
        self.d[k].append(m)
        self.t[k].append(time.monotonic())


def rate(ts):
    if len(ts) < 2:
        return 0.0
    return (len(ts) - 1) / (ts[-1] - ts[0])


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 30.0
    rclpy.init()
    n = Check()
    end = time.monotonic() + dur
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    d, t = n.d, n.t

    print(f'== Rates over {dur:.0f}s (Hz)')
    for k in d:
        print(f'  {k:10s} {rate(t[k]):6.2f}  (n={len(d[k])})')

    if d['raw']:
        gz = [m.angular.z for m in d['raw']]
        gx = [m.angular.x for m in d['raw']]
        az = [m.linear.z for m in d['raw']]
        ax = [m.linear.x for m in d['raw']]
        print('== Raw IMU (/ired/imu/raw, firmware units)')
        print(f'  gyro z mean={st.mean(gz):+.4f} std={st.pstdev(gz):.4f}  (deg/s?)')
        print(f'  gyro x mean={st.mean(gx):+.4f} std={st.pstdev(gx):.4f}')
        print(f'  acc  x mean={st.mean(ax):+.4f}  acc z mean={st.mean(az):+.4f}  (m/s^2 or g?)')
        print(f'  unique gyro z values: {len(set(gz))}  sample: {gz[:8]}')
    if d['rpy']:
        y0, y1 = d['rpy'][0].yaw, d['rpy'][-1].yaw
        drift = math.degrees(y1 - y0)
        print(f'== Integrated yaw drift (imu.py): {drift:+.3f} deg in {dur:.0f}s '
              f'= {drift / dur * 60:+.2f} deg/min')
    if d['motor']:
        fb = list(zip(*[m.speed_fb for m in d['motor']]))
        sp = list(zip(*[m.speed_sp for m in d['motor']]))
        print('== Motor feedback (RPM) [FL, FR, RL, RR]')
        print('  fb mean ', [f'{st.mean(c):+.3f}' for c in fb])
        print('  fb std  ', [f'{st.pstdev(c):.3f}' for c in fb])
        print('  sp mean ', [f'{st.mean(c):+.3f}' for c in sp])
    for k in ['odom', 'odom_icp', 'filtered']:
        if len(d[k]) > 1:
            a, b = d[k][0].pose.pose, d[k][-1].pose.pose
            dx, dy = b.position.x - a.position.x, b.position.y - a.position.y
            dyaw = math.degrees(yaw_of(b.orientation) - yaw_of(a.orientation))
            m = d[k][-1]
            print(f'== {k}: frame {m.header.frame_id}->{m.child_frame_id}  '
                  f'drift dxy={math.hypot(dx, dy) * 100:.2f} cm  dyaw={dyaw:+.3f} deg  '
                  f'pose_cov diag=[{m.pose.covariance[0]:.3g},{m.pose.covariance[7]:.3g},{m.pose.covariance[35]:.3g}] '
                  f'twist_cov diag=[{m.twist.covariance[0]:.3g},{m.twist.covariance[7]:.3g},{m.twist.covariance[35]:.3g}]')
            vx = [x.twist.twist.linear.x for x in d[k]]
            wz = [x.twist.twist.angular.z for x in d[k]]
            print(f'     twist vx std={st.pstdev(vx):.4f} m/s  wz std={st.pstdev(wz):.4f} rad/s')
    if d['imu']:
        m = d['imu'][-1]
        print(f'== /ired/imu/data frame={m.header.frame_id} '
              f'orient_cov[8]={m.orientation_covariance[8]} gyro_cov[8]={m.angular_velocity_covariance[8]}')
    if d['scan']:
        m = d['scan'][-1]
        valid = sum(1 for r in m.ranges if m.range_min < r < m.range_max)
        print(f'== /scan frame={m.header.frame_id} beams={len(m.ranges)} valid={valid} '
              f'angle=[{m.angle_min:.3f},{m.angle_max:.3f}] inc={m.angle_increment:.5f} '
              f'range=[{m.range_min},{m.range_max}] scan_time={m.scan_time:.3f}')
    if d['scan_f']:
        m = d['scan_f'][-1]
        valid = sum(1 for r in m.ranges if m.range_min < r < m.range_max)
        print(f'== /scan_filtered frame={m.header.frame_id} valid={valid}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
