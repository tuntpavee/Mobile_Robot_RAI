#!/usr/bin/env python3
"""Print every odometry twist above a small threshold for N seconds.

Start this BEFORE launching bringup to catch startup spikes that push the EKF pose.
Usage: python3 startup_watch.py [seconds]
"""
import sys
import time

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu


class Watch(Node):
    def __init__(self):
        super().__init__('startup_watch')
        self.t0 = time.monotonic()
        for topic in ['/odom', '/odom_icp', '/odometry/filtered']:
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_odom(t, m), 50)
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 50)

    def stamp(self):
        return f'{time.monotonic() - self.t0:6.2f}s'

    def on_odom(self, topic, m):
        v = m.twist.twist
        p = m.pose.pose.position
        if abs(v.linear.x) > 0.03 or abs(v.linear.y) > 0.03 or abs(v.angular.z) > 0.05:
            print(f'{self.stamp()} {topic:20s} vx={v.linear.x:+.3f} vy={v.linear.y:+.3f} '
                  f'wz={v.angular.z:+.3f}  pose=({p.x:+.3f},{p.y:+.3f})', flush=True)

    def on_imu(self, m):
        if abs(m.angular_velocity.z) > 0.05:
            print(f'{self.stamp()} /ired/imu/data       wz={m.angular_velocity.z:+.3f}', flush=True)


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 25.0
    rclpy.init()
    n = Watch()
    end = time.monotonic() + dur
    while time.monotonic() < end:
        rclpy.spin_once(n, timeout_sec=0.1)
    print('done')


if __name__ == '__main__':
    main()
