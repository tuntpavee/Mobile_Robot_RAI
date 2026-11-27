#!/usr/bin/env python3
"""Short scripted motion test for the iRED X-drive omni base.

!! THE ROBOT WILL MOVE !!  Needs ~0.5 m clear space on every side.
Sequence (each followed by 1.5 s stop):
  -vx 0.10 m/s for 3 s   (~30 cm backward)
  +wz 0.50 rad/s for 3 s (~86 deg CCW)
Ctrl-C at any time sends zero velocity.

For each segment it prints the mean of: commanded wheel RPM (speed_sp),
measured wheel RPM (speed_fb), FK body twist (/ired/speed), gyro z
(/ired/imu/data) and ICP twist (/odom_icp). Compare columns to find
sign / scale errors in the forward kinematics.

Usage: python3 motion_check.py [--dry]   (--dry prints the plan only)
"""
import math
import statistics as st
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from ired_msgs.msg import MotorData

SEGMENTS = [
    ('vx-', -0.10, 0.0, 0.0, 3.0),
    ('wz+', 0.0, 0.0, 0.50, 3.0),
]
PAUSE = 1.5


class Motion(Node):
    def __init__(self):
        super().__init__('motion_check')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.seg = None
        self.log = {}
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)
        self.create_subscription(TwistStamped, '/ired/speed', self.on_speed, 20)
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 20)
        self.create_subscription(Odometry, '/odom_icp', self.on_icp, 20)
        self.last_pose = {}
        for topic in ('/odom', '/odom_icp', '/odometry/filtered'):
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_pose(t, m), 20)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_ekf, 20)

    def on_pose(self, topic, m):
        p, q = m.pose.pose.position, m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.last_pose[topic] = (p.x, p.y, yaw)

    def on_ekf(self, m):
        t = m.twist.twist
        self.rec('ekf', [t.linear.x, t.linear.y, t.angular.z])

    def rec(self, key, val):
        if self.seg is not None:
            self.log.setdefault(self.seg, {}).setdefault(key, []).append(val)

    def on_motor(self, m):
        self.rec('sp', list(m.speed_sp))
        self.rec('fb', list(m.speed_fb))

    def on_speed(self, m):
        self.rec('fk', [m.twist.linear.x, m.twist.linear.y, m.twist.angular.z])

    def on_imu(self, m):
        self.rec('gyro', [m.angular_velocity.z])

    def on_icp(self, m):
        t = m.twist.twist
        self.rec('icp', [t.linear.x, t.linear.y, t.angular.z])

    def send(self, vx, vy, wz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        self.pub.publish(msg)

    def hold(self, name, vx, vy, wz, dur):
        # skip the first 0.7 s of each segment (acceleration transient)
        t0 = time.monotonic()
        while time.monotonic() - t0 < dur:
            self.seg = name if time.monotonic() - t0 > 0.7 else None
            self.send(vx, vy, wz)
            time.sleep(0.05)
        self.seg = None


def mean_cols(rows):
    return [st.mean(c) for c in zip(*rows)] if rows else []


def main():
    if '--dry' in sys.argv:
        for s in SEGMENTS:
            print(s)
        return
    rclpy.init()
    n = Motion()
    # callbacks in their own thread (spin_once in the control loop starved subscriptions)
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    snaps = []  # pose of each odom source before the test and after each segment
    try:
        n.hold(None, 0.0, 0.0, 0.0, 1.0)
        snaps.append(('start', dict(n.last_pose)))
        for name, vx, vy, wz, dur in SEGMENTS:
            print(f'-> {name}')
            n.hold(name, vx, vy, wz, dur)
            n.hold(None, 0.0, 0.0, 0.0, PAUSE)
            snaps.append((name, dict(n.last_pose)))
    finally:
        for _ in range(5):
            n.send(0.0, 0.0, 0.0)
            time.sleep(0.05)
    f = lambda xs: '[' + ', '.join(f'{x:+8.3f}' for x in xs) + ']'
    for name, vx, vy, wz, _ in SEGMENTS:
        L = n.log.get(name, {})
        print(f'\n== {name}  cmd vx={vx} vy={vy} wz={wz}')
        print('  speed_sp RPM [FL,FR,RL,RR]', f(mean_cols(L.get('sp', []))))
        print('  speed_fb RPM [FL,FR,RL,RR]', f(mean_cols(L.get('fb', []))))
        print('  FK  /ired/speed [vx,vy,wz]', f(mean_cols(L.get('fk', []))))
        print('  ICP /odom_icp   [vx,vy,wz]', f(mean_cols(L.get('icp', []))))
        print('  gyro z rad/s              ', f(mean_cols(L.get('gyro', []))))
        print('  EKF /odometry/filtered    ', f(mean_cols(L.get('ekf', []))))
    print('\n== Displacement per segment (distance m, yaw deg)')
    for (_, a), (name, b) in zip(snaps, snaps[1:]):
        parts = []
        for topic in ('/odom', '/odom_icp', '/odometry/filtered'):
            if topic in a and topic in b:
                d = math.hypot(b[topic][0] - a[topic][0], b[topic][1] - a[topic][1])
                dyaw = math.degrees(math.remainder(b[topic][2] - a[topic][2], 2 * math.pi))
                parts.append(f'{topic} d={d:.3f} yaw={dyaw:+6.1f}')
        print(f'  {name}: ' + ' | '.join(parts))
    ex.shutdown()
    spin_thread.join(timeout=2)
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
