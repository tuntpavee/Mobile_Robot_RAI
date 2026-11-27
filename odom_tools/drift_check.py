#!/usr/bin/env python3
"""Measure pose drift of each odometry source while the robot stands still.

Usage: python3 drift_check.py [seconds]   (robot must not move; nothing is commanded)
Prints, per source, total drift over the window, worst excursion from the start
pose, and drift rate in cm/min.
"""
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from nav_msgs.msg import Odometry
from ired_msgs.msg import MotorData

TOPICS = ('/odom', '/odom_icp', '/odometry/filtered')


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Drift(Node):
    def __init__(self):
        super().__init__('drift_check')
        self.hist = {t: [] for t in TOPICS}
        self.moving = 0
        for t in TOPICS:
            self.create_subscription(Odometry, t, lambda m, t=t: self.on_odom(t, m), 50)
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)

    def on_odom(self, topic, m):
        p = m.pose.pose
        self.hist[topic].append((p.position.x, p.position.y, yaw_of(p.orientation)))

    def on_motor(self, m):
        if any(abs(v) > 0.5 for v in m.speed_fb):
            self.moving += 1


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
    rclpy.init()
    n = Drift()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15 and not all(len(n.hist[t]) >= 3 for t in TOPICS):
        time.sleep(0.2)
    for t in TOPICS:
        n.hist[t].clear()
    time.sleep(dur)
    ex.shutdown()
    th.join(timeout=2)

    print(f'== Drift at rest over {dur:.0f} s'
          + ('   WARNING: wheels moved during the window!' if n.moving else ''))
    for t in TOPICS:
        h = n.hist[t]
        if len(h) < 2:
            print(f'  {t:20s} no data')
            continue
        x0, y0, a0 = h[0]
        x1, y1, a1 = h[-1]
        d = math.hypot(x1 - x0, y1 - y0)
        worst = max(math.hypot(x - x0, y - y0) for x, y, _ in h)
        dyaw = math.degrees(math.remainder(a1 - a0, 2 * math.pi))
        print(f'  {t:20s} drift {d * 100:6.2f} cm  worst {worst * 100:6.2f} cm  '
              f'rate {d * 100 / dur * 60:6.2f} cm/min  yaw {dyaw:+.2f} deg')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
