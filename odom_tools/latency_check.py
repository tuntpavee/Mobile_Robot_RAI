#!/usr/bin/env python3
"""Measure pipeline latency, robot stationary, nothing commanded.

For each downstream message, latency = its arrival time minus the arrival time
of the most recent upstream message it could be based on:
  /ired/motor/data -> /ired/speed -> /odom -> /odometry/filtered
  /ired/imu/raw    -> /ired/imu/data
Also reports header-stamp age (arrival - header.stamp) for stamped topics.
Usage: python3 latency_check.py [seconds]
"""
import statistics as st
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
from ired_msgs.msg import MotorData

CHAIN = [('/ired/motor/data', '/ired/speed'), ('/ired/speed', '/odom'),
         ('/odom', '/odometry/filtered'), ('/ired/imu/raw', '/ired/imu/data')]


class Lat(Node):
    def __init__(self):
        super().__init__('latency_check')
        self.last = {}
        self.lat = {c: [] for c in CHAIN}
        self.age = {}
        self.record = False
        for topic, typ in [('/ired/motor/data', MotorData), ('/ired/speed', TwistStamped),
                           ('/odom', Odometry), ('/odometry/filtered', Odometry),
                           ('/ired/imu/raw', Twist), ('/ired/imu/data', Imu)]:
            self.create_subscription(typ, topic, lambda m, t=topic: self.on(t, m), 50)

    def on(self, topic, m):
        now = self.get_clock().now()
        if self.record:
            for up, down in CHAIN:
                if down == topic and up in self.last:
                    self.lat[(up, down)].append((now - self.last[up]).nanoseconds / 1e6)
            if hasattr(m, 'header'):
                stamp = rclpy.time.Time.from_msg(m.header.stamp)
                self.age.setdefault(topic, []).append((now - stamp).nanoseconds / 1e6)
        self.last[topic] = now


def main():
    dur = float(sys.argv[1]) if len(sys.argv) > 1 else 20.0
    rclpy.init()
    n = Lat()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    time.sleep(4.0)  # discovery
    n.record = True
    time.sleep(dur)
    ex.shutdown()
    th.join(timeout=2)
    print(f'== Latency over {dur:.0f} s (ms): mean / p90 / max')
    for (up, down), v in n.lat.items():
        if v:
            v = sorted(v)
            print(f'  {up:18s} -> {down:20s} {st.mean(v):6.1f} / {v[int(len(v) * 0.9)]:6.1f} / {v[-1]:6.1f}  (n={len(v)})')
    print('== Header stamp age at arrival (ms): mean / max')
    for t, v in n.age.items():
        print(f'  {t:20s} {st.mean(v):6.1f} / {max(v):6.1f}')
    n.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
