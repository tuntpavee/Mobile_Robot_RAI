#!/usr/bin/env python3
"""Find flat walls around the robot in one averaged lidar scan (robot does not move).

For each wall prints: direction of the perpendicular from the robot to the wall
(deg, 0 = robot front, + = left/CCW), perpendicular distance, length, flatness.
"Turn" is how far the robot must rotate (+ = CCW/left) to face that wall squarely.
Usage: python3 find_walls.py
"""
import math
import random
import statistics as st
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

MAX_RANGE = 3.0
INLIER = 0.02      # m
MIN_INLIERS = 25
MIN_LENGTH = 0.5   # m


class Grab(Node):
    def __init__(self):
        super().__init__('find_walls')
        self.scans = []
        self.create_subscription(LaserScan, '/scan_filtered', self.scans.append, qos_profile_sensor_data)


def points(scans):
    pts = []
    for s in scans:
        for i, r in enumerate(s.ranges):
            if s.range_min < r < min(s.range_max, MAX_RANGE) and math.isfinite(r):
                t = s.angle_min + i * s.angle_increment
                pts.append((r * math.cos(t), r * math.sin(t)))
    return pts


def line_from(p, q):
    # normal form: x cos(a) + y sin(a) = d, d >= 0
    a = math.atan2(q[0] - p[0], -(q[1] - p[1]))
    d = p[0] * math.cos(a) + p[1] * math.sin(a)
    if d < 0:
        a, d = a + math.pi, -d
    return math.remainder(a, 2 * math.pi), d


def refine(inl):
    # total least squares
    mx, my = st.mean(p[0] for p in inl), st.mean(p[1] for p in inl)
    sxx = sum((p[0] - mx) ** 2 for p in inl)
    syy = sum((p[1] - my) ** 2 for p in inl)
    sxy = sum((p[0] - mx) * (p[1] - my) for p in inl)
    a = 0.5 * math.atan2(2 * sxy, sxx - syy) + math.pi / 2  # normal = minor axis
    d = mx * math.cos(a) + my * math.sin(a)
    if d < 0:
        a, d = a + math.pi, -d
    res = [p[0] * math.cos(a) + p[1] * math.sin(a) - d for p in inl]
    along = [-p[0] * math.sin(a) + p[1] * math.cos(a) for p in inl]
    return math.remainder(a, 2 * math.pi), d, st.pstdev(res), max(along) - min(along)


def main():
    rclpy.init()
    n = Grab()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    t0 = time.monotonic()
    while len(n.scans) < 5 and time.monotonic() - t0 < 10:
        time.sleep(0.1)
    scans = list(n.scans[-5:])
    ex.shutdown()
    th.join(timeout=2)
    n.destroy_node()
    rclpy.shutdown()

    pts = points(scans)
    random.seed(1)
    walls = []
    while len(pts) > MIN_INLIERS:
        best = []
        for _ in range(400):
            p, q = random.sample(pts, 2)
            if math.dist(p, q) < 0.2:
                continue
            a, d = line_from(p, q)
            inl = [r for r in pts if abs(r[0] * math.cos(a) + r[1] * math.sin(a) - d) < INLIER]
            if len(inl) > len(best):
                best = inl
        if len(best) < MIN_INLIERS:
            break
        a, d, res, length = refine(best)
        if length >= MIN_LENGTH:
            walls.append((d, math.degrees(a), length, res, len(best)))
        bs = set(best)
        pts = [r for r in pts if r not in bs]

    print(f'scans used: {len(scans)}')
    if not walls:
        print('no flat walls within 3 m')
    for d, a, length, res, k in sorted(walls):
        print(f'wall: distance {d:.2f} m  direction {a:+6.1f} deg  length {length:.2f} m  '
              f'flatness {res * 1000:.0f} mm  ({k} pts)  -> turn {a:+.0f} deg to face it')


if __name__ == '__main__':
    main()
