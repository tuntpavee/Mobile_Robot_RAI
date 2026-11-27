#!/usr/bin/env python3
"""Omni helpers for the iRED square base (0.6 x 0.6 m): self-scan check and escape-from-wall.

  self_check(node)   -> list of lidar points (base_link) inside the footprint + 1 cm. Anything there
                        is part of / attached to the robot and blocks every Nav2 stop zone.
  escape(node, pub)  -> slide ~10 cm toward the most open direction (16 directions, square footprint
                        swept along each), at 0.05 m/s with a live clearance check. Publishes
                        /cmd_vel directly, so call it only when Nav2 has no active goal.
  go_with_escape(runner, x, y, yaw, timeout)
                     -> runner.go(); on abort/timeout: wait for Nav2 to release /cmd_vel, escape, retry.
CLI (no motion): omni_escape.py check   -> self-check + best escape direction, without driving.
"""
import math
import sys
import threading
import time

import rclpy
from rclpy.time import Time
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

HALF = 0.30            # footprint half-size, m
SELF_MARGIN = 0.01
ESC_MARGIN = 0.02      # keep this much between the body and any point while escaping
ESC_DIST = 0.10
ESC_SPEED = 0.05
N_DIRS = 16


class ScanSource:
    """Latest /scan_filtered as points in base_link."""

    def __init__(self, node):
        self.node = node
        self.tf = Buffer()
        TransformListener(self.tf, node)
        self.scan = None
        self.lock = threading.Lock()
        node.create_subscription(LaserScan, '/scan_filtered', self._cb, 5)

    def _cb(self, m):
        with self.lock:
            self.scan = m

    def points(self, timeout=3.0):
        end = time.time() + timeout
        while time.time() < end:
            with self.lock:
                s = self.scan
            if s is not None and self.tf.can_transform('base_link', s.header.frame_id, Time()):
                t = self.tf.lookup_transform('base_link', s.header.frame_id, Time()).transform
                yaw = math.atan2(2 * t.rotation.w * t.rotation.z, 1 - 2 * t.rotation.z ** 2)
                pts = []
                for k, r in enumerate(s.ranges):
                    if s.range_min < r < min(s.range_max, 3.0):
                        a = s.angle_min + k * s.angle_increment + yaw
                        pts.append((t.translation.x + r * math.cos(a), t.translation.y + r * math.sin(a)))
                return pts
            time.sleep(0.05)
        return None


def inside(p, half):
    return abs(p[0]) < half and abs(p[1]) < half


def self_check(src, scans=3):
    """Points inside the footprint seen in every one of `scans` scans (ignores single-scan noise)."""
    hits = None
    for _ in range(scans):
        pts = src.points() or []
        cur = {(round(x, 2), round(y, 2)) for x, y in pts if inside((x, y), HALF + SELF_MARGIN)}
        hits = cur if hits is None else {h for h in hits if any(abs(h[0] - c[0]) <= 0.02 and abs(h[1] - c[1]) <= 0.02 for c in cur)}
        time.sleep(0.2)
    return sorted(hits or [])


def free_distance(pts, d, cap=0.40):
    """How far the square footprint can slide in direction d (rad) before touching a point."""
    dx, dy = math.cos(d), math.sin(d)
    lim = HALF + ESC_MARGIN
    outside = [p for p in pts if not inside(p, HALF)]          # points inside = self, cannot be escaped
    # a point already within the margin only matters if this direction moves toward it
    outside = [p for p in outside if not (inside(p, lim) and p[0] * dx + p[1] * dy <= 0)]
    t = 0.0
    while t < cap:
        cx, cy = t * dx, t * dy
        if any(abs(px - cx) < lim and abs(py - cy) < lim for px, py in outside):
            return max(t - 0.01, 0.0)
        t += 0.01
    return cap


def best_direction(pts):
    best = None
    for k in range(N_DIRS):
        d = -math.pi + k * 2 * math.pi / N_DIRS
        f = free_distance(pts, d)
        # tie-break: prefer moving away from the closest point
        near = min(pts, key=lambda p: math.hypot(*p)) if pts else (0, 0)
        away = -math.cos(d - math.atan2(near[1], near[0]))
        key = (round(f, 2), away)
        if best is None or key > best[0]:
            best = (key, d, f)
    return best[1], best[2]


def escape(node, src, pub, dist=ESC_DIST, speed=ESC_SPEED, log=print):
    pts = src.points()
    if pts is None:
        log('escape: no scan')
        return False
    d, f = best_direction(pts)
    log(f'escape: sliding toward {math.degrees(d):+.0f} deg (robot frame), {f * 100:.0f} cm free')
    if f < dist + 0.02:
        log('escape: no direction with enough room, giving up')
        return False
    msg = TwistStamped()
    msg.header.frame_id = 'base_link'
    t0 = time.time()
    ok = True
    while time.time() - t0 < dist / speed:
        pts = src.points(0.5)
        remaining = dist - (time.time() - t0) * speed
        if pts is None or free_distance(pts, d) < remaining + 0.01:
            log('escape: clearance closed, stopping')
            ok = False
            break
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.twist.linear.x, msg.twist.linear.y = speed * math.cos(d), speed * math.sin(d)
        pub.publish(msg)
        time.sleep(0.1)
    msg.twist.linear.x = msg.twist.linear.y = 0.0
    for _ in range(10):
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        time.sleep(0.05)
    return ok


def go_with_escape(r, x, y, yaw, timeout, tries=2, log=print):
    """runner.go with up to `tries` escape-and-retry rounds. Returns (status, seconds)."""
    if not hasattr(r, '_scan_src'):
        r._scan_src = ScanSource(r.node)
    total = 0.0
    st = 'not started'
    for k in range(tries + 1):
        st, dt = r.go(x, y, yaw, timeout)
        total += dt
        if st == 'succeeded' or st == 'canceled' or k == tries:
            break
        log(f'      {st}: escape and retry ({k + 1}/{tries})')
        time.sleep(2.5)                       # collision monitor keeps publishing zero for 2 s after a stop
        if not escape(r.node, r._scan_src, r.cmd_pub, log=log):
            break
    return st, total


def main():
    if len(sys.argv) < 2 or sys.argv[1] != 'check':
        print(__doc__)
        return
    rclpy.init()
    n = rclpy.create_node('omni_escape_check')
    from rclpy.executors import SingleThreadedExecutor
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    src = ScanSource(n)
    hits = self_check(src)
    if hits:
        xs, ys = [h[0] for h in hits], [h[1] for h in hits]
        print(f'SELF-CHECK FAIL: {len(hits)} lidar points inside the footprint, x {min(xs):+.2f}..{max(xs):+.2f}, '
              f'y {min(ys):+.2f}..{max(ys):+.2f} m (base_link). Something on the robot is in the lidar plane.')
    else:
        print('SELF-CHECK PASS: nothing inside the footprint')
    pts = src.points()
    d, f = best_direction(pts)
    print(f'escape direction would be {math.degrees(d):+.0f} deg (robot frame, 0 = front, +90 = left), {f * 100:.0f} cm free')
    for k in range(0, N_DIRS, 2):
        dd = -math.pi + k * 2 * math.pi / N_DIRS
        print(f'  {math.degrees(dd):+5.0f} deg: {free_distance(pts, dd) * 100:4.0f} cm free')
    ex.shutdown()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
