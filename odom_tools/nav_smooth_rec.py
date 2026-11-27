#!/usr/bin/env python3
"""Record a Nav2 run and score its smoothness. No motion: listens only.

Usage: python3 nav_smooth_rec.py <seconds> <label>
Records /cmd_vel_nav (DWB), /cmd_vel (to wheels), /odometry/filtered, /ired/motor/data.
Writes ~/odom_tools/nav_smooth_<label>.json and prints a score.
"""
import json
import math
import os
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from ired_msgs.msg import MotorData


def main():
    dur, label = float(sys.argv[1]), sys.argv[2]
    rclpy.init()
    n = rclpy.create_node('nav_smooth_rec')
    data = {'nav': [], 'cmd': [], 'odom': [], 'motor': []}
    t0 = time.monotonic()
    now = lambda: time.monotonic() - t0

    def tw(key):
        def cb(m):
            t = m.twist
            data[key].append([now(), t.linear.x, t.linear.y, t.angular.z])
        return cb

    n.create_subscription(TwistStamped, '/cmd_vel_nav', tw('nav'), 20)
    n.create_subscription(TwistStamped, '/cmd_vel', tw('cmd'), 20)

    def odom_cb(m):
        p, q, v = m.pose.pose.position, m.pose.pose.orientation, m.twist.twist
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        data['odom'].append([now(), p.x, p.y, yaw, v.linear.x, v.linear.y, v.angular.z])
    n.create_subscription(Odometry, '/odometry/filtered', odom_cb, 20)
    n.create_subscription(MotorData, '/ired/motor/data',
                          lambda m: data['motor'].append([now(), list(m.speed_sp), list(m.speed_fb)]), 20)

    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    print(f'recording {dur:.0f} s - send the goal now', flush=True)
    try:
        while now() < dur:
            time.sleep(0.2)
    except KeyboardInterrupt:
        pass
    ex.shutdown()
    out = os.path.expanduser(f'~/odom_tools/nav_smooth_{label}.json')
    json.dump(data, open(out, 'w'))
    score(data)
    print('saved', out)


def score(d):
    cmd = d['cmd']
    moving = [c for c in cmd if math.hypot(c[1], c[2]) > 0.005 or abs(c[3]) > 0.02]
    if len(moving) < 5:
        print('no motion recorded')
        return
    ta, tb = moving[0][0], moving[-1][0]
    run = [c for c in cmd if ta <= c[0] <= tb]
    sp = [math.hypot(c[1], c[2]) for c in run]
    # stop-go: commanded speed drops below 0.01 after having been above 0.04
    stops, hi = 0, False
    for v in sp:
        if v > 0.04:
            hi = True
        elif v < 0.01 and hi:
            stops, hi = stops + 1, False
    jumps = [abs(b - a) for a, b in zip(sp, sp[1:])]
    wz = [c[3] for c in run]
    flips = sum(1 for a, b in zip(wz, wz[1:]) if a * b < 0 and abs(a) > 0.03 and abs(b) > 0.03)
    od = [o for o in d['odom'] if ta <= o[0] <= tb]
    path = sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in zip(od, od[1:]))
    yaw_span = (max(o[3] for o in od) - min(o[3] for o in od)) if od else 0
    print(f'run {tb - ta:.1f} s, path {path:.2f} m, mean cmd speed {sum(sp) / len(sp):.3f} m/s')
    print(f'stop-go events {stops}, max speed step {max(jumps):.3f} m/s, '
          f'wz sign flips {flips}, rms wz {math.sqrt(sum(w * w for w in wz) / len(wz)):.3f} rad/s, '
          f'heading span {math.degrees(yaw_span):.0f} deg')


if __name__ == '__main__':
    if len(sys.argv) == 3 and sys.argv[1] == '--score':
        score(json.load(open(sys.argv[2])))
    else:
        main()
