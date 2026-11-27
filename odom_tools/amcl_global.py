#!/usr/bin/env python3
"""AMCL global localization without moving: scatter particles, then force scan updates.
Usage: python3 amcl_global.py [updates]   (no motion)"""
import math
import sys
import threading
import time

import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped
from std_srvs.srv import Empty


def main():
    updates = int(sys.argv[1]) if len(sys.argv) > 1 else 40
    rclpy.init()
    n = rclpy.create_node('amcl_global')
    last = {}
    qos = QoSProfile(depth=5, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
    n.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: last.update(m=m), qos)
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    glob = n.create_client(Empty, '/reinitialize_global_localization')
    nomo = n.create_client(Empty, '/request_nomotion_update')
    for c in (glob, nomo):
        if not c.wait_for_service(timeout_sec=5):
            print('service missing', c.srv_name)
            return

    def call(c):
        f = c.call_async(Empty.Request())
        t = time.time() + 5
        while not f.done() and time.time() < t:
            time.sleep(0.05)

    call(glob)
    print('particles scattered over the map')
    for i in range(updates):
        call(nomo)
        time.sleep(0.4)
        if 'm' in last and (i % 5 == 4 or i == updates - 1):
            m = last['m'].pose
            p, q, c = m.pose.position, m.pose.orientation, m.covariance
            yaw = math.degrees(2 * math.atan2(q.z, q.w))
            print(f'{i + 1:3d}: x {p.x:6.2f} y {p.y:6.2f} yaw {yaw:7.1f}  '
                  f'std xy {math.sqrt(c[0]):.2f} {math.sqrt(c[7]):.2f} m, yaw {math.degrees(math.sqrt(c[35])):.0f} deg', flush=True)
    ex.shutdown()


if __name__ == '__main__':
    main()
