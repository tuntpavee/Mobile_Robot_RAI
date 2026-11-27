#!/usr/bin/env python3
"""No motion. Print the robot's FIELD pose as JSON lines {"x","y","yaw"} (m, m, rad) at --rate Hz on stdout.
Used by refbox_relay.sh on the Mac: ssh robot 'python3 -u refbox_pose_stream.py' | mosquitto_pub -l -t <ip>/pose.
Prints nothing while there is no map -> base_footprint transform (the RefBox then sees no beacon)."""
import argparse
import json
import math
import os
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                                                   # noqa: E402
from rclpy.executors import SingleThreadedExecutor             # noqa: E402
from rclpy.time import Time                                    # noqa: E402
from tf2_ros import Buffer, TransformListener                  # noqa: E402
from zone_runner import load_frame                             # noqa: E402


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--rate', type=float, default=5.0)
    a = p.parse_args()
    fr, _ = load_frame()
    rclpy.init()
    node = rclpy.create_node('refbox_pose_stream')
    buf = Buffer()
    TransformListener(buf, node)
    ex = SingleThreadedExecutor()
    ex.add_node(node)
    threading.Thread(target=ex.spin, daemon=True).start()
    try:
        while rclpy.ok():
            try:
                t = buf.lookup_transform('map', 'base_footprint', Time()).transform
                q = t.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                fx, fy, fyaw = fr.to_field(t.translation.x, t.translation.y, yaw)
                fyaw = math.atan2(math.sin(fyaw), math.cos(fyaw))
                print(json.dumps({'x': round(fx, 3), 'y': round(fy, 3), 'yaw': round(fyaw, 3)}), flush=True)
            except Exception:
                pass
            time.sleep(1.0 / a.rate)
    except (KeyboardInterrupt, BrokenPipeError):
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
