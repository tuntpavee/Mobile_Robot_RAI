#!/usr/bin/env python3
"""No motion. Project /scan_filtered into the map frame with the current TF and score how many
points land on a map wall (within one cell). Writes /tmp/guided_snap.json for render_snap.py."""
import json
import math
import threading
import time

import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.time import Time
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


rclpy.init()
n = rclpy.create_node('scan_match_check')
buf = Buffer()
TransformListener(buf, n)
st = {}
n.create_subscription(OccupancyGrid, '/map', lambda m: st.update(map=m),
                      QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
n.create_subscription(LaserScan, '/scan_filtered', lambda m: st.update(scan=m), 5)
ex = SingleThreadedExecutor()
ex.add_node(n)
threading.Thread(target=ex.spin, daemon=True).start()
end = time.time() + 10
while time.time() < end and not ('map' in st and 'scan' in st and buf.can_transform('map', st['scan'].header.frame_id, Time())):
    time.sleep(0.2)
m, s = st['map'], st['scan']
t = buf.lookup_transform('map', s.header.frame_id, Time()).transform
tx, ty, th = t.translation.x, t.translation.y, yaw_of(t.rotation)
b = buf.lookup_transform('map', 'base_footprint', Time()).transform
info = m.info
g = np.array(m.data, dtype=int).reshape(info.height, info.width)
pts = []
for k, r in enumerate(s.ranges):
    if s.range_min < r < min(s.range_max, 8.0):
        a = s.angle_min + k * s.angle_increment + th
        pts.append((tx + r * math.cos(a), ty + r * math.sin(a)))
hit = 0
for x, y in pts:
    i = int((x - info.origin.position.x) / info.resolution)
    j = int((y - info.origin.position.y) / info.resolution)
    if 0 <= i < info.width and 0 <= j < info.height and (g[max(j - 1, 0):j + 2, max(i - 1, 0):i + 2] > 50).any():
        hit += 1
print(f'pose x {b.translation.x:.2f} y {b.translation.y:.2f} yaw {math.degrees(yaw_of(b.rotation)):.1f} deg')
print(f'scan points on a map wall (+-1 cell): {hit}/{len(pts)} = {100 * hit / max(len(pts), 1):.0f}%')
json.dump({'w': info.width, 'h': info.height, 'res': info.resolution, 'ox': info.origin.position.x,
           'oy': info.origin.position.y, 'data': list(m.data), 'scan': pts,
           'pose': [b.translation.x, b.translation.y, yaw_of(b.rotation)]}, open('/tmp/guided_snap.json', 'w'))
ex.shutdown()
