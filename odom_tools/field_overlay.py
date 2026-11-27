#!/usr/bin/env python3
"""No motion. Draw the competition field layout in Foxglove: /field_layout (visualization_msgs/MarkerArray,
map frame): 5 x 5 m outline, 1 m zone grid with C_Zxy names, START zone (grey), red zone C_Z32.

Placement of the field in the map:
  field_overlay.py --frame             use ~/odom_tools/field_frame.json (map already has a field frame)
  field_overlay.py --start FX FY FYAW  the robot stands NOW at field pose (FX, FY, FYAW deg): the field is
                                       anchored to its current map pose (TF map -> base_footprint)
Runs until Ctrl-C, republishing at 1 Hz.
"""
import argparse
import json
import math
import os
import time

import rclpy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray

FRAME_FILE = os.path.expanduser('~/odom_tools/field_frame.json')
START_CELLS = [(3, 1), (4, 1), (5, 1)]
RED = (3, 2)


def main():
    p = argparse.ArgumentParser()
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument('--frame', action='store_true')
    g.add_argument('--start', nargs=3, type=float, metavar=('FX', 'FY', 'FYAW'))
    a = p.parse_args()
    if a.frame:
        d = json.load(open(FRAME_FILE))
        tx, ty, th = d['tx'], d['ty'], d['th']
    else:
        from rclpy.time import Time
        from tf2_ros import Buffer, TransformListener
        rclpy.init()
        n0 = rclpy.create_node('field_overlay_anchor')
        buf = Buffer()
        TransformListener(buf, n0)
        end = time.time() + 10
        while time.time() < end and not buf.can_transform('map', 'base_footprint', Time()):
            rclpy.spin_once(n0, timeout_sec=0.2)
        tr = buf.lookup_transform('map', 'base_footprint', Time()).transform
        rx, ry = tr.translation.x, tr.translation.y
        ryaw = math.atan2(2 * tr.rotation.w * tr.rotation.z, 1 - 2 * tr.rotation.z ** 2)
        n0.destroy_node()
        rclpy.shutdown()
        fx, fy, fyaw = a.start[0], a.start[1], math.radians(a.start[2])
        th = ryaw - fyaw                 # field x-axis direction in the map
        c, s = math.cos(th), math.sin(th)
        tx, ty = rx - (c * fx - s * fy), ry - (s * fx + c * fy)
        json.dump({'tx': tx, 'ty': ty, 'th': th, 'anchor_robot_map': [rx, ry, ryaw], 'anchor_robot_field': a.start},
                  open('/tmp/field_overlay_frame.json', 'w'))
    c, s = math.cos(th), math.sin(th)
    to_map = lambda fx, fy: (tx + c * fx - s * fy, ty + s * fx + c * fy)

    def pt(fx, fy, z=0.02):
        q = Point()
        q.x, q.y = to_map(fx, fy)
        q.z = z
        return q

    def base(mid, mtype, ns):
        m = Marker()
        m.header.frame_id = 'map'
        m.ns, m.id, m.type, m.action = ns, mid, mtype, Marker.ADD
        m.pose.orientation.z, m.pose.orientation.w = math.sin(th / 2), math.cos(th / 2)
        return m

    arr = MarkerArray()
    k = 0
    for cells, rgb, ns in ((START_CELLS, (0.55, 0.55, 0.55), 'start'), ([RED], (0.9, 0.15, 0.1), 'red_zone')):
        for (zx, zy) in cells:
            m = base(k, Marker.CUBE, ns)
            m.pose.position = pt(zx - 0.5, zy - 0.5, 0.005)
            m.scale.x = m.scale.y = 0.98
            m.scale.z = 0.01
            m.color.r, m.color.g, m.color.b, m.color.a = (*rgb, 0.45)
            arr.markers.append(m)
            k += 1
    grid = base(k, Marker.LINE_LIST, 'grid')
    grid.pose.orientation.z, grid.pose.orientation.w = 0.0, 1.0
    grid.scale.x = 0.015
    grid.color.r, grid.color.g, grid.color.b, grid.color.a = 0.2, 0.5, 1.0, 0.9
    for i in range(6):
        grid.points += [pt(i, 0), pt(i, 5), pt(0, i), pt(5, i)]
    arr.markers.append(grid)
    k += 1
    edge = base(k, Marker.LINE_STRIP, 'outline')
    edge.pose.orientation.z, edge.pose.orientation.w = 0.0, 1.0
    edge.scale.x = 0.05
    edge.color.r, edge.color.g, edge.color.b, edge.color.a = 0.1, 0.2, 0.9, 1.0
    edge.points = [pt(0, 0), pt(5, 0), pt(5, 5), pt(0, 5), pt(0, 0)]
    arr.markers.append(edge)
    k += 1
    for zx in range(1, 6):
        for zy in range(1, 6):
            t = base(k, Marker.TEXT_VIEW_FACING, 'zone_names')
            t.pose.position = pt(zx - 0.5, zy - 0.5, 0.1)
            t.scale.z = 0.18
            t.color.r, t.color.g, t.color.b, t.color.a = 0.1, 0.1, 0.4, 1.0
            t.text = f'C_Z{zx}{zy}' + (' START' if (zx, zy) in START_CELLS else '')
            arr.markers.append(t)
            k += 1

    rclpy.init()
    n = rclpy.create_node('field_overlay')
    pub = n.create_publisher(MarkerArray, '/field_layout', 1)
    corners = [to_map(*q) for q in ((0, 0), (5, 0), (5, 5), (0, 5))]
    print('field corners in map: ' + ', '.join(f'({x:.2f}, {y:.2f})' for x, y in corners), flush=True)
    print('publishing /field_layout at 1 Hz (add a 3D panel topic in Foxglove)', flush=True)
    try:
        while rclpy.ok():
            stamp = n.get_clock().now().to_msg()
            for m in arr.markers:
                m.header.stamp = stamp
            pub.publish(arr)
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass
    rclpy.shutdown()


if __name__ == '__main__':
    main()
