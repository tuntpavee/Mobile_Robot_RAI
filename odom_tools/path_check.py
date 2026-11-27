#!/usr/bin/env python3
"""No motion. Ask Nav2's planner for the path from the robot to a goal (default: home_pose.json) and
report its length and how close it comes to given points (e.g. MPS boxes the lidar cannot see).
Usage: path_check.py [--goal x,y] [--avoid x,y ...]"""
import argparse
import json
import math
import os
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from nav2_msgs.action import ComputePathToPose


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--goal', default='')
    p.add_argument('--avoid', nargs='*', default=[])
    a = p.parse_args()
    if a.goal:
        gx, gy = map(float, a.goal.split(','))
        gyaw = 0.0
    else:
        h = json.load(open(os.path.expanduser('~/odom_tools/home_pose.json')))
        gx, gy, gyaw = h['x'], h['y'], h['yaw']
    rclpy.init()
    n = rclpy.create_node('path_check')
    ex = SingleThreadedExecutor()
    ex.add_node(n)
    threading.Thread(target=ex.spin, daemon=True).start()
    ac = ActionClient(n, ComputePathToPose, 'compute_path_to_pose')
    if not ac.wait_for_server(timeout_sec=5):
        print('planner not available')
        return
    g = ComputePathToPose.Goal()
    g.goal.header.frame_id = 'map'
    g.goal.pose.position.x, g.goal.pose.position.y = gx, gy
    g.goal.pose.orientation.z, g.goal.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
    g.use_start = False
    f = ac.send_goal_async(g)
    t0 = time.time()
    while not f.done() and time.time() - t0 < 10:
        time.sleep(0.05)
    r = f.result().get_result_async()
    while not r.done() and time.time() - t0 < 20:
        time.sleep(0.05)
    path = [(ps.pose.position.x, ps.pose.position.y) for ps in r.result().result.path.poses]
    if not path:
        print('NO PATH found')
        return
    length = sum(math.hypot(b[0] - a_[0], b[1] - a_[1]) for a_, b in zip(path, path[1:]))
    print(f'path {len(path)} poses, {length:.2f} m, from ({path[0][0]:.2f}, {path[0][1]:.2f}) to ({path[-1][0]:.2f}, {path[-1][1]:.2f})')
    for av in a.avoid:
        ax_, ay = map(float, av.split(','))
        d = min(math.hypot(x - ax_, y - ay) for x, y in path)
        print(f'  closest approach to ({ax_:.2f}, {ay:.2f}): {d:.2f} m (robot centre to box centre; '
              f'{"OK" if d > 0.55 else "TOO CLOSE"}: need > 0.55 m = 0.42 robot half-diagonal + 0.10 box + margin)')
    json.dump(path, open('/tmp/path_check.json', 'w'))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
