#!/usr/bin/env python3
"""Mock navigation challenge (mission 1) on the map, without the RefBox or a field frame.

Picks N random points in open floor Nav2 can reach (>= --clear m from walls, consecutive points
>= --spacing m apart), drives to each, holds --hold s and scores whether the robot stayed inside a
1 x 1 m square around the point (the 1 m zone of the rulebook). Returns home (home_pose.json) at the end.

  mission1_mock.py check [-n 12] [--seed S]   no motion: pick the points and plan every leg
  mission1_mock.py run   [-n 12] [--seed S]   MOVES THE ROBOT. Ctrl-C cancels and stops.
Writes ~/odom_tools/mission1_<time>.json. Use the same --seed for check and run to get the same points.
"""
import argparse
import json
import math
import os
import random
import signal
import sys
import time
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                                                   # noqa: E402
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy   # noqa: E402
from rclpy.signals import SignalHandlerOptions                 # noqa: E402
from nav_msgs.msg import OccupancyGrid                         # noqa: E402
from zone_runner import Runner                                 # noqa: E402
from rth import plan, ensure_localized, self_check_ok, go_home_first               # noqa: E402
from omni_escape import go_with_escape                         # noqa: E402

TOOLS = os.path.dirname(os.path.abspath(__file__))
ZONE_HALF = 0.5


def get_costmap(r):
    st = {}
    sub = r.node.create_subscription(
        OccupancyGrid, '/global_costmap/costmap', lambda m: st.update(m=m),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    t0 = time.time()
    while 'm' not in st and time.time() - t0 < 10:
        time.sleep(0.1)
    r.node.destroy_subscription(sub)
    return st.get('m')


def pick_points(m, start, n, clear, spacing, seed):
    w, h, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    d = m.data
    # reachable from the robot through cells that are not inscribed/lethal
    s = (int((start[1] - oy) / res), int((start[0] - ox) / res))
    seen = {s}
    q = deque([s])
    while q:
        j, i = q.popleft()
        for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nj, ni = j + dj, i + di
            if 0 <= nj < h and 0 <= ni < w and (nj, ni) not in seen and 0 <= d[nj * w + ni] < 100:   # same as the planner: only lethal blocks
                seen.add((nj, ni))
                q.append((nj, ni))
    # candidates: every cell within `clear` metres has cost 0 (no wall, no inflation) and is known
    r_ = int(clear / res)
    cands = []
    for (j, i) in seen:
        if j % 4 or i % 4:
            continue                                   # 0.2 m grid is plenty
        ok = True
        for dj in range(-r_, r_ + 1, 2):
            for di in range(-r_, r_ + 1, 2):
                jj, ii = j + dj, i + di
                if not (0 <= jj < h and 0 <= ii < w) or d[jj * w + ii] != 0:
                    ok = False
                    break
            if not ok:
                break
        if ok:
            cands.append((ox + (i + .5) * res, oy + (j + .5) * res))
    rng = random.Random(seed)
    pts, last = [], start
    tries = 0
    while len(pts) < n and tries < 5000:
        tries += 1
        p = rng.choice(cands)
        if math.hypot(p[0] - last[0], p[1] - last[1]) >= spacing:
            pts.append(p)
            last = p
    return pts, len(cands)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['check', 'run'])
    p.add_argument('-n', type=int, default=12)
    p.add_argument('--seed', type=int, default=None)
    p.add_argument('--hold', type=float, default=5.0)
    p.add_argument('--clear', type=float, default=0.6, help='min distance from walls, m')
    p.add_argument('--spacing', type=float, default=1.0, help='min distance between consecutive points, m')
    p.add_argument('--timeout', type=float, default=90.0)
    p.add_argument('--no-home', action='store_true', help='do not return home at the end')
    p.add_argument('--min-match', type=float, default=65, help='localization threshold, %% scan points on walls')
    a = p.parse_args()
    if a.seed is None:
        a.seed = int(time.time()) % 10000

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    r = Runner()
    if not ensure_localized(a.min_match, r.pose()):     # low score -> global search; accepts a pose it confirms
        print('ABORT: not localized')
        rclpy.shutdown()
        return
    if not self_check_ok(r):
        print('ABORT: self-check')
        rclpy.shutdown()
        return
    if a.mode == 'run' and not go_home_first(r):
        print('ABORT: could not get home before the mission')
        rclpy.shutdown()
        return
    m = get_costmap(r)
    if m is None:
        print('ABORT: no global costmap')
        rclpy.shutdown()
        return
    rx, ry, ryaw = r.pose()
    pts, ncand = pick_points(m, (rx, ry), a.n, a.clear, a.spacing, a.seed)
    print(f'seed {a.seed}: {len(pts)} points from {ncand} open candidates', flush=True)
    home = json.load(open(os.path.join(TOOLS, 'home_pose.json')))

    legs_ok = True
    prev = (rx, ry)
    total = 0.0
    for k, (x, y) in enumerate(pts, 1):
        print(f'  {k:2d}. ({x:5.2f}, {y:5.2f})', end='', flush=True)
        if a.mode == 'check':
            # plan from the previous point: use_start is not exposed, so plan from the robot and
            # estimate the leg as a straight line (planner path from the robot is checked for every point)
            path = plan(r, x, y, ryaw)
            ok = bool(path)
            legs_ok &= ok
            leg = math.hypot(x - prev[0], y - prev[1])
            total += leg
            print(f'  reachable {"yes" if ok else "NO"}, leg ~{leg:.1f} m', flush=True)
        else:
            print('', flush=True)
        prev = (x, y)
    if a.mode == 'check':
        print(f'route ~{total:.1f} m straight-line + return home; at ~0.08 m/s plus 5 s holds: '
              f'~{(total / 0.08 + a.n * (a.hold + 4)) / 60:.0f} min')
        print('CHECK', 'PASS' if legs_ok and len(pts) == a.n else 'FAIL', f'(run with --seed {a.seed} for these points)')
        rclpy.shutdown()
        return

    stop = {'flag': False}

    def on_sigint(*_):
        if not stop['flag']:
            stop['flag'] = True
            print('\ninterrupted: cancelling goal, zero /cmd_vel', flush=True)
            r.cancel()
            r.stop()
    signal.signal(signal.SIGINT, on_sigint)

    log = {'seed': a.seed, 'points': pts, 'legs': [], 'start': time.strftime('%Y-%m-%d %H:%M:%S')}
    t_run = time.time()
    try:
        for k, (x, y) in enumerate(pts, 1):
            if stop['flag']:
                break
            heading = r.pose()[2]
            print(f'[{k}/{len(pts)}] -> ({x:.2f}, {y:.2f})', flush=True)
            st, dt = go_with_escape(r, x, y, heading, a.timeout)
            inside, samples = True, 0
            if st == 'succeeded':
                h0 = time.time()
                while time.time() - h0 < a.hold and not stop['flag']:
                    px, py, _ = r.pose()
                    inside &= abs(px - x) < ZONE_HALF and abs(py - y) < ZONE_HALF
                    samples += 1
                    time.sleep(0.2)
            px, py, _ = r.pose()
            err = math.hypot(px - x, py - y)
            counted = st == 'succeeded' and inside and samples * 0.2 >= a.hold - 0.3
            log['legs'].append({'k': k, 'goal': [x, y], 'status': st, 'drive_s': round(dt, 1),
                                'err_m': round(err, 3), 'counted': counted})
            print(f'      {st} in {dt:.1f} s, {err * 100:.0f} cm from the point, '
                  f'{"COUNTED" if counted else "not counted"}', flush=True)
            if st != 'succeeded':
                print('      stopping the mission (goal did not succeed)')
                break
        if not stop['flag'] and not a.no_home:
            print('[home] returning to home...', flush=True)
            st, dt = go_with_escape(r, home['x'], home['y'], home['yaw'], a.timeout)
            px, py, pyaw = r.pose()
            print(f'      {st} in {dt:.1f} s, {100 * math.hypot(px - home["x"], py - home["y"]):.0f} cm from home', flush=True)
            log['home'] = {'status': st, 'drive_s': round(dt, 1)}
    finally:
        r.cancel()
        r.stop()
        log['total_s'] = round(time.time() - t_run, 1)
        out = os.path.expanduser(time.strftime('~/odom_tools/mission1_%Y%m%d_%H%M%S.json'))
        json.dump(log, open(out, 'w'), indent=1)
        good = [l for l in log['legs'] if l['counted']]
        print(f'\nzones counted {len(good)}/{len(pts)}, total {log["total_s"]:.0f} s')
        if good:
            print(f'mean drive {sum(l["drive_s"] for l in good) / len(good):.1f} s/point, mean stop error '
                  f'{100 * sum(l["err_m"] for l in good) / len(good):.0f} cm, max {100 * max(l["err_m"] for l in good):.0f} cm')
        print('saved', out)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
