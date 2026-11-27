#!/usr/bin/env python3
"""Mock RefBox navigation challenge: drive Nav2 through random field zones and score the run.

The rulebook (ILC Navigation Challenge): 12 random zones from the RefBox, stay in each zone for
at least 5 s, until all are visited. Field 5 x 5 m, 1 m zones C_Z11..C_Z55; zone C_Zxy has its
centre at field (x - 0.5, y - 0.5).

Usage (needs bringup + Nav2 + a localized AMCL):
  zone_runner.py calibrate [--start-x 4.5 --start-y 0.5 --start-yaw 180]
        no motion: the robot stands at that field pose; saves the field->map transform
  zone_runner.py check [-n 12] [--seed S] [--avoid C_Z33,C_Z42] [--zones C_Z11,C_Z25,...]
        no motion: prints the zones, their map coordinates and whether each is free on the map
  zone_runner.py run   [same options] [--hold 5] [--timeout 90]
        MOVES THE ROBOT. Ctrl-C cancels the goal and sends zero /cmd_vel.
  zone_runner.py home [--check]
        MOVES THE ROBOT (unless --check): Nav2 back to ~/odom_tools/home_pose.json (x, y, yaw in map).
Writes ~/odom_tools/zone_run_<time>.json.
"""
import argparse
import json
import math
import os
import random
import signal
import sys
import threading
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped, TwistStamped
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateToPose
from tf2_ros import Buffer, TransformListener

FIELD = 5
ZONE = 1.0
FRAME_FILE = os.path.expanduser('~/odom_tools/field_frame.json')
HOME_FILE = os.path.expanduser('~/odom_tools/home_pose.json')
FREE_RADIUS = 0.30          # map cells within this radius of a zone centre must be free
STOP_REPEAT = 10


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def zone_centre(name):
    x, y = int(name[-2]), int(name[-1])
    return x - 0.5, y - 0.5


def zone_of(fx, fy):
    if not (0 <= fx < FIELD and 0 <= fy < FIELD):
        return None
    return f'C_Z{int(fx) + 1}{int(fy) + 1}'


class Frame:
    """field <-> map transform: map = R(th) * field + t."""

    def __init__(self, tx, ty, th):
        self.tx, self.ty, self.th = tx, ty, th

    def to_map(self, fx, fy, fyaw=0.0):
        c, s = math.cos(self.th), math.sin(self.th)
        return self.tx + c * fx - s * fy, self.ty + s * fx + c * fy, fyaw + self.th

    def to_field(self, mx, my, myaw=0.0):
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dy = mx - self.tx, my - self.ty
        return c * dx + s * dy, -s * dx + c * dy, myaw - self.th

    @staticmethod
    def from_robot(map_pose, field_pose):
        (mx, my, myaw), (fx, fy, fyaw) = map_pose, field_pose
        th = myaw - fyaw
        c, s = math.cos(th), math.sin(th)
        return Frame(mx - (c * fx - s * fy), my - (s * fx + c * fy), th)


class Runner:
    def __init__(self):
        self.node = rclpy.create_node('zone_runner')
        self.tf = Buffer()
        TransformListener(self.tf, self.node)
        self.map = None
        self.node.create_subscription(
            OccupancyGrid, '/map', lambda m: setattr(self, 'map', m),
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        self.cmd_pub = self.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.nav = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.goal_handle = None

    def pose(self, timeout=5.0):
        end = time.time() + timeout
        while time.time() < end:
            if self.tf.can_transform('map', 'base_footprint', Time()):
                t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
                return t.translation.x, t.translation.y, yaw_of(t.rotation)
            time.sleep(0.1)
        raise RuntimeError('no map -> base_footprint TF (is AMCL localized?)')

    def wait_map(self, timeout=8.0):
        end = time.time() + timeout
        while self.map is None and time.time() < end:
            time.sleep(0.1)
        return self.map

    def free(self, mx, my):
        m = self.map
        if m is None:
            return None
        info, r = m.info, int(FREE_RADIUS / m.info.resolution)
        i0 = int((mx - info.origin.position.x) / info.resolution)
        j0 = int((my - info.origin.position.y) / info.resolution)
        worst = 0
        for j in range(j0 - r, j0 + r + 1):
            for i in range(i0 - r, i0 + r + 1):
                if (i - i0) ** 2 + (j - j0) ** 2 > r * r:
                    continue
                if not (0 <= i < info.width and 0 <= j < info.height):
                    return False
                worst = max(worst, m.data[j * info.width + i])
        return worst < 50

    def stop(self):
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        for _ in range(STOP_REPEAT):
            msg.header.stamp = self.node.get_clock().now().to_msg()
            self.cmd_pub.publish(msg)
            time.sleep(0.05)

    def cancel(self):
        if self.goal_handle is not None:
            try:
                f = self.goal_handle.cancel_goal_async()
                end = time.time() + 3
                while not f.done() and time.time() < end:
                    time.sleep(0.05)
            except Exception:
                pass
            self.goal_handle = None

    def go(self, mx, my, myaw, timeout):
        """Send one NavigateToPose goal and wait. Returns (status_text, seconds)."""
        if not self.nav.wait_for_server(timeout_sec=5):
            return 'no navigate_to_pose server', 0.0
        g = NavigateToPose.Goal()
        g.pose = PoseStamped()
        g.pose.header.frame_id = 'map'
        g.pose.header.stamp = self.node.get_clock().now().to_msg()
        g.pose.pose.position.x, g.pose.pose.position.y = mx, my
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(myaw / 2), math.cos(myaw / 2)
        t0 = time.time()
        f = self.nav.send_goal_async(g)
        while not f.done():
            if time.time() - t0 > 10:
                return 'goal not accepted (timeout)', time.time() - t0
            time.sleep(0.05)
        self.goal_handle = f.result()
        if not self.goal_handle.accepted:
            self.goal_handle = None
            return 'goal rejected', time.time() - t0
        rf = self.goal_handle.get_result_async()
        while not rf.done():
            if time.time() - t0 > timeout:
                self.cancel()
                return 'timeout', time.time() - t0
            time.sleep(0.05)
        self.goal_handle = None
        status = rf.result().status   # 4 = SUCCEEDED, 5 = CANCELED, 6 = ABORTED
        return {4: 'succeeded', 5: 'canceled', 6: 'aborted'}.get(status, f'status {status}'), time.time() - t0


def load_frame():
    if not os.path.exists(FRAME_FILE):
        sys.exit(f'no {FRAME_FILE}: run "zone_runner.py calibrate" first')
    d = json.load(open(FRAME_FILE))
    return Frame(d['tx'], d['ty'], d['th']), d


def pick_zones(a, start_zone):
    if a.zones:
        return a.zones.split(',')
    avoid = set(a.avoid.split(',')) if a.avoid else set()
    pool = [f'C_Z{x}{y}' for x in range(1, 6) for y in range(1, 6) if f'C_Z{x}{y}' not in avoid]
    rng = random.Random(a.seed)
    zones, last = [], start_zone
    while len(zones) < a.n:        # like the RefBox: random, no zone twice in a row
        z = rng.choice(pool)
        if z != last:
            zones.append(z)
            last = z
    return zones


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['calibrate', 'check', 'run', 'home'])
    p.add_argument('--start-x', type=float, default=4.5)
    p.add_argument('--start-y', type=float, default=0.5)
    p.add_argument('--start-yaw', type=float, default=180.0, help='deg, field frame')
    p.add_argument('-n', type=int, default=12, help='number of zones (rulebook: 12)')
    p.add_argument('--seed', type=int, default=None)
    p.add_argument('--avoid', default='', help='zones not to pick, e.g. MPS zones C_Z33,C_Z42')
    p.add_argument('--zones', default='', help='explicit zone list instead of random')
    p.add_argument('--hold', type=float, default=5.0, help='seconds to stay in each zone')
    p.add_argument('--timeout', type=float, default=90.0, help='seconds per zone before giving up')
    p.add_argument('--check', action='store_true', help='home mode: print only, no motion')
    a = p.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    r = Runner()

    if a.mode == 'calibrate':
        mp = r.pose()
        fr = Frame.from_robot(mp, (a.start_x, a.start_y, math.radians(a.start_yaw)))
        d = {'tx': fr.tx, 'ty': fr.ty, 'th': fr.th, 'start': [a.start_x, a.start_y, a.start_yaw],
             'map_pose': list(mp), 'time': time.strftime('%Y-%m-%d %H:%M:%S')}
        json.dump(d, open(FRAME_FILE, 'w'), indent=1)
        print(f'robot map pose x {mp[0]:.2f} y {mp[1]:.2f} yaw {math.degrees(mp[2]):.1f} deg '
              f'= field ({a.start_x}, {a.start_y}, {a.start_yaw} deg)')
        print(f'field origin in map: ({fr.tx:.2f}, {fr.ty:.2f}), field +x at {math.degrees(fr.th):.1f} deg in map')
        r.wait_map()
        for name, (fx, fy) in [('(0,0)', (0, 0)), ('(5,0)', (5, 0)), ('(5,5)', (5, 5)), ('(0,5)', (0, 5))]:
            mx, my, _ = fr.to_map(fx, fy)
            print(f'  field corner {name:6s} -> map ({mx:6.2f}, {my:6.2f})')
        print('saved', FRAME_FILE)
        rclpy.shutdown()
        return

    if a.mode == 'home':
        h = json.load(open(HOME_FILE))
        mp = r.pose()
        r.wait_map()
        d = math.hypot(h['x'] - mp[0], h['y'] - mp[1])
        print(f'robot now map ({mp[0]:.2f}, {mp[1]:.2f}, {math.degrees(mp[2]):.0f} deg)')
        print(f'home      map ({h["x"]:.2f}, {h["y"]:.2f}, {math.degrees(h["yaw"]):.0f} deg), saved {h["time"]}: '
              f'{d:.2f} m away, home {"free" if r.free(h["x"], h["y"]) else "NOT free"} on the map')
        if not a.check:
            def on_sigint(*_):
                print('\ninterrupted: cancelling goal', flush=True)
                r.cancel()
                r.stop()
                os._exit(1)
            signal.signal(signal.SIGINT, on_sigint)
            st, dt = r.go(h['x'], h['y'], h['yaw'], a.timeout)
            r.stop()
            mp = r.pose()
            print(f'{st} in {dt:.1f} s, now {100 * math.hypot(h["x"] - mp[0], h["y"] - mp[1]):.0f} cm, '
                  f'{math.degrees(abs(math.remainder(h["yaw"] - mp[2], 2 * math.pi))):.0f} deg from home')
        rclpy.shutdown()
        return

    fr, fd = load_frame()
    start_zone = zone_of(fd['start'][0], fd['start'][1])
    zones = pick_zones(a, start_zone)
    r.wait_map()
    mp = r.pose()
    fx, fy, fyaw = fr.to_field(*mp)
    print(f'robot now: field ({fx:.2f}, {fy:.2f}, {math.degrees(fyaw):.0f} deg) zone {zone_of(fx, fy)}')
    print(f'frame calibrated {fd["time"]} at field start {fd["start"]}')
    ok = True
    for k, z in enumerate(zones, 1):
        cx, cy = zone_centre(z)
        mx, my, _ = fr.to_map(cx, cy)
        fr_ok = r.free(mx, my)
        ok &= bool(fr_ok)
        print(f'  {k:2d}. {z} field ({cx:.1f}, {cy:.1f}) -> map ({mx:6.2f}, {my:6.2f})  '
              f'{"free" if fr_ok else "BLOCKED/unknown on map" if fr_ok is False else "no map"}')
    if a.mode == 'check':
        print('CHECK', 'PASS' if ok else 'WARN: some zone centres are not free on the map (MPS or wall?)')
        rclpy.shutdown()
        return

    # ---- run (moves the robot) ----
    stopping = {'flag': False}

    def on_sigint(*_):
        if stopping['flag']:
            return
        stopping['flag'] = True
        print('\ninterrupted: cancelling goal, zero /cmd_vel', flush=True)

    signal.signal(signal.SIGINT, on_sigint)
    log = {'zones': zones, 'frame': fd, 'legs': [], 'start_time': time.strftime('%Y-%m-%d %H:%M:%S')}
    t_run = time.time()
    try:
        for k, z in enumerate(zones, 1):
            if stopping['flag']:
                break
            cx, cy = zone_centre(z)
            heading = r.pose()[2]                   # omni: keep the current heading, no turn at the goal
            mx, my, _ = fr.to_map(cx, cy)
            print(f'[{k}/{len(zones)}] -> {z} map ({mx:.2f}, {my:.2f})', flush=True)
            leg_t0 = time.time()
            res = {'st': None}

            def run_goal():
                res['st'], res['dt'] = r.go(mx, my, heading, a.timeout)
            th = threading.Thread(target=run_goal, daemon=True)
            th.start()
            while th.is_alive():
                if stopping['flag']:
                    r.cancel()
                    break
                time.sleep(0.1)
            th.join(timeout=5)
            st, drive_t = res['st'] or 'interrupted', time.time() - leg_t0
            # hold in the zone and check it stays inside
            samples, inside = [], True
            if st == 'succeeded':
                h0 = time.time()
                while time.time() - h0 < a.hold and not stopping['flag']:
                    px, py, _ = fr.to_field(*r.pose())
                    samples.append((px, py))
                    inside &= zone_of(px, py) == z
                    time.sleep(0.2)
            px, py, pyaw = fr.to_field(*r.pose())
            err = math.hypot(px - cx, py - cy)
            leg = {'zone': z, 'status': st, 'drive_s': round(drive_t, 1), 'final_field': [px, py, pyaw],
                   'err_m': round(err, 3), 'stayed_in_zone': bool(inside and samples), 'hold_samples': len(samples)}
            log['legs'].append(leg)
            print(f'      {st} in {drive_t:.1f} s, stop {err * 100:.0f} cm from centre, '
                  f'{"stayed in zone" if leg["stayed_in_zone"] else "NOT counted"} ({len(samples) * 0.2:.0f} s hold)', flush=True)
            if st not in ('succeeded',):
                print('      stopping the run (goal did not succeed)')
                break
    finally:
        r.cancel()
        r.stop()
        log['total_s'] = round(time.time() - t_run, 1)
        out = os.path.expanduser(time.strftime('~/odom_tools/zone_run_%Y%m%d_%H%M%S.json'))
        json.dump(log, open(out, 'w'), indent=1)
        good = [l for l in log['legs'] if l['stayed_in_zone']]
        print(f'\nzones counted {len(good)}/{len(zones)}, total {log["total_s"]:.0f} s')
        if good:
            print(f'mean drive {sum(l["drive_s"] for l in good) / len(good):.1f} s/zone, '
                  f'mean stop error {100 * sum(l["err_m"] for l in good) / len(good):.0f} cm, '
                  f'max {100 * max(l["err_m"] for l in good):.0f} cm')
        print('saved', out)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
