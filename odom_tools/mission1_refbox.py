#!/usr/bin/env python3
"""Navigation challenge (mission 1) driven by the RefBox.

Needs refbox_relay.sh running on the Mac: it streams the robot's field pose to the RefBox (beacons) and keeps
~/odom_tools/refbox_state.json up to date (phase, route, remaining zones). The RefBox counts a zone when the
streamed pose stays inside a REMAINING zone for its visit time (any order), then removes it from 'remaining'.

Loop: nearest reachable remaining zone -> drive there (facing the travel direction) -> hold still until the
RefBox drops that zone from 'remaining' (max --hold-max s) -> next. A zone that fails twice is skipped.
Stops when nothing is remaining, the phase leaves PRODUCTION, or Ctrl-C; then returns home.

  mission1_refbox.py check     no motion: preflight + RefBox state + reachability of the remaining zones
  mission1_refbox.py run       MOVES THE ROBOT (waits for PRODUCTION/RUNNING first, up to --wait s)
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                                                   # noqa: E402
from rclpy.signals import SignalHandlerOptions                 # noqa: E402
from zone_runner import Runner, load_frame, zone_centre, zone_of   # noqa: E402
from rth import plan, ensure_localized, self_check_ok, go_home_first, drive_home, clear_costmaps   # noqa: E402
from omni_escape import go_with_escape                         # noqa: E402

TOOLS = os.path.dirname(os.path.abspath(__file__))
BOX_HALF = 0.10     # MPS box half size (m); RefBox machines are put into the costmap as 0.2 m squares


def start_box_publisher(r, fr):
    """Publish the RefBox machine zones (PRODUCTION ground truth in refbox_state.json) as /mps/obstacles,
    the PointCloud2 source both Nav2 costmaps already read: the 0.30 m boxes are below the lidar plane."""
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py import point_cloud2
    from std_msgs.msg import Header
    pub = r.node.create_publisher(PointCloud2, '/mps/obstacles', 5)
    seen = {'zones': None}

    def loop():
        while rclpy.ok():
            ms = read_state().get('machines', [])
            pts = []
            for m in ms:
                cx, cy = zone_centre(m['zone'])
                for i in range(5):
                    for j in range(5):
                        mx, my = fr.to_map(cx - BOX_HALF + i * BOX_HALF / 2, cy - BOX_HALF + j * BOX_HALF / 2)[:2]
                        pts.append((mx, my, 0.15))
            zones = sorted(m['zone'] for m in ms)
            if zones != seen['zones']:
                print(f'RefBox machines in the costmap: {", ".join(zones) or "none"}', flush=True)
                seen['zones'] = zones
            h = Header()
            h.frame_id = 'map'
            h.stamp = r.node.get_clock().now().to_msg()
            pub.publish(point_cloud2.create_cloud_xyz32(h, pts))
            time.sleep(0.5)
    threading.Thread(target=loop, daemon=True).start()
STATE = os.path.expanduser('~/odom_tools/refbox_state.json')
EDGE = 0.70          # keep targets this far from the nominal field edge (m); still >= 0.3 m inside an edge zone
INSIDE = 0.15        # alternative targets stay this far inside the zone border


def read_state():
    try:
        return json.load(open(STATE))
    except Exception:
        return {}


def targets_for(zone):
    """Field points inside `zone`, best first: centre pulled away from the field edge, then alternatives."""
    cx, cy = zone_centre(zone)
    zx0, zy0 = cx - 0.5, cy - 0.5
    clamp = lambda v, lo, hi: max(lo, min(hi, v))
    first = (clamp(cx, max(EDGE, zx0 + INSIDE), min(5 - EDGE, zx0 + 1 - INSIDE)),
             clamp(cy, max(EDGE, zy0 + INSIDE), min(5 - EDGE, zy0 + 1 - INSIDE)))
    alts = [(zx0 + ox, zy0 + oy) for ox in (0.3, 0.5, 0.7) for oy in (0.3, 0.5, 0.7)]
    alts.sort(key=lambda q: math.hypot(q[0] - 2.5, q[1] - 2.5))     # prefer the side facing the field centre
    return [first] + [q for q in alts if q != first]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['check', 'run'])
    p.add_argument('--hold-max', type=float, default=10.0, help='max wait for the RefBox to confirm a zone, s')
    p.add_argument('--timeout', type=float, default=90.0, help='per Nav2 goal, s')
    p.add_argument('--wait', type=float, default=900.0, help='max wait for PRODUCTION/RUNNING, s')
    p.add_argument('--min-match', type=float, default=60)
    p.add_argument('--no-home', action='store_true')
    a = p.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    r = Runner()
    fr, _ = load_frame()
    if not ensure_localized(a.min_match, r.pose()):
        print('ABORT: not localized'); rclpy.shutdown(); return
    if not self_check_ok(r):
        print('ABORT: self-check'); rclpy.shutdown(); return

    def to_map(fx, fy):
        mx, my, _ = fr.to_map(fx, fy)
        return mx, my

    def reachable_target(zone, yaw):
        for fx, fy in targets_for(zone):
            mx, my = to_map(fx, fy)
            if plan(r, mx, my, yaw):
                return fx, fy, mx, my
        return None

    st = read_state()
    age = time.time() - st['updated'] if st.get('updated') else None
    print(f'RefBox state: phase {st.get("phase")}, game {st.get("game_state")}, team {st.get("team")}, '
          f'{len(st.get("remaining", []))}/{len(st.get("route", []))} zones remaining'
          f'{f", updated {age:.0f} s ago" if age is not None else " (no state file: is refbox_relay.sh running?)"}', flush=True)

    if a.mode == 'check':
        ok_all = bool(st.get('remaining'))
        yaw = r.pose()[2]
        for z in st.get('remaining', []):
            t = reachable_target(z, yaw)
            ok_all &= t is not None
            print(f'  {z}: ' + (f'target field ({t[0]:.2f}, {t[1]:.2f}) reachable' if t else 'NOT reachable'), flush=True)
        print('CHECK', 'PASS' if ok_all and age is not None and age < 5 else 'FAIL', '(no motion)')
        rclpy.shutdown(); return

    if not go_home_first(r):
        print('ABORT: could not get home before the mission'); rclpy.shutdown(); return
    clear_costmaps()
    start_box_publisher(r, fr)
    print('waiting for PRODUCTION / RUNNING ...', flush=True)
    t_w = time.time()
    while time.time() - t_w < a.wait:
        st = read_state()
        live = st.get('link', {}).get('connected') and time.time() - st.get('updated', 0) < 10
        if live and st.get('phase') == 'PRODUCTION' and st.get('game_state') == 'RUNNING' and st.get('remaining'):
            break
        if int(time.time() - t_w) % 15 == 0:      # status every ~15 s
            print(f'  RefBox: {st.get("phase")} / {st.get("game_state")}' if live else
                  '  RefBox link NOT live (start the link / check the broker IP): not starting on old data', flush=True)
            time.sleep(1.0)
        time.sleep(0.5)
    else:
        print('ABORT: no PRODUCTION/RUNNING with a route'); rclpy.shutdown(); return

    stop = {'flag': False}

    def on_sigint(*_):
        if not stop['flag']:
            stop['flag'] = True
            r.abort = True
            print('\ninterrupted: cancelling goal, zero /cmd_vel', flush=True)
            r.cancel(); r.stop()
    signal.signal(signal.SIGINT, on_sigint)

    t0 = time.time()
    tries, legs = {}, []
    print(f'route: {" ".join(st["route"])}', flush=True)
    try:
        mx, my = to_map(2.5, 1.5)                     # rule: pass through the red zone C_Z32 first
        x, y, _ = r.pose()
        print(f'[{time.time() - t0:5.0f}s] -> C_Z32 (red zone, required first)', flush=True)
        res, dt = go_with_escape(r, mx, my, math.atan2(my - y, mx - x), a.timeout)
        print(f'        {res} in {dt:.0f} s', flush=True)
        legs.append({'zone': 'C_Z32 (red, pass)', 'status': res, 'drive_s': round(dt, 1)})
        while not stop['flag']:
            st = read_state()
            if st.get('phase') != 'PRODUCTION' or st.get('game_state') != 'RUNNING':
                print(f'phase {st.get("phase")} / {st.get("game_state")}: stopping', flush=True); break
            rem = [z for z in st.get('remaining', []) if tries.get(z, 0) < 2]
            if not rem:
                break
            x, y, yaw = r.pose()
            fx0, fy0, _ = fr.to_field(x, y)
            pick = None
            for z in sorted(rem, key=lambda z: math.hypot(zone_centre(z)[0] - fx0, zone_centre(z)[1] - fy0)):
                t = reachable_target(z, yaw)
                if t:
                    pick = (z, t)
                    break
                tries[z] = tries.get(z, 0) + 1
                print(f'  {z}: not reachable now (try {tries[z]})', flush=True)
            if pick is None:
                time.sleep(1.0); continue
            z, (tx, ty, mx, my) = pick
            tries[z] = tries.get(z, 0) + 1
            heading = math.atan2(my - y, mx - x)
            print(f'[{time.time() - t0:5.0f}s] -> {z} field ({tx:.2f}, {ty:.2f})', flush=True)
            done_early = threading.Event()               # the RefBox may confirm the zone before the goal ends

            def watch(zone=z, ev=done_early):
                while not ev.is_set():
                    if zone not in read_state().get('remaining', [zone]):
                        ev.set()
                        r.cancel()
                        return
                    time.sleep(0.2)
            threading.Thread(target=watch, daemon=True).start()
            res, dt = go_with_escape(r, mx, my, heading, a.timeout)
            if done_early.is_set():
                r.stop()
                res = 'confirmed en route'
            done_early.set()                               # stop the watcher
            confirmed, h0 = res == 'confirmed en route', time.time()
            if res == 'succeeded':
                r.stop()
                while time.time() - h0 < a.hold_max and not stop['flag']:
                    if z not in read_state().get('remaining', [z]):
                        confirmed = True
                        break
                    time.sleep(0.2)
            px, py, _ = r.pose()
            pfx, pfy, _ = fr.to_field(px, py)
            legs.append({'zone': z, 'status': res, 'drive_s': round(dt, 1), 'hold_s': round(time.time() - h0, 1),
                         'confirmed': confirmed, 'field': [round(pfx, 2), round(pfy, 2)], 'in_zone': zone_of(pfx, pfy)})
            n_left = len(read_state().get('remaining', []))
            print(f'        {res} in {dt:.0f} s, robot in {zone_of(pfx, pfy)}; '
                  f'{"CONFIRMED by RefBox" if confirmed else "NOT confirmed"} after {time.time() - h0:.1f} s; '
                  f'{n_left} remaining', flush=True)
        st = read_state()
        print(f'\nRefBox: {len(st.get("route", [])) - len(st.get("remaining", []))}/{len(st.get("route", []))} zones reached '
              f'in {time.time() - t0:.0f} s; remaining {st.get("remaining")}', flush=True)
        if not stop['flag'] and not a.no_home:
            home = json.load(open(os.path.join(TOOLS, 'home_pose.json')))
            print('returning home...', flush=True)
            res, dt = drive_home(r, home['x'], home['y'], home['yaw'], a.timeout)
            print(f'  home: {res} in {dt:.0f} s', flush=True)
    finally:
        r.cancel(); r.stop()
        out = os.path.expanduser(time.strftime('~/odom_tools/mission1_refbox_%Y%m%d_%H%M%S.json'))
        json.dump({'route': st.get('route'), 'remaining_end': st.get('remaining'), 'legs': legs,
                   'total_s': round(time.time() - t0, 1)}, open(out, 'w'), indent=1)
        print('saved', out)
        rclpy.shutdown()


if __name__ == '__main__':
    main()
