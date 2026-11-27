#!/usr/bin/env python3
"""Challenge 2 (exploration), mock-report version.

Starts mps_detector.py in the background, drives through C_Z32 (rule), then visits viewpoints chosen to
see every possible box zone/rotation (coverage model: tag within 2 m and 50 deg). Every travel goal faces the direction of travel so the front camera sees a box
before the robot reaches it (the lidar cannot see the 0.30 m boxes; confirmed boxes go into the
Nav2 costmaps through /mps/obstacles). At each viewpoint the robot turns in 45 deg steps and pauses.
A machine that is seen but not confirmed gets an approach 1.0 m in front of the seen tag.
Stops when both machines are confirmed or at the time budget, writes the report, returns home.

  explore_mps.py check        no motion: preflight, viewpoints, reachability, camera alive
  explore_mps.py run          MOVES THE ROBOT. Ctrl-C cancels, stops the wheels and the detector.
Options: --budget 510 (s, of the 600 s challenge), --machines BS,CS1, --min-match 60
Report: ~/odom_tools/explore_report_<time>.json (+ log next to it when started with a log file).
"""
import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                                                   # noqa: E402
from rclpy.signals import SignalHandlerOptions                 # noqa: E402
from std_msgs.msg import String                                # noqa: E402
from zone_runner import Runner, load_frame, zone_of            # noqa: E402
from rth import ensure_localized, self_check_ok, plan, go_home_first, drive_home, clear_costmaps   # noqa: E402
from omni_escape import go_with_escape                         # noqa: E402
from mission1_mock import get_costmap                          # noqa: E402

TOOLS = os.path.dirname(os.path.abspath(__file__))
REFBOX_STATE = os.path.expanduser('~/odom_tools/refbox_state.json')
REFBOX_OUTBOX = os.path.expanduser('~/odom_tools/refbox_outbox')
RED_ZONE = (2.5, 1.5)            # C_Z32 centre, field frame
SPIN_STEPS = 8
BOX_CLEAR = 0.7    # skip viewpoints this close (m) to a seen box
SPIN_PAUSE = 1.5
APPROACH = (1.0, 1.2, 0.8)       # distances in front of the seen tag to try
VIEW_CLEAR = 0.5                 # viewpoint: costmap free within this radius


class Estimates:
    def __init__(self, node):
        self.data, self.t = {}, 0.0
        self.lock = threading.Lock()
        node.create_subscription(String, '/mps/estimates', self._cb, 10)

    def _cb(self, m):
        with self.lock:
            self.data, self.t = json.loads(m.data), time.time()

    def get(self):
        with self.lock:
            return dict(self.data), self.t


def costmap_free(m, x, y, radius):
    w, h, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    i0, j0, r = int((x - ox) / res), int((y - oy) / res), int(radius / res)
    for j in range(j0 - r, j0 + r + 1, 2):
        for i in range(i0 - r, i0 + r + 1, 2):
            if (i - i0) ** 2 + (j - j0) ** 2 > r * r:
                continue
            if not (0 <= i < w and 0 <= j < h):
                return False
            v = m.data[j * w + i]
            if v < 0 or v >= 60:
                return False
    return True


VIEW_RANGE = 2.0                 # coverage model: tag readable up to this distance (m) ...
VIEW_ANGLE = 50.0                #   ... and up to this angle off the tag normal (deg)
START_CELLS = {(3, 1), (4, 1), (5, 1)}


def tag_seen_from(v, zone, rot):
    """Coverage model: box centred in `zone`, input side facing `rot` deg (field), tags on two opposite
    faces. True if either tag is within VIEW_RANGE of viewpoint v and faces it within VIEW_ANGLE."""
    cx, cy = zone[0] - 0.5, zone[1] - 0.5
    if (math.ceil(v[0]), math.ceil(v[1])) == zone:
        return False                          # the robot cannot stand on the box
    for n in (rot, rot + 180):
        nx, ny = math.cos(math.radians(n)), math.sin(math.radians(n))
        tx, ty = cx + 0.1 * nx, cy + 0.1 * ny
        dx, dy = v[0] - tx, v[1] - ty
        d = math.hypot(dx, dy)
        if d < 0.5 or d > VIEW_RANGE:
            continue
        if math.degrees(math.acos(max(-1.0, min(1.0, (dx * nx + dy * ny) / d)))) <= VIEW_ANGLE:
            return True
    return False


def viewpoints(fr, m, start_xy, n):
    """Coverage-based: every (box zone, 45 deg rotation) case the rules allow, greedy set cover over
    open 0.5 m grid spots (start_xy = C_Z32 counts as already visited), then nearest-neighbour order.
    Returns (ordered views, number of cases left uncovered, total cases)."""
    cases = {(z, r) for z in ((x, y) for x in range(1, 6) for y in range(1, 6))
             if z not in START_CELLS and z != (3, 2) for r in range(0, 360, 45)}
    total = len(cases)
    cases = {c for c in cases if not tag_seen_from(start_xy, *c)}
    cands = []
    for i in range(2, 9):
        for j in range(2, 9):
            fx, fy = i / 2, j / 2
            if fy < 1 and fx > 2:                 # START row
                continue
            mx, my, _ = fr.to_map(fx, fy)
            if costmap_free(m, mx, my, VIEW_CLEAR):
                cands.append((fx, fy))
    chosen = []
    while cases and len(chosen) < n:
        best = max(cands, key=lambda v: sum(tag_seen_from(v, *c) for c in cases))
        got = {c for c in cases if tag_seen_from(best, *c)}
        if not got:
            break
        chosen.append(best)
        cases -= got
    order, cur, rest = [], start_xy, chosen[:]
    while rest:
        nxt = min(rest, key=lambda c: math.hypot(c[0] - cur[0], c[1] - cur[1]))
        order.append(nxt)
        rest.remove(nxt)
        cur = nxt
    return order, len(cases), total


def report_from(est, machines):
    rep = {}
    for mname in machines:
        e = est.get(mname)
        if not e or 'zone' not in e:
            rep[mname] = {'found': False}
            continue
        rep[mname] = {'found': True, 'confirmed': e['confirmed'], 'type': f'C-{mname}', 'zone': e['zone'],
                      'rotation_deg': e['rotation_deg'], 'field': e['field'], 'map': e['map'],
                      'sightings': e['n'], 'spread_m': e['spread_m'], 'sides_seen': e['sides']}
    return rep


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['check', 'run'])
    p.add_argument('--budget', type=float, default=510.0)
    p.add_argument('--machines', default='BS,CS1')
    p.add_argument('--views', type=int, default=10, help='max viewpoints (coverage stops earlier)')
    p.add_argument('--min-match', type=float, default=60)
    p.add_argument('--timeout', type=float, default=60.0, help='per Nav2 goal, s')
    p.add_argument('--refbox', action='store_true',
                   help='wait for RefBox PRODUCTION/RUNNING before leaving START; send the report via refbox_link.py')
    a = p.parse_args()
    machines = a.machines.split(',')

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    r = Runner()
    est = Estimates(r.node)
    fr, fd = load_frame()
    print(f'field frame: {fd.get("method", "")[:60]}...', flush=True)
    if not ensure_localized(a.min_match, r.pose()):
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
    if a.mode == 'run':
        clear_costmaps()
    log_dir = os.path.expanduser('~/odom_tools')
    det_log = open(os.path.join(log_dir, time.strftime('mps_detector_%Y%m%d_%H%M%S.log')), 'w')
    det = subprocess.Popen(['python3', '-u', os.path.join(TOOLS, 'mps_detector.py')], stdout=det_log,
                           stderr=subprocess.STDOUT, start_new_session=True)

    def stop_detector():
        if det.poll() is None:
            os.killpg(det.pid, signal.SIGINT)
            try:
                det.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(det.pid, signal.SIGKILL)

    t_wait = time.time()
    while time.time() - t_wait < 15 and est.get()[1] == 0:
        time.sleep(0.2)
    if est.get()[1] == 0:
        print('ABORT: mps_detector is not publishing /mps/estimates (camera?)')
        stop_detector()
        rclpy.shutdown()
        return
    print('detector running', flush=True)

    m = get_costmap(r)
    rx, ry, ryaw = r.pose()
    sfx, sfy, _ = fr.to_field(rx, ry, ryaw)
    views, n_blind, n_cases = viewpoints(fr, m, RED_ZONE, a.views)
    print(f'robot at field ({sfx:.2f}, {sfy:.2f}) zone {zone_of(sfx, sfy)}; {len(views)} viewpoints after C_Z32 '
          f'(coverage model {VIEW_RANGE} m / {VIEW_ANGLE:.0f} deg: {n_cases - n_blind}/{n_cases} box cases visible):', flush=True)
    ok_all = True
    for k, (vx, vy) in enumerate(views, 1):
        mx, my, _ = fr.to_map(vx, vy)
        reach = bool(plan(r, mx, my, ryaw)) if a.mode == 'check' else True
        ok_all &= reach
        print(f'  {k}. {zone_of(vx, vy)} field ({vx:.1f}, {vy:.1f}){"" if a.mode == "run" else "  reachable " + ("yes" if reach else "NO")}', flush=True)
    if a.mode == 'check':
        rz = fr.to_map(*RED_ZONE)
        red_ok = bool(plan(r, rz[0], rz[1], ryaw))
        print(f'C_Z32 reachable: {"yes" if red_ok else "NO"}')
        e, _ = est.get()
        seen = ', '.join(f'{k} in {v.get("zone", "?")}' for k, v in e.items())
        print(f'detector sees now: {seen or "nothing"}')
        print('CHECK', 'PASS' if ok_all and red_ok and views else 'FAIL', '(no motion)')
        stop_detector()
        rclpy.shutdown()
        return

    # ---------------- run ----------------
    stop = {'flag': False}

    def on_sigint(*_):
        if not stop['flag']:
            stop['flag'] = True
            r.abort = True
            print('\ninterrupted: cancelling goal, zero /cmd_vel', flush=True)
            r.cancel()
            r.stop()
    signal.signal(signal.SIGINT, on_sigint)
    if a.refbox:
        print('waiting for RefBox PRODUCTION / RUNNING ...', flush=True)
        t_w = time.time()
        while not stop['flag'] and time.time() - t_w < 900:
            try:
                rs = json.load(open(REFBOX_STATE))
            except Exception:
                rs = {}
            live = rs.get('link', {}).get('connected') and time.time() - rs.get('updated', 0) < 10
            if live and rs.get('phase') == 'PRODUCTION' and rs.get('game_state') == 'RUNNING':
                break
            if int(time.time() - t_w) % 15 == 0:
                print(f'  RefBox: {rs.get("phase")} / {rs.get("game_state")}' if live else
                      '  RefBox link NOT live (start the link / check the broker IP): not starting on old data', flush=True)
                time.sleep(1.0)
            time.sleep(0.5)
        else:
            print('ABORT: no PRODUCTION/RUNNING from the RefBox (is refbox_link.py running?)')
            stop_detector()
            rclpy.shutdown()
            return
        print('PRODUCTION: go', flush=True)
    t0 = time.time()
    events = []

    def left():
        return a.budget - (time.time() - t0)

    def all_confirmed():
        e, _ = est.get()
        return all(e.get(mn, {}).get('confirmed') for mn in machines)

    def go_facing(fx, fy, label, yaw_map=None):
        if stop['flag'] or left() <= 0:
            return 'skipped'
        mx, my, _ = fr.to_map(fx, fy)
        cx, cy, _ = r.pose()
        heading = yaw_map if yaw_map is not None else math.atan2(my - cy, mx - cx)
        st, dt = go_with_escape(r, mx, my, heading, min(a.timeout, max(left(), 5)))
        events.append({'t': round(time.time() - t0, 1), 'goal': label, 'status': st, 'drive_s': round(dt, 1)})
        print(f'  [{time.time() - t0:5.0f}s] {label}: {st} in {dt:.0f} s', flush=True)
        return st

    def spin_here(label):
        x, y, yaw = r.pose()
        for k in range(1, SPIN_STEPS + 1):
            if stop['flag'] or left() <= 0 or all_confirmed():
                return
            r.go(x, y, yaw + k * 2 * math.pi / SPIN_STEPS, 20)
            time.sleep(SPIN_PAUSE)
        print(f'  [{time.time() - t0:5.0f}s] {label}: looked around', flush=True)

    def approach_unconfirmed():
        e, _ = est.get()
        for mn in machines:
            v = e.get(mn)
            if not v or v.get('confirmed') or 'map' not in v or stop['flag'] or left() <= 0:
                continue
            bx, by, iyaw = v['map'][0], v['map'][1], math.radians(v['map'][2])
            side_yaw = iyaw if 'input' in v['sides'] else iyaw + math.pi
            for d in APPROACH:
                ax, ay = bx + d * math.cos(side_yaw), by + d * math.sin(side_yaw)
                if plan(r, ax, ay, side_yaw + math.pi):
                    fx, fy, _ = fr.to_field(ax, ay)
                    go_facing(fx, fy, f'approach {mn} ({d:.1f} m from tag)', side_yaw + math.pi)
                    time.sleep(3.0)
                    break

    try:
        print('-> C_Z32 (rule: pass the red zone first)', flush=True)
        go_facing(*RED_ZONE, 'C_Z32')
        spin_here('C_Z32')
        approach_unconfirmed()
        for k, (vx, vy) in enumerate(views, 1):
            if stop['flag'] or left() <= 0 or all_confirmed():
                break
            if (vx, vy) == RED_ZONE:
                continue
            e, _ = est.get()                 # the lidar cannot see boxes: never drive onto a seen one
            mvx, mvy, _ = fr.to_map(vx, vy)
            near = [mn for mn, v in e.items() if 'map' in v and math.hypot(v['map'][0] - mvx, v['map'][1] - mvy) < BOX_CLEAR]
            if near:
                print(f'  view {k} {zone_of(vx, vy)}: skipped, {"/".join(near)} is within {BOX_CLEAR} m', flush=True)
                continue
            go_facing(vx, vy, f'view {k} {zone_of(vx, vy)}')
            spin_here(f'view {k}')
            approach_unconfirmed()
        e, _ = est.get()
        rep = report_from(e, machines)
        t_explore = time.time() - t0
        print(f'\n===== REPORT ({t_explore:.0f} s of exploring{", budget reached" if left() <= 0 else ""}) =====')
        for mn, v in rep.items():
            if v['found']:
                print(f'  {v["type"]}: zone {v["zone"]}, rotation {v["rotation_deg"]} deg, field ({v["field"][0]:.2f}, {v["field"][1]:.2f}), '
                      f'{v["sightings"]} sightings, sides {"/".join(v["sides_seen"])}{"" if v["confirmed"] else "  (NOT confirmed)"}')
            else:
                print(f'  C-{mn}: not found')
        if a.refbox and not stop['flag']:
            sends = [{'machine': v['type'], 'x': v['field'][0], 'y': v['field'][1], 'yaw': v['rotation_deg']}
                     for v in rep.values() if v['found']]
            os.makedirs(REFBOX_OUTBOX, exist_ok=True)
            fn_o = os.path.join(REFBOX_OUTBOX, time.strftime('report_%Y%m%d_%H%M%S.json'))
            json.dump(sends, open(fn_o + '.tmp', 'w'))
            os.replace(fn_o + '.tmp', fn_o)
            print(f'report handed to refbox_link: {len(sends)} machine(s)', flush=True)
        out = {'report': rep, 'explore_s': round(t_explore, 1), 'events': events,
               'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'assumption': 'rotation = direction the input side faces'}
        if not stop['flag']:
            h = json.load(open(os.path.join(TOOLS, 'home_pose.json')))
            print('returning home...', flush=True)
            st, dt = drive_home(r, h['x'], h['y'], h['yaw'], 120)
            out['home'] = {'status': st, 'drive_s': round(dt, 1)}
            print(f'  home: {st} in {dt:.0f} s')
    finally:
        r.cancel()
        r.stop()
        stop_detector()
        try:
            fn = os.path.join(log_dir, time.strftime('explore_report_%Y%m%d_%H%M%S.json'))
            json.dump(out, open(fn, 'w'), indent=1)
            print('saved', fn)
        except NameError:
            pass
        rclpy.shutdown()


if __name__ == '__main__':
    main()
