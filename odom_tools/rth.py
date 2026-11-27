#!/usr/bin/env python3
"""Return to home (RTH) with Nav2. Needs bringup + Nav2 on ilc_field_20261022.

  rth.py record        no motion: save the current pose as home (refuses if localization is poor)
  rth.py check         no motion: verify localization, plan the path home, report length / fallback
  rth.py go            MOVES THE ROBOT: same checks, then drive home. Ctrl-C cancels and stops.
Options: --avoid x,y [x,y ...]  map points the lidar cannot see (MPS boxes); refuse if the path passes
         closer than 0.55 m.   --min-match 65   localization threshold (% scan points on map walls).

Localization: scores the live scan against the map. Below --min-match it runs the global scan
search (global_match.py) and only accepts a clear winner (>= 75 % and 5 points ahead of the 2nd).
Two-stage approach (2026-11-15): home sits in a narrow pocket (START), too tight for Nav2 and for turning.
  1. Nav2 drives to a STAGING point 0.7-1.3 m from home in open space, already turned to the home heading
     (picked from the global costmap: open enough to turn, straight line to home with no obstacle cell);
  2. a direct straight-line move (no turning, omni) at <= 0.10 m/s into home, stopping if a lidar point
     would enter the footprint within 10 cm in the travel direction.
If no staging point is found it falls back to the old way (Nav2 straight to home / nearest reachable spot).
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
from collections import deque

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy                                                   # noqa: E402
from rclpy.action import ActionClient                         # noqa: E402
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy   # noqa: E402
from rclpy.signals import SignalHandlerOptions                 # noqa: E402
from nav_msgs.msg import OccupancyGrid                         # noqa: E402
from nav2_msgs.action import ComputePathToPose                 # noqa: E402
from zone_runner import Runner                                 # noqa: E402  (pose, go, cancel, stop)
from omni_escape import HALF, ScanSource, inside, self_check, go_with_escape  # noqa: E402
from geometry_msgs.msg import TwistStamped                     # noqa: E402

TOOLS = os.path.dirname(os.path.abspath(__file__))
HOME_FILE = os.path.join(TOOLS, 'home_pose.json')
LETHAL = 99            # OccupancyGrid costmap value for inscribed / lethal
BOX_CLEAR = 0.55
STAGE_DISTS = (0.7, 0.9, 1.1, 1.3)   # staging point distance from home, m
STAGE_MAX_COST = 50                  # costmap cost allowed at the staging point (room to turn)
FINAL_SPEED = 0.10                   # final straight move, m/s
FINAL_MIN_SPEED = 0.04               # below this the wheels stall (motor PID undershoot)
FINAL_TOL = 0.05                     # m
FINAL_LOOK = 0.10                    # lidar guard: body swept this far ahead in the travel direction


def run(cmd, timeout):
    return subprocess.run(cmd, capture_output=True, text=True, timeout=timeout).stdout


def match_score():
    out = run(['python3', os.path.join(TOOLS, 'scan_match_check.py')], 40)
    for line in out.splitlines():
        if 'scan points' in line:
            return float(line.rsplit('=', 1)[1].strip().rstrip('%'))
    return 0.0


def ensure_localized(min_match, current=None):
    s = match_score()
    print(f'localization: {s:.0f}% of scan points on map walls', flush=True)
    if s >= min_match:
        return True
    print('  below threshold: running the global scan search (~35 s, no motion)...', flush=True)
    run(['python3', os.path.join(TOOLS, 'global_match.py')], 180)
    try:
        cands = json.load(open('/tmp/global_match.json'))
    except (OSError, ValueError):
        print('  global search failed')
        return False
    best = cands[0][0] * 100
    second = cands[1][0] * 100 if len(cands) > 1 else 0
    print(f'  best {best:.0f}% at ({cands[0][1]:.2f}, {cands[0][2]:.2f}, {math.degrees(cands[0][3]):.0f} deg), 2nd {second:.0f}%')
    agrees = False
    if current is not None:
        cx, cy, cth = current
        agrees = (math.hypot(cands[0][1] - cx, cands[0][2] - cy) < 0.3
                  and abs(math.remainder(cands[0][3] - cth, 2 * math.pi)) < math.radians(10))
    if agrees and best >= 60:
        # the global search independently lands on the pose AMCL already has: the low score is
        # unmapped space in view (e.g. the narrow corridor), not a wrong pose
        print('  best candidate agrees with the current AMCL pose (< 0.3 m, < 10 deg): accepted')
        run(['python3', os.path.join(TOOLS, 'global_match.py'), '--publish'], 180)
        time.sleep(3)
        return True
    if best < 75 or best - second < 5:
        print('  no clear winner: set the pose in Foxglove (2D Pose Estimate) and retry')
        return False
    run(['python3', os.path.join(TOOLS, 'global_match.py'), '--publish'], 180)
    time.sleep(3)
    s = match_score()
    print(f'  after re-localizing: {s:.0f}%')
    return s >= min_match


def plan(r, gx, gy, gyaw):
    ac = ActionClient(r.node, ComputePathToPose, 'compute_path_to_pose')
    if not ac.wait_for_server(timeout_sec=5):
        return None
    g = ComputePathToPose.Goal()
    g.goal.header.frame_id = 'map'
    g.goal.pose.position.x, g.goal.pose.position.y = gx, gy
    g.goal.pose.orientation.z, g.goal.pose.orientation.w = math.sin(gyaw / 2), math.cos(gyaw / 2)
    g.use_start = False
    f = ac.send_goal_async(g)
    t0 = time.time()
    while not f.done() and time.time() - t0 < 10:
        time.sleep(0.05)
    if not f.done() or not f.result().accepted:
        return None
    rf = f.result().get_result_async()
    while not rf.done() and time.time() - t0 < 20:
        time.sleep(0.05)
    if not rf.done():
        return None
    return [(p.pose.position.x, p.pose.position.y) for p in rf.result().result.path.poses]


def get_costmap(r, timeout=10):
    st = {}
    sub = r.node.create_subscription(
        OccupancyGrid, '/global_costmap/costmap', lambda m: st.update(m=m),
        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
    t0 = time.time()
    while 'm' not in st and time.time() - t0 < timeout:
        time.sleep(0.1)
    r.node.destroy_subscription(sub)
    return st.get('m')


def cost_at(m, x, y):
    """Costmap value at map (x, y): 0..100 (99 inscribed, 100 lethal), -1 unknown, None outside."""
    i = int((x - m.info.origin.position.x) / m.info.resolution)
    j = int((y - m.info.origin.position.y) / m.info.resolution)
    if not (0 <= i < m.info.width and 0 <= j < m.info.height):
        return None
    return m.data[j * m.info.width + i]


def line_costs(m, a, b, step=0.025):
    n = max(1, int(math.hypot(b[0] - a[0], b[1] - a[1]) / step))
    return [cost_at(m, a[0] + (b[0] - a[0]) * k / n, a[1] + (b[1] - a[1]) * k / n) for k in range(n + 1)]


def line_ok(cs):
    """Centre line crosses no obstacle cell and no unknown / outside cell (the body is guarded by lidar)."""
    return all(c is not None and 0 <= c < 100 for c in cs)


def pick_staging(m, gx, gy):
    """Open spot 0.7-1.3 m from home with a clear straight line into home; lowest line cost wins."""
    best = None
    for d in STAGE_DISTS:
        for k in range(24):
            a = math.radians(15 * k)
            sx, sy = gx + d * math.cos(a), gy + d * math.sin(a)
            c = cost_at(m, sx, sy)
            if c is None or c < 0 or c > STAGE_MAX_COST:
                continue
            cs = line_costs(m, (sx, sy), (gx, gy))
            if not line_ok(cs):
                continue
            key = (max(cs), sum(cs) / len(cs), d)
            if best is None or key < best[0]:
                best = (key, (sx, sy))
    return None if best is None else (best[1][0], best[1][1], best[0][0])


def final_approach(r, gx, gy, gyaw, log=print):
    """Straight-line move into (gx, gy) holding gyaw, lidar-guarded. Returns (status, seconds)."""
    if not hasattr(r, '_scan_src'):
        r._scan_src = ScanSource(r.node)
    pub = r.cmd_pub if hasattr(r, 'cmd_pub') else r.node.create_publisher(TwistStamped, '/cmd_vel', 10)
    x, y, _ = r.pose()
    t0 = time.time()
    limit = math.hypot(gx - x, gy - y) / 0.03 + 20
    blocked_since = None
    status = 'timeout'

    def send(vx, vy, wz):
        msg = TwistStamped()
        msg.header.stamp = r.node.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x, msg.twist.linear.y, msg.twist.angular.z = vx, vy, wz
        pub.publish(msg)

    while time.time() - t0 < limit:
        if getattr(r, 'abort', False):
            status = 'interrupted'
            break
        x, y, yaw = r.pose()
        ex, ey = gx - x, gy - y
        d = math.hypot(ex, ey)
        eyaw = math.remainder(gyaw - yaw, 2 * math.pi)
        if d < FINAL_TOL and abs(eyaw) < math.radians(6):
            status = 'succeeded'
            break
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * ex + s * ey, -s * ex + c * ey          # goal in the robot frame
        v = 0.0 if d < FINAL_TOL else max(FINAL_MIN_SPEED, min(FINAL_SPEED, 0.8 * d))
        ux, uy = (bx / d, by / d) if d > 1e-6 else (0.0, 0.0)
        wz = max(-0.3, min(0.3, 1.2 * eyaw))
        pts = r._scan_src.points(timeout=0.5)
        if pts is None:
            send(0.0, 0.0, 0.0)
            status = 'no lidar'
            break
        look = min(FINAL_LOOK, d + 0.02)                   # only as far as the robot still has to go
        hit = [p for p in pts if not inside(p, HALF) and inside((p[0] - look * ux, p[1] - look * uy), HALF)]
        if v and hit:
            send(0.0, 0.0, 0.0)
            blocked_since = blocked_since or time.time()
            if time.time() - blocked_since > 3.0:
                hx, hy = hit[0]
                status = f'blocked ({len(hit)} lidar points at body edge, e.g. {hx:+.2f},{hy:+.2f} m)'
                break
            time.sleep(0.1)
            continue
        blocked_since = None
        send(v * ux, v * uy, wz)
        time.sleep(0.1)
    for _ in range(5):
        send(0.0, 0.0, 0.0)
        time.sleep(0.05)
    x, y, yaw = r.pose()
    log(f'  final approach: {status}, {100 * math.hypot(gx - x, gy - y):.0f} cm and '
        f'{math.degrees(abs(math.remainder(gyaw - yaw, 2 * math.pi))):.0f} deg from home')
    return status, time.time() - t0


def nearest_reachable(r, start, goal):
    """Closest global-costmap cell to goal reachable from start through non-inscribed cells."""
    m = get_costmap(r)
    if m is None:
        return None
    w, h, res = m.info.width, m.info.height, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    cell = lambda x, y: (int((y - oy) / res), int((x - ox) / res))
    s = cell(*start)
    seen = {s}
    q = deque([s])
    while q:
        j, i = q.popleft()
        for dj, di in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            nj, ni = j + dj, i + di
            if 0 <= nj < h and 0 <= ni < w and (nj, ni) not in seen and 0 <= m.data[nj * w + ni] < LETHAL:
                seen.add((nj, ni))
                q.append((nj, ni))
    best = min(seen, key=lambda p: math.hypot(ox + (p[1] + .5) * res - goal[0], oy + (p[0] + .5) * res - goal[1]))
    return ox + (best[1] + .5) * res, oy + (best[0] + .5) * res


def self_check_ok(r):
    """Abort if something on the robot sits inside the footprint (it would block every stop zone)."""
    if not hasattr(r, '_scan_src'):
        r._scan_src = ScanSource(r.node)
    hits = self_check(r._scan_src)
    if hits:
        xs, ys = [h[0] for h in hits], [h[1] for h in hits]
        print(f'SELF-CHECK FAIL: {len(hits)} lidar points inside the robot footprint '
              f'(x {min(xs):+.2f}..{max(xs):+.2f}, y {min(ys):+.2f}..{max(ys):+.2f} m, base_link): '
              f'something on the robot is in the lidar plane. Move it or mask it.')
        return False
    print('self-check: footprint clear')
    return True


def clear_costmaps(log=print):
    """Clear both Nav2 costmaps: box marks (/mps/obstacles is marking-only) persist across games otherwise."""
    import subprocess
    for c in ('global_costmap/clear_entirely_global_costmap', 'local_costmap/clear_entirely_local_costmap'):
        try:
            subprocess.run(['ros2', 'service', 'call', f'/{c}', 'nav2_msgs/srv/ClearEntireCostmap', '{}'],
                           timeout=15, capture_output=True)
        except Exception as e:
            log(f'clear {c}: {e}')
    log('costmaps cleared')


def drive_home(r, gx, gy, gyaw, timeout=120, near=0.25, turn_timeout=20, log=print):
    """Two-stage: Nav2 to a staging point at the home heading, then the straight lidar-guarded final move.
    Falls back to drive_home_nav2 when no staging point exists. Returns (status, seconds)."""
    m = get_costmap(r)
    stage = pick_staging(m, gx, gy) if m is not None else None
    if stage is None:
        log('  no staging point with a clear line into home: Nav2 all the way')
        return drive_home_nav2(r, gx, gy, gyaw, timeout, near, turn_timeout, log)
    sx, sy, worst = stage
    x, y, yaw = r.pose()
    dt = 0.0
    direct = math.hypot(gx - x, gy - y) <= 1.4 and line_ok(line_costs(m, (x, y), (gx, gy))) \
        and (cost_at(m, x, y) or 0) <= STAGE_MAX_COST
    if math.hypot(gx - x, gy - y) < 0.20 or direct:
        log(f'  {math.hypot(gx - x, gy - y):.2f} m from home with a clear line: final approach directly')
    else:
        log(f'  staging point ({sx:.2f}, {sy:.2f}), {math.hypot(gx - sx, gy - sy):.2f} m from home '
            f'(line max cost {worst})')
        st, dt = go_with_escape(r, sx, sy, gyaw, timeout)
        x, y, yaw = r.pose()
        if st != 'succeeded' and math.hypot(sx - x, sy - y) > 0.30:
            log(f'  staging: {st}, {math.hypot(sx - x, sy - y):.2f} m away')
            return st, dt
        if getattr(r, 'abort', False):
            return 'interrupted', dt
    st, dt2 = final_approach(r, gx, gy, gyaw, log)
    x, y, _ = r.pose()
    if st != 'succeeded' and math.hypot(gx - x, gy - y) <= near and st != 'interrupted':
        st = 'succeeded'                         # close enough: e.g. stopped by the guard at the pocket end
    return st, dt + dt2


def drive_home_nav2(r, gx, gy, gyaw, timeout=120, near=0.25, turn_timeout=20, log=print):
    """Drive to (gx, gy) facing the travel direction, then try to turn to gyaw. The START corridor is too
    narrow to rotate in, so a failed final turn is accepted when the robot is within `near` m (2026-11-14).
    Returns (status, seconds); status 'succeeded' when the robot is home (heading may be off)."""
    x, y, yaw = r.pose()
    d = math.hypot(gx - x, gy - y)
    approach = math.atan2(gy - y, gx - x) if d > 0.30 else yaw
    st, dt = go_with_escape(r, gx, gy, approach, timeout)
    x, y, yaw = r.pose()
    if st != 'succeeded' and math.hypot(gx - x, gy - y) > near:
        return st, dt
    off = math.degrees(abs(math.remainder(gyaw - yaw, 2 * math.pi)))
    if off > 15:
        st2, dt2 = r.go(x, y, gyaw, turn_timeout)
        dt += dt2
        if st2 != 'succeeded':
            r.cancel()
            r.stop()
            x, y, yaw = r.pose()
            log(f'  final turn {st2}: staying at the home spot, heading '
                f'{math.degrees(abs(math.remainder(gyaw - yaw, 2 * math.pi))):.0f} deg off')
    return 'succeeded', dt


def go_home_first(r, timeout=120, near=0.30, log=print):
    """Before a mission: drive home if the robot is more than `near` m away. Returns True when at home."""
    h = json.load(open(HOME_FILE))
    x, y, _ = r.pose()
    d = math.hypot(h['x'] - x, h['y'] - y)
    if d <= near:
        log(f'RTH-first: already home ({d * 100:.0f} cm)')
        return True
    log(f'RTH-first: {d:.2f} m from home, driving there before the mission...')
    st, dt = drive_home(r, h['x'], h['y'], h['yaw'], timeout, log=log)
    log(f'RTH-first: {st} in {dt:.0f} s')
    return st == 'succeeded'


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['record', 'check', 'go'])
    p.add_argument('--avoid', nargs='*', default=[])
    p.add_argument('--min-match', type=float, default=65)
    p.add_argument('--timeout', type=float, default=120)
    a = p.parse_args()

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    r = Runner()

    if a.mode == 'record':
        s = match_score()
        if s < a.min_match:
            print(f'localization only {s:.0f}% (< {a.min_match:.0f}%): not recording. Run "rth.py check" first.')
        else:
            x, y, t = r.pose()
            if os.path.exists(HOME_FILE):
                os.replace(HOME_FILE, HOME_FILE.replace('.json', time.strftime('_old_%Y%m%d_%H%M%S.json')))
            json.dump({'x': x, 'y': y, 'yaw': t, 'time': time.strftime('%Y-%m-%d %H:%M:%S'),
                       'map': 'ilc_field_20261022', 'match_pct': round(s)}, open(HOME_FILE, 'w'), indent=1)
            print(f'home recorded: ({x:.3f}, {y:.3f}, {math.degrees(t):.1f} deg), localization {s:.0f}%')
        rclpy.shutdown()
        return

    home = json.load(open(HOME_FILE))
    hx, hy, hyaw = home['x'], home['y'], home['yaw']
    print(f'home: ({hx:.2f}, {hy:.2f}, {math.degrees(hyaw):.0f} deg), recorded {home["time"]}')
    if not ensure_localized(a.min_match, r.pose()):
        print('RTH ABORTED: not localized')
        rclpy.shutdown()
        return
    if not self_check_ok(r):
        print('RTH ABORTED: self-check')
        rclpy.shutdown()
        return
    rx, ry, ryaw = r.pose()
    dist = math.hypot(hx - rx, hy - ry)
    print(f'robot: ({rx:.2f}, {ry:.2f}, {math.degrees(ryaw):.0f} deg), {dist:.2f} m from home')
    if dist < 0.10:
        print('already home')
        rclpy.shutdown()
        return

    goal = (hx, hy, hyaw)
    cm = get_costmap(r)
    stage = pick_staging(cm, hx, hy) if cm is not None else None
    if stage:
        print(f'staging point ({stage[0]:.2f}, {stage[1]:.2f}), {math.hypot(hx - stage[0], hy - stage[1]):.2f} m '
              f'from home; straight line in: max costmap cost {stage[2]} (no obstacle cell)')
        path = plan(r, stage[0], stage[1], hyaw)
        if path:
            path = path + [(hx, hy)]
    else:
        print('no staging point: Nav2 straight to home')
        path = plan(r, *goal)
    if not path:
        ap = nearest_reachable(r, (rx, ry), (hx, hy))
        if ap is None:
            print('RTH ABORTED: no path and no costmap')
            rclpy.shutdown()
            return
        gap = math.hypot(ap[0] - hx, ap[1] - hy)
        print(f'no path into home (pocket narrower than the footprint): fallback to the nearest reachable '
              f'spot ({ap[0]:.2f}, {ap[1]:.2f}), {gap:.2f} m short of home')
        goal = (ap[0], ap[1], hyaw)
        path = plan(r, *goal)
        if not path:
            print('RTH ABORTED: no path to the fallback spot either')
            rclpy.shutdown()
            return
    length = sum(math.hypot(b[0] - c[0], b[1] - c[1]) for c, b in zip(path, path[1:]))
    print(f'path: {length:.2f} m, {len(path)} poses')
    for av in a.avoid:
        bx, by = map(float, av.split(','))
        d = min(math.hypot(x - bx, y - by) for x, y in path)
        print(f'  closest approach to box ({bx:.2f}, {by:.2f}): {d:.2f} m {"OK" if d > BOX_CLEAR else "TOO CLOSE"}')
        if d <= BOX_CLEAR:
            print('RTH ABORTED: path passes an invisible box; move the box or the robot')
            rclpy.shutdown()
            return

    if a.mode == 'check':
        print('CHECK PASS (no motion)')
        rclpy.shutdown()
        return

    def on_sigint(*_):
        print('\ninterrupted: cancelling goal, zero /cmd_vel', flush=True)
        r.abort = True
        r.cancel()
        r.stop()
        os._exit(1)
    signal.signal(signal.SIGINT, on_sigint)
    print('driving...', flush=True)
    st, dt = drive_home(r, goal[0], goal[1], goal[2], a.timeout)
    r.stop()
    x, y, t = r.pose()
    print(f'{st} in {dt:.0f} s: now ({x:.2f}, {y:.2f}, {math.degrees(t):.0f} deg), '
          f'{100 * math.hypot(hx - x, hy - y):.0f} cm and '
          f'{math.degrees(abs(math.remainder(hyaw - t, 2 * math.pi))):.0f} deg from home')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
