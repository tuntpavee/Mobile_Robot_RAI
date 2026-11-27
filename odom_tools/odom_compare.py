#!/usr/bin/env python3
"""Compare odometry estimators on one guarded move; ground truth = tape measure. !! MOVES THE ROBOT !!

Start bringup and `~/odom_tools/odom_compare_setup.sh start` (extra EKF variants) first.
No other /cmd_vel publisher may run (stop Nav2).

  python3 odom_compare.py --check            # NO motion: sources alive, clearance per direction
  python3 odom_compare.py fwd 1.0            # forward 1.0 m (back / strafe +left / turn deg)
  python3 odom_compare.py back 0.8
  python3 odom_compare.py strafe 0.5         # sideways, + = left
  python3 odom_compare.py turn 90            # in place, + = CCW
  options: --speed 0.06 (m/s)  --label text

Before a move, mark the floor at a fixed point of the robot (e.g. the middle of the
front edge) and its heading; after it, tape-measure the move ALONG the start heading,
the sideways offset (+ = left) and, if possible, the heading change.

Each move prints, per estimator, the displacement in the start body frame (along,
lateral, yaw change) and appends it to ~/odom_tools/odom_compare_log.jsonl.
Estimators: encoder = /odom; icp = /odom_icp (lidar only); enc_now = /odometry/filtered
(main EKF); enc_old, noenc_gated, noenc_raw = odom_compare_setup.sh variants.
The move is stopped by the ICP (lidar-only) distance, not by any EKF, so no
variant is favoured; for turns by the gyro.

Safety (any one stops the move): beams within +-40 deg of the travel direction
< FRONT_STOP, anything else < SIDE_STOP (turn: anything < SIDE_STOP), stale
lidar/odom/gyro, wheels not turning, heading off > YAW_STOP while translating, another /cmd_vel publisher, timeout. A move
the lidar says cannot fit is refused. Zero /cmd_vel STOP_REPEAT times at the end,
with Ctrl-C ignored. The lidar plane is ~0.35 m high: lower obstacles are invisible.
Written 2026-10-21.
"""
import argparse
import json
import math
import signal
import threading
import time

import rclpy
import rclpy.executors
import rclpy.utilities
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from ired_msgs.msg import MotorData

SOURCES = {
    'encoder': '/odom',
    'icp': '/odom_icp',
    'enc_now': '/odometry/filtered',
    'enc_old': '/odometry/enc_old',
    'noenc_gated': '/odometry/noenc_gated',
    'noenc_raw': '/odometry/noenc_raw',
}
SPEED_MIN = 0.02
ACCEL = 0.06            # m/s^2
TURN = 0.25             # rad/s
TURN_SLOW = 0.12
FRONT_STOP = 0.45
SIDE_STOP = 0.30
CLEAR_TO_SPIN = 0.40
CORRIDOR = math.radians(20)
FRONT_HALF = math.radians(40)
YAW_STOP = math.radians(15)   # translate(): stop if the heading leaves the start heading by more than this
LAT_STOP = 0.15         # m: translate(): stop if this far off the straight line
K_YAW = 2.0             # 1/s heading-hold gain (gyro)
WZ_MAX = 0.40           # rad/s heading correction limit (was 0.15: saturated with a weak FL wheel, 2026-10-21)
K_LAT = 1.5             # 1/s line-keeping gain (ICP sideways offset)
LAT_MAX = 0.04          # m/s sideways correction limit
MOVE_MAX = 1.5
STOP_REPEAT = 10
SETTLE = 2.0            # s after the stop before the final reading
LOG = '/home/ired/odom_tools/odom_compare_log.jsonl'


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Cmp(Node):
    def __init__(self):
        super().__init__('odom_compare')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan = None
        self.scan_t = 0.0
        self.poses = {}           # name -> (x, y, yaw)
        self.pose_t = {}
        self.fb = [0.0] * 4
        self.gyro_yaw = 0.0
        self.imu_stamp = None
        self.imu_t = 0.0
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 50)
        for name, topic in SOURCES.items():
            self.create_subscription(Odometry, topic, lambda m, k=name: self.on_odom(k, m), 20)

    def on_scan(self, m):
        self.scan, self.scan_t = m, time.monotonic()

    def on_odom(self, name, m):
        p = m.pose.pose
        self.poses[name] = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.pose_t[name] = time.monotonic()

    def on_motor(self, m):
        self.fb = list(m.speed_fb)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_stamp is not None:
            self.gyro_yaw += m.angular_velocity.z * (t - self.imu_stamp)
        self.imu_stamp = t
        self.imu_t = time.monotonic()

    def send(self, vx=0.0, vy=0.0, wz=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = vx
        msg.twist.linear.y = vy
        msg.twist.angular.z = wz
        self.pub.publish(msg)

    def stop(self, repeat=5, reraise=True):
        """Publish zero velocity `repeat` times; a Ctrl-C or a publish error skips one send, not the rest."""
        sent = 0
        interrupted = False
        for _ in range(repeat):
            try:
                self.send()
                sent += 1
                time.sleep(0.03)
            except KeyboardInterrupt:
                interrupted = True
            except Exception as e:
                print(f'  stop: publish failed: {e}', flush=True)
        if interrupted and reraise:
            raise KeyboardInterrupt
        return sent

    def others(self):
        return sum(1 for i in self.get_publishers_info_by_topic('/cmd_vel') if i.node_name != 'odom_compare')


def beams(scan):
    for i, r in enumerate(scan.ranges):
        if scan.range_min < r < scan.range_max and math.isfinite(r):
            yield math.remainder(scan.angle_min + i * scan.angle_increment, 2 * math.pi), r


def split_min(scan, direction):
    ahead = rest = float('inf')
    for t, r in beams(scan):
        if abs(math.remainder(t - direction, 2 * math.pi)) <= FRONT_HALF:
            ahead = min(ahead, r)
        else:
            rest = min(rest, r)
    return ahead, rest


def closest(scan):
    best = (float('inf'), 0.0)
    for t, r in beams(scan):
        if r < best[0]:
            best = (r, math.degrees(t))
    return best


def free_along(scan, direction):
    best = scan.range_max
    for t, r in beams(scan):
        if abs(math.remainder(t - direction, 2 * math.pi)) <= CORRIDOR:
            best = min(best, r)
    return best


class Abort(Exception):
    pass


def watchdog(n, t_start, timeout, commanded):
    now = time.monotonic()
    if now - n.scan_t > 0.6:
        raise Abort('lidar stale')
    for k in ('encoder', 'icp', 'enc_now'):
        if now - n.pose_t.get(k, 0.0) > 0.6:
            raise Abort(f'{k} odometry stale')
    if now - n.imu_t > 0.5:
        raise Abort('gyro stale')
    if commanded and now - t_start > 2.5 and all(abs(v) < 0.5 for v in n.fb):
        raise Abort('wheels not turning (motor power?)')
    if n.others():
        raise Abort('another /cmd_vel publisher')
    if now - t_start > timeout:
        raise Abort('timeout')


def line_cmd(direction, v, lateral, heading_err):
    """Body-frame (vx, vy, wz) that moves at `v` along the start line (body `direction` at the start),
    steers back onto it (`lateral` m, + = left of the line) and holds the start heading
    (`heading_err` rad, + = turned CCW). Omni base: sideways and heading are corrected independently."""
    v_perp = max(-LAT_MAX, min(LAT_MAX, -K_LAT * lateral))
    sx = v * math.cos(direction) - v_perp * math.sin(direction)   # velocity in the start body frame
    sy = v * math.sin(direction) + v_perp * math.cos(direction)
    c, s = math.cos(heading_err), math.sin(heading_err)           # rotate into the current body frame
    return c * sx + s * sy, -s * sx + c * sy, max(-WZ_MAX, min(WZ_MAX, -K_YAW * heading_err))


def translate(n, direction, dist, speed):
    """Move `dist` m along body `direction` (0 fwd, pi back, pi/2 left) on a straight line.
    Position (progress along the line, sideways offset) from /odom_icp (lidar only), heading from the gyro,
    so a weak or slipping wheel is compensated by the other wheels."""
    room = free_along(n.scan, direction) - FRONT_STOP
    if room < dist:
        raise Abort(f'refused: only {max(room, 0):.2f} m free that way (closest {free_along(n.scan, direction):.2f} m), '
                    f'asked {dist:.2f}')
    ix, iy, iyaw = n.poses['icp']
    phi = iyaw + direction                 # the line's direction in the ICP frame
    gyro0 = n.gyro_yaw
    t0 = time.monotonic()
    while True:
        x, y, _ = n.poses['icp']
        done = (x - ix) * math.cos(phi) + (y - iy) * math.sin(phi)
        lateral = -(x - ix) * math.sin(phi) + (y - iy) * math.cos(phi)
        if done >= dist - 0.005:
            break
        el = time.monotonic() - t0
        v = min(speed, SPEED_MIN + ACCEL * el, SPEED_MIN + math.sqrt(2 * ACCEL * max(0.0, dist - done)))
        err = math.remainder(n.gyro_yaw - gyro0, 2 * math.pi)
        if abs(err) > YAW_STOP:
            raise Abort(f'heading off by {math.degrees(err):+.0f} deg while translating (wheel not driving?)')
        if done < -0.05:
            raise Abort(f'moving the wrong way ({done:+.2f} m along the line; vy/vx sign?)')
        if abs(lateral) > LAT_STOP:
            raise Abort(f'{lateral:+.2f} m off the line while translating (wheel not driving?)')
        vx, vy, wz = line_cmd(direction, v, lateral, err)
        n.send(vx=vx, vy=vy, wz=wz)
        time.sleep(0.05)
        ahead, rest = split_min(n.scan, direction)
        if ahead < FRONT_STOP or rest < SIDE_STOP:
            r, a = closest(n.scan)
            raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg while moving')
        watchdog(n, t0, dist / SPEED_MIN * 1.2 + 5, True)
    n.stop()


def turn(n, angle):
    front, rest = split_min(n.scan, 0.0)
    if min(front, rest) < CLEAR_TO_SPIN:
        r, a = closest(n.scan)
        raise Abort(f'not enough room to turn ({r:.2f} m at {a:+.0f} deg)')
    target = n.gyro_yaw + angle
    sign = 1.0 if angle > 0 else -1.0
    t0 = time.monotonic()
    while True:
        remaining = sign * (target - n.gyro_yaw)
        if remaining <= math.radians(1.0):
            break
        w = TURN if remaining > math.radians(20) else TURN_SLOW
        w = min(w, TURN_SLOW + (time.monotonic() - t0) * 0.5)
        n.send(wz=sign * w)
        time.sleep(0.05)
        front, rest = split_min(n.scan, 0.0)
        if min(front, rest) < SIDE_STOP:
            r, a = closest(n.scan)
            raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg while turning')
        watchdog(n, t0, abs(angle) / TURN_SLOW * 2 + 4, True)
    n.stop()


def circle(n, radius, speed, face_tangent, path):
    """One clockwise circle of `radius` m whose centre is `radius` m to the robot's right (the robot
    has just slid left onto it). Position from /odom_icp, heading from the gyro. Heading fixed
    (pure sliding) or, with `face_tangent`, turning to face along the circle (starts facing forward)."""
    ix, iy, iyaw = n.poses['icp']
    cx, cy = ix + radius * math.sin(iyaw), iy - radius * math.cos(iyaw)
    gyro0 = n.gyro_yaw
    prev = math.atan2(iy - cy, ix - cx)
    travelled = 0.0                        # rad, clockwise positive
    arc = 2 * math.pi * radius
    t0 = time.monotonic()
    while True:
        x, y, _ = n.poses['icp']
        th = math.atan2(y - cy, x - cx)
        travelled -= math.remainder(th - prev, 2 * math.pi)
        prev = th
        if travelled >= 2 * math.pi - 0.005 / radius:
            break
        if travelled < -0.1:
            raise Abort(f'going round the wrong way ({math.degrees(travelled):+.0f} deg)')
        r_err = math.hypot(x - cx, y - cy) - radius
        if abs(r_err) > LAT_STOP:
            raise Abort(f'{r_err:+.2f} m off the circle (wheel not driving?)')
        el = time.monotonic() - t0
        left = (2 * math.pi - travelled) * radius
        v = min(speed, SPEED_MIN + ACCEL * el, SPEED_MIN + math.sqrt(2 * ACCEL * max(0.0, left)))
        vr = max(-LAT_MAX, min(LAT_MAX, -K_LAT * r_err))
        wx = v * math.sin(th) + vr * math.cos(th)            # clockwise tangent + radial correction (ICP frame)
        wy = -v * math.cos(th) + vr * math.sin(th)
        yaw_w = iyaw + (n.gyro_yaw - gyro0)
        want = iyaw - travelled if face_tangent else iyaw
        herr = math.remainder(yaw_w - want, 2 * math.pi)
        if abs(herr) > YAW_STOP:
            raise Abort(f'heading off by {math.degrees(herr):+.0f} deg on the circle')
        ff = -v / radius if face_tangent else 0.0
        c, s = math.cos(yaw_w), math.sin(yaw_w)
        bx, by = c * wx + s * wy, -s * wx + c * wy
        n.send(vx=bx, vy=by, wz=ff + max(-WZ_MAX, min(WZ_MAX, -K_YAW * herr)))
        path.append([round(el, 2)] + [[round(v_, 4) for v_ in n.poses[k]] for k in SOURCES])
        time.sleep(0.05)
        ahead, rest = split_min(n.scan, math.atan2(by, bx))
        if ahead < FRONT_STOP or rest < SIDE_STOP:
            r, a = closest(n.scan)
            raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg on the circle')
        watchdog(n, t0, arc / SPEED_MIN * 1.2 + 10, True)
    n.stop()


def rel(p0, p1):
    """(along, lateral, dyaw_deg) of p1 in the body frame of p0."""
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    c, s = math.cos(p0[2]), math.sin(p0[2])
    return c * dx + s * dy, -s * dx + c * dy, math.degrees(math.remainder(p1[2] - p0[2], 2 * math.pi))


def final_stop(n):
    while True:
        try:
            old = signal.signal(signal.SIGINT, signal.SIG_IGN)
            break
        except KeyboardInterrupt:
            pass
    try:
        return n.stop(STOP_REPEAT, reraise=False)
    finally:
        signal.signal(signal.SIGINT, old)


def main():
    import sys
    ap = argparse.ArgumentParser(description='Odometry estimator comparison on one guarded move. MOVES THE ROBOT.')
    ap.add_argument('--check', action='store_true', help='sources + clearance only, no motion')
    ap.add_argument('cmd', nargs='?', choices=['fwd', 'back', 'strafe', 'turn', 'circle'])
    ap.add_argument('value', nargs='?', type=float, help='m, deg, or circle radius m')
    ap.add_argument('--speed', type=float, default=0.06)
    ap.add_argument('--face-tangent', action='store_true', help='circle: turn to face along the path (default: heading fixed)')
    ap.add_argument('--label', default='')
    a = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    if not a.check and (a.cmd is None or a.value is None):
        ap.error('give --check or a move')
    if a.cmd in ('fwd', 'back', 'strafe') and not 0 < abs(a.value) <= MOVE_MAX:
        ap.error(f'distance must be 0..{MOVE_MAX} m')
    if a.cmd == 'circle' and not 0.2 <= a.value <= 0.8:
        ap.error('circle radius must be 0.2..0.8 m')
    if not 0.02 <= a.speed <= 0.10:
        ap.error('speed must be 0.02..0.10 m/s')
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Cmp()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    status = 'ok'
    moved = False
    try:
        t0 = time.monotonic()
        while (n.scan is None or n.imu_stamp is None or len(n.poses) < len(SOURCES)) and time.monotonic() - t0 < 8:
            time.sleep(0.1)
        time.sleep(0.5)
        print('== Sources (no motion)')
        missing = [k for k in SOURCES if k not in n.poses]
        for k in SOURCES:
            print(f'  [{"PASS" if k in n.poses else "FAIL"}] {k:12s} {SOURCES[k]}')
        if n.scan is None or n.imu_stamp is None or {'encoder', 'icp', 'enc_now'} & set(missing):
            raise Abort('lidar/gyro/main odometry missing')
        print(f'  other /cmd_vel publishers: {n.others()}   wheels {n.fb}')
        print('  free (m) fwd {:.2f}  back {:.2f}  left {:.2f}  right {:.2f}   closest {:.2f} m at {:+.0f} deg'.format(
            free_along(n.scan, 0), free_along(n.scan, math.pi), free_along(n.scan, math.pi / 2),
            free_along(n.scan, -math.pi / 2), *closest(n.scan)))
        if a.check:
            status = 'check only'
            return
        if n.others():
            raise Abort('another /cmd_vel publisher (stop Nav2 first)')
        if any(abs(v) >= 0.5 for v in n.fb):
            raise Abort('wheels are turning before the move')
        path = []
        if a.cmd == 'circle':
            # the circle is centred where the robot stands now: everything within radius + body + margin must be free
            r, ang = closest(n.scan)
            if r < a.value + 0.45:
                raise Abort(f'refused: circle needs {a.value + 0.45:.2f} m free all round, closest {r:.2f} m at {ang:+.0f} deg')
            start = dict(n.poses)              # replaced by the slide point once the slide is done
            moved = True
            print(f'-> slide left {a.value:.2f} m onto the circle', flush=True)
            translate(n, math.pi / 2, a.value, a.speed)
            n.stop()
            print('-> on the circle: MARK THE FLOOR NOW (front-centre edge), circle starts in 10 s', flush=True)
            for _ in range(100):               # keep the watchdogs' inputs fresh while waiting
                n.send()
                time.sleep(0.1)
        start = dict(n.poses)                  # for a circle: the slide point, so the result is the closure error
        moved = True
        if a.cmd == 'circle':
            print(f'-> circle r {a.value:.2f} m clockwise, heading {"along the path" if a.face_tangent else "fixed"}', flush=True)
            circle(n, a.value, a.speed, a.face_tangent, path)
        elif a.cmd == 'turn':
            turn(n, math.radians(a.value))
        else:
            d = {'fwd': 0.0, 'back': math.pi, 'strafe': math.pi / 2 if a.value > 0 else -math.pi / 2}[a.cmd]
            translate(n, d, abs(a.value), a.speed)
    except Abort as e:
        status = f'SAFETY STOP: {e}'
    except KeyboardInterrupt:
        status = 'interrupted (Ctrl-C)'
    finally:
        sent = final_stop(n) if moved else 0
        if moved:
            time.sleep(SETTLE)
            res = {k: rel(start[k], n.poses[k]) for k in start if k in n.poses}
            print(f'== {a.cmd} {a.value}: {status} (zero /cmd_vel sent {sent}x)')
            print(f'  {"estimator":12s} {"along m":>8s} {"lateral m":>10s} {"yaw deg":>8s}')
            for k, (al, la, yw) in res.items():
                print(f'  {k:12s} {al:+8.3f} {la:+10.3f} {yw:+8.1f}')
            with open(LOG, 'a') as f:
                f.write(json.dumps({'time': time.strftime('%Y-%m-%d %H:%M:%S'), 'label': a.label, 'cmd': a.cmd,
                                    'value': a.value, 'speed': a.speed, 'status': status, 'result': res}) + '\n')
            if a.cmd == 'circle':
                print('  (circle: rows are the closure error, end pose relative to the slide point; ideal 0)')
                if 'start' in locals() and path:
                    fn = f'/home/ired/odom_tools/circle_{a.label or time.strftime("%H%M%S")}.json'
                    with open(fn, 'w') as f:
                        json.dump({'sources': list(SOURCES), 'radius': a.value, 'face_tangent': a.face_tangent,
                                   'start': {k: list(v) for k, v in start.items()}, 'path': path}, f)
                    print(f'  path ({len(path)} samples) saved to {fn}')
            print(f'  logged to {LOG}; now tape-measure: along, lateral (+ left), heading change', flush=True)
        else:
            print(f'== {status}', flush=True)
        ex.shutdown()
        th.join(timeout=2)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
