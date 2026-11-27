#!/usr/bin/env python3
"""Lidar wall test: ground truth for translation scale.

Robot faces a flat wall ~0.8-1.5 m ahead. The script measures the perpendicular
wall distance with a line fit on the front lidar beams, drives straight toward
the wall, stops, measures again, then backs up to the start and measures again.
The change in wall distance is compared with the displacement reported by
/odom (encoders), /odom_icp and /odometry/filtered.

  python3 wall_test.py --preflight   # checks only, robot does NOT move
  python3 wall_test.py               # preflight, then moves if every check passes

Safety while moving (any one stops the robot immediately):
  - front sector (+-40 deg) closer than FRONT_STOP, rear sector closer than REAR_STOP
    (when backing), anything else closer than SIDE_STOP
  - heading change > 8 deg (gyro/EKF), no lidar for 0.5 s, timeout
  - wheels not turning 1.5 s after start (motor power off)
  - another node publishing /cmd_vel
"""
import math
import statistics as st
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist, TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from ired_msgs.msg import MotorData

SPEED = 0.08             # m/s, slower than motion_check
MAX_TRAVEL = 0.40        # m
WALL_MIN, WALL_MAX = 0.70, 1.80   # acceptable starting wall distance (m)
WALL_KEEP = 0.45         # never plan to get closer than this to the wall (m, from lidar/center)
FRONT_STOP = 0.38        # emergency stop: anything in front sector closer than this
REAR_STOP = 0.38
SIDE_STOP = 0.28         # anything anywhere closer than this
MAX_WALL_ANGLE = 6.0     # deg, robot must face the wall squarely
MAX_FIT_STD = 0.015      # m, wall must be flat
FIT_HALF_ANGLE = math.radians(12)
FRONT_HALF = math.radians(40)
N_SCANS = 15             # scans averaged for each stationary measurement


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.remainder(a, 2 * math.pi)


def scan_points(scan):
    for i, r in enumerate(scan.ranges):
        if scan.range_min < r < scan.range_max and math.isfinite(r):
            yield wrap(scan.angle_min + i * scan.angle_increment), r


def fit_wall(scan):
    """Fit x = a + b*y on front beams. Returns (perp_dist, angle_deg, resid_std, n) or None."""
    pts = [(r * math.cos(t), r * math.sin(t)) for t, r in scan_points(scan) if abs(t) <= FIT_HALF_ANGLE]
    if len(pts) < 10:
        return None
    ys = [p[1] for p in pts]
    xs = [p[0] for p in pts]
    my, mx = st.mean(ys), st.mean(xs)
    syy = sum((y - my) ** 2 for y in ys)
    if syy < 1e-9:
        return None
    b = sum((y - my) * (x - mx) for x, y in pts) / syy
    a = mx - b * my
    res = [x - (a + b * y) for x, y in pts]
    return a / math.sqrt(1 + b * b), math.degrees(math.atan(b)), st.pstdev(res), len(pts)


def sector_min(scan):
    """Closest return in front (+-40), rear (+-40 around pi) and everywhere else."""
    front = rear = side = float('inf')
    for t, r in scan_points(scan):
        if abs(t) <= FRONT_HALF:
            front = min(front, r)
        elif abs(wrap(t - math.pi)) <= FRONT_HALF:
            rear = min(rear, r)
        else:
            side = min(side, r)
    return front, rear, side


class Wall(Node):
    def __init__(self):
        super().__init__('wall_test')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan = None
        self.scan_t = 0.0
        self.scans = []
        self.fb = None
        self.fb_t = 0.0
        self.gyro = []
        self.acc = None
        self.pose = {}
        self.rates = {}
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 20)
        for topic in ('/odom', '/odom_icp', '/odometry/filtered'):
            self.create_subscription(Odometry, topic, lambda m, t=topic: self.on_odom(t, m), 20)

    def tick(self, key):
        self.rates.setdefault(key, []).append(time.monotonic())

    def on_scan(self, m):
        self.scan, self.scan_t = m, time.monotonic()
        self.scans.append(m)
        self.tick('/scan_filtered')

    def on_motor(self, m):
        self.fb, self.fb_t = list(m.speed_fb), time.monotonic()
        self.tick('/ired/motor/data')

    def on_imu(self, m):
        self.gyro.append(m.angular_velocity.z)
        self.acc = m.linear_acceleration
        self.tick('/ired/imu/data')

    def on_odom(self, topic, m):
        p = m.pose.pose
        self.pose[topic] = (p.position.x, p.position.y, yaw_of(p.orientation))
        self.tick(topic)

    def spin_for(self, sec):
        time.sleep(sec)

    def send(self, vx):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = vx
        self.pub.publish(msg)

    def stop(self):
        for _ in range(5):
            self.send(0.0)
            time.sleep(0.03)

    def measure_wall(self):
        """Average wall fit over N_SCANS fresh scans (robot must be still)."""
        self.scans = []
        t0 = time.monotonic()
        while len(self.scans) < N_SCANS and time.monotonic() - t0 < 5.0:
            time.sleep(0.05)
        fits = [f for f in (fit_wall(s) for s in self.scans) if f]
        if len(fits) < N_SCANS // 2:
            return None
        d = [f[0] for f in fits]
        return st.median(d), st.pstdev(d), st.mean(f[1] for f in fits), st.mean(f[2] for f in fits), fits[0][3]

    def other_cmd_vel_publishers(self):
        return sum(1 for i in self.get_publishers_info_by_topic('/cmd_vel') if i.node_name != 'wall_test')


def rate(ts):
    return (len(ts) - 1) / (ts[-1] - ts[0]) if len(ts) > 1 else 0.0


def preflight(n):
    """Returns (ok, wall_measurement, planned_travel). Prints every check."""
    # DDS discovery of a fresh node can take several seconds on the Pi:
    # wait until every topic has delivered, then measure rates over a clean 3 s window
    need = ['/scan_filtered', '/ired/motor/data', '/ired/imu/data', '/odom', '/odom_icp', '/odometry/filtered']
    t0 = time.monotonic()
    while time.monotonic() - t0 < 15 and not all(len(n.rates.get(k, [])) >= 3 for k in need):
        time.sleep(0.2)
    print(f'  [INFO] all topics discovered after {time.monotonic() - t0:.1f} s')
    n.rates = {}
    n.spin_for(3.0)
    ok = True

    def check(cond, label, detail):
        nonlocal ok
        ok &= bool(cond)
        print(f'  [{"PASS" if cond else "FAIL"}] {label:28s} {detail}')

    print('== Preflight (robot does not move)')
    for topic, lo in [('/scan_filtered', 5), ('/ired/motor/data', 8), ('/ired/imu/data', 8),
                      ('/odom', 8), ('/odom_icp', 5), ('/odometry/filtered', 10)]:
        r = rate(n.rates.get(topic, []))
        check(r >= lo, f'topic {topic}', f'{r:.1f} Hz (need >= {lo})')

    others = n.other_cmd_vel_publishers()
    check(others == 0, 'no other /cmd_vel publisher', f'{others} other publisher(s) (teleop/nav running?)')

    fb = n.fb or [float('nan')] * 4
    check(all(abs(v) < 0.5 for v in fb), 'wheels stopped', f'speed_fb RPM {[round(v, 2) for v in fb]}')
    g = n.gyro[-20:]
    gz = st.mean(g) if g else float('nan')
    check(abs(gz) < 0.02, 'not rotating (gyro)', f'mean wz {gz:+.4f} rad/s')
    if n.acc:
        tilt = math.degrees(math.atan2(math.hypot(n.acc.x, n.acc.y), n.acc.z))
        check(tilt < 5, 'robot level (accel)', f'tilt {tilt:.1f} deg')

    if '/odometry/filtered' in n.pose:
        x, y, yaw = n.pose['/odometry/filtered']
        print(f'  [INFO] EKF pose                    x={x:+.3f} y={y:+.3f} yaw={math.degrees(yaw):+.1f} deg')

    if n.scan:
        names = ['front', 'front-left', 'left', 'rear-left', 'rear', 'rear-right', 'right', 'front-right']
        best = [float('inf')] * 8
        for t, r in scan_points(n.scan):
            k = int(round(t / (math.pi / 4))) % 8
            best[k] = min(best[k], r)
        print('  [INFO] closest return per 45 deg sector: ' +
              ', '.join(f'{nm} {b:.2f}' for nm, b in zip(names, best)))

    wall = n.measure_wall()
    if wall is None:
        check(False, 'wall ahead', 'no wall found in +-12 deg front sector')
        return False, None, 0.0
    d, dstd, ang, res, npts = wall
    check(WALL_MIN <= d <= WALL_MAX, 'wall distance', f'{d:.3f} m (need {WALL_MIN}-{WALL_MAX})  scan-to-scan std {dstd * 1000:.1f} mm')
    check(abs(ang) <= MAX_WALL_ANGLE, 'heading square to wall', f'wall angle {ang:+.1f} deg (need |.| <= {MAX_WALL_ANGLE})')
    check(res <= MAX_FIT_STD, 'wall flat', f'fit residual {res * 1000:.1f} mm, {npts} beams')

    front, rear, side = sector_min(n.scan)
    travel = min(MAX_TRAVEL, d - WALL_KEEP)
    check(travel >= 0.20, 'room to drive forward', f'planned travel {travel:.3f} m, stops {d - travel:.2f} m from wall')
    check(front >= d - 0.05, 'front sector clear to wall', f'closest in +-40 deg: {front:.2f} m (wall {d:.2f} m)')
    check(rear >= 0.6, 'rear clear (for return)', f'closest behind: {rear:.2f} m')
    check(side >= 0.35, 'sides clear', f'closest elsewhere: {side:.2f} m')
    return ok, wall, travel


def drive(n, direction, travel, start_yaw):
    """Drive straight (direction +1 fwd, -1 back) for `travel` m by encoder odom; safety stops."""
    x0, y0, _ = n.pose['/odom']
    t0 = time.monotonic()
    reason = 'distance reached'
    while True:
        n.send(direction * SPEED)
        time.sleep(0.05)
        now = time.monotonic()
        x, y, _ = n.pose['/odom']
        done = math.hypot(x - x0, y - y0)
        front, rear, side = sector_min(n.scan)
        yaw = n.pose['/odometry/filtered'][2]
        if done >= travel:
            break
        if direction > 0 and front < FRONT_STOP:
            reason = f'SAFETY front {front:.2f} m'
            break
        if direction < 0 and rear < REAR_STOP:
            reason = f'SAFETY rear {rear:.2f} m'
            break
        if side < SIDE_STOP:
            reason = f'SAFETY side {side:.2f} m'
            break
        if abs(math.degrees(wrap(yaw - start_yaw))) > 8:
            reason = 'SAFETY heading changed > 8 deg'
            break
        if now - n.scan_t > 0.5:
            reason = 'SAFETY lidar stale'
            break
        if now - t0 > 1.5 and n.fb and all(abs(v) < 0.5 for v in n.fb):
            reason = 'SAFETY wheels not turning (motor power?)'
            break
        if n.other_cmd_vel_publishers():
            reason = 'SAFETY another /cmd_vel publisher appeared'
            break
        if now - t0 > travel / SPEED * 2.5 + 2:
            reason = 'SAFETY timeout'
            break
    n.stop()
    return reason


def main():
    rclpy.init()
    n = Wall()
    # callbacks run in their own thread so lidar/odom stay fresh while the main loop sleeps
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    spin_thread = threading.Thread(target=ex.spin, daemon=True)
    spin_thread.start()
    try:
        ok, wall0, travel = preflight(n)
        if '--preflight' in sys.argv:
            print(f'\nPreflight {"PASSED" if ok else "FAILED"} (no motion, --preflight)')
            return
        if not ok:
            print('\nPreflight FAILED, not moving.')
            return
        print(f'\nPreflight PASSED, driving {travel:.3f} m toward wall at {SPEED} m/s')
        start = {k: v for k, v in n.pose.items()}
        start_yaw = start['/odometry/filtered'][2]

        r1 = drive(n, +1, travel, start_yaw)
        print(f'  forward stop: {r1}')
        n.spin_for(1.5)
        wall1 = n.measure_wall()
        mid = {k: v for k, v in n.pose.items()}

        r2 = 'skipped'
        wall2 = end = None
        if not r1.startswith('SAFETY'):
            r2 = drive(n, -1, travel, start_yaw)
            print(f'  return stop:  {r2}')
            n.spin_for(1.5)
            wall2 = n.measure_wall()
            end = {k: v for k, v in n.pose.items()}

        def leg(a, b, w_a, w_b, name):
            if not (w_a and w_b and a and b):
                print(f'  {name}: incomplete')
                return
            truth = abs(w_a[0] - w_b[0])
            print(f'\n== {name}: lidar wall distance {w_a[0]:.4f} -> {w_b[0]:.4f} m, '
                  f'ground truth {truth:.4f} m (wall angle {w_a[2]:+.1f} -> {w_b[2]:+.1f} deg)')
            for topic in ('/odom', '/odom_icp', '/odometry/filtered'):
                if topic in a and topic in b:
                    d = math.hypot(b[topic][0] - a[topic][0], b[topic][1] - a[topic][1])
                    dyaw = math.degrees(wrap(b[topic][2] - a[topic][2]))
                    err = (d - truth) / truth * 100 if truth > 1e-3 else float('nan')
                    print(f'  {topic:20s} {d:.4f} m  error {err:+5.1f}%   yaw change {dyaw:+.2f} deg')

        leg(start, mid, wall0, wall1, 'forward leg')
        leg(mid, end, wall1, wall2, 'return leg')
    finally:
        n.stop()
        ex.shutdown()
        spin_thread.join(timeout=2)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
