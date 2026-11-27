#!/usr/bin/env python3
"""Guarded exploration for building a slam_toolbox map. !! THE ROBOT MOVES !!

Start bringup and `ros2 launch ired_navigation slam_toolbox.launch.py` first.

  python3 explore_map.py --check     # all checks + fence + planned first leg, NO motion
  python3 explore_map.py             # explore, then retrace to the start
  python3 explore_map.py --start-x 0.5 --start-y 4.5 --start-yaw 0 --check

Field fence: the field is the FIELD_SIZE x FIELD_SIZE m square
x in [FIELD_X0, FIELD_X0 + FIELD_SIZE], y in [FIELD_Y0, FIELD_Y0 + FIELD_SIZE]
of a "field frame". --start-x/--start-y/--start-yaw give the robot's pose in
that frame where it stands now (default (4.5, 0.5), facing -x = 180 deg); at
startup this is tied to the current /odometry/filtered pose, so the fence is
fixed in the odom frame. Place the robot at that pose, with +x (lidar 0 deg)
pointing the given way. Some field walls may be missing: the lidar then sees
open space beyond the field, and only the fence keeps the robot inside.

Routine: spin 360 deg at the start, then up to MAX_LEGS legs: pick the most
open direction (target <= LEG_MAX m, the whole straight path at least
FENCE_MARGIN m inside the field edge, away from points already visited), turn
to face it, drive straight, spin 360 deg. Finally retrace the legs back to the
start (loop closure).

Safety (any one stops the routine and the robot):
  front sector (+-40 deg) < FRONT_STOP, anything else < SIDE_STOP,
  lidar/odom/gyro stale, wheels not turning when commanded, another /cmd_vel
  publisher, per-motion timeout, slam_toolbox map->odom TF missing,
  EKF pose closer than FENCE_STOP m to the field edge ('left field fence').
The lidar plane is ~0.35 m high: obstacles lower than that are invisible.
The fence lives in the odom frame: odometry drift moves it relative to the real
field (EKF drift is small over a few metres, but it is not corrected by SLAM).

Changes 2026-10-17 (untested on the robot; only py_compile + a stubbed --check run):
  - Circular GEOFENCE (2.5 m around the start) replaced by the rectangular field
    fence above. New CLI args --start-x/--start-y/--start-yaw (deg) and --margin.
    --check prints the field and fence corners in field and odom coordinates.
  - plan_leg(): a direction is valid only if every point of the straight path,
    sampled every PATH_STEP m, stays FENCE_MARGIN m inside the field edge.
  - drive(): live fence check, Abort('left field fence') when the EKF pose is
    closer than FENCE_STOP m to the field edge. go_to() (retrace) refuses a path
    that crosses that line.
  - Ctrl-C: rclpy's own SIGINT handler is disabled (it shuts the ROS context down,
    so the zero /cmd_vel in `finally` could not be published). Ctrl-C now raises
    KeyboardInterrupt only; the final stop ignores further Ctrl-C and publishes
    zero velocity STOP_REPEAT times, catching KeyboardInterrupt around each send.
"""
import argparse
import math
import signal
import sys
import threading
import time

import rclpy
import rclpy.executors
import rclpy.time
import rclpy.utilities
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from ired_msgs.msg import MotorData
import tf2_ros

SPEED = 0.10            # m/s
TURN = 0.30             # rad/s
TURN_SLOW = 0.20
LEG_MAX = 1.0           # m per leg
LEG_MIN = 0.30          # skip directions shorter than this
KEEP = 0.75             # m: plan to stop at least this far from the first obstacle ahead
MAX_LEGS = 4
FIELD_X0 = 0.0          # field frame: x in [FIELD_X0, FIELD_X0 + FIELD_SIZE]
FIELD_Y0 = 0.0          #              y in [FIELD_Y0, FIELD_Y0 + FIELD_SIZE]
FIELD_SIZE = 5.0        # m
FENCE_MARGIN = 0.45     # m: planned paths stay this far inside the field edge (robot body)
FENCE_STOP = 0.20       # m: abort while driving if the pose gets this close to the field edge
PATH_STEP = 0.1         # m: sample spacing along a candidate path
START = (4.5, 0.5, 180.0)   # default start pose in the field frame (x m, y m, yaw deg)
STOP_REPEAT = 10        # zero /cmd_vel messages sent by the final stop
VISITED_SEP = 0.6       # m: new target must be this far from every visited point
FRONT_STOP = 0.45
SIDE_STOP = 0.30
CLEAR_TO_SPIN = 0.45
CORRIDOR = math.radians(20)   # half-width of the beam cone checked along a candidate direction
FRONT_HALF = math.radians(40)


class Explorer(Node):
    def __init__(self):
        super().__init__('explore_map')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan = None
        self.scan_t = 0.0
        self.pose = None          # (x, y, yaw) from /odometry/filtered
        self.pose_t = 0.0
        self.fb = [0.0] * 4
        self.gyro_yaw = 0.0
        self.imu_stamp = None
        self.imu_t = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 50)

    def on_scan(self, m):
        self.scan, self.scan_t = m, time.monotonic()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.pose_t = time.monotonic()

    def on_motor(self, m):
        self.fb = list(m.speed_fb)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_stamp is not None:
            self.gyro_yaw += m.angular_velocity.z * (t - self.imu_stamp)
        self.imu_stamp = t
        self.imu_t = time.monotonic()

    def send(self, vx=0.0, wz=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = vx
        msg.twist.angular.z = wz
        self.pub.publish(msg)

    def stop(self, repeat=5, reraise=True):
        """Publish zero velocity `repeat` times; a Ctrl-C or a publish error skips one send, not the rest.
        A Ctrl-C is re-raised (if `reraise`) once all zeros are out, so it still ends the routine."""
        sent = 0
        interrupted = False
        for _ in range(repeat):
            try:
                self.send()
                sent += 1
                time.sleep(0.03)
            except KeyboardInterrupt:
                interrupted = True
            except Exception as e:  # e.g. ROS context already shut down
                print(f'  stop: publish failed: {e}', flush=True)
        if interrupted and reraise:
            raise KeyboardInterrupt
        return sent

    def others(self):
        return sum(1 for i in self.get_publishers_info_by_topic('/cmd_vel') if i.node_name != 'explore_map')

    def has_map_tf(self):
        return self.tf_buffer.can_transform('map', 'odom', rclpy.time.Time())


def beams(scan):
    for i, r in enumerate(scan.ranges):
        if scan.range_min < r < scan.range_max and math.isfinite(r):
            yield math.remainder(scan.angle_min + i * scan.angle_increment, 2 * math.pi), r


def sector_min(scan):
    front = side = float('inf')
    for t, r in beams(scan):
        if abs(t) <= FRONT_HALF:
            front = min(front, r)
        else:
            side = min(side, r)
    return front, side


def closest(scan):
    """(range, angle_deg) of the closest valid return, for safety-stop messages."""
    best = (float('inf'), 0.0)
    for t, r in beams(scan):
        if r < best[0]:
            best = (r, math.degrees(t))
    return best


def free_along(scan, direction):
    """Closest return within +-CORRIDOR of a body-frame direction (lidar is at the robot center)."""
    best = scan.range_max
    for t, r in beams(scan):
        if abs(math.remainder(t - direction, 2 * math.pi)) <= CORRIDOR:
            best = min(best, r)
    return best


class Fence:
    """The field square in the field frame, tied to odom by one pose seen in both frames."""

    def __init__(self, start_field, start_odom):
        self.fx, self.fy, fyaw = start_field
        self.ox, self.oy, oyaw = start_odom
        rot = oyaw - fyaw             # field frame -> odom frame rotation
        self.c, self.s = math.cos(rot), math.sin(rot)

    def to_odom(self, fx, fy):
        dx, dy = fx - self.fx, fy - self.fy
        return self.ox + self.c * dx - self.s * dy, self.oy + self.s * dx + self.c * dy

    def to_field(self, x, y):
        dx, dy = x - self.ox, y - self.oy
        return self.fx + self.c * dx + self.s * dy, self.fy - self.s * dx + self.c * dy

    def clearance(self, x, y):
        """Distance (m) from an odom-frame point to the nearest field edge; negative outside."""
        fx, fy = self.to_field(x, y)
        return min(fx - FIELD_X0, FIELD_X0 + FIELD_SIZE - fx, fy - FIELD_Y0, FIELD_Y0 + FIELD_SIZE - fy)

    def path_inside(self, x, y, a, dist, margin):
        """True if the straight odom-frame path from (x, y) along heading `a` for `dist` m keeps
        `margin` m from the field edge, sampled every PATH_STEP m (the start point is not tested,
        so a robot that drifted slightly past the margin can still drive back in)."""
        steps = max(1, math.ceil(dist / PATH_STEP))
        return all(self.clearance(x + dist * k / steps * math.cos(a), y + dist * k / steps * math.sin(a)) >= margin
                   for k in range(1, steps + 1))

    def corners(self, margin):
        """[(field xy, odom xy)] of the field square shrunk by `margin`, counter-clockwise."""
        lo_x, hi_x = FIELD_X0 + margin, FIELD_X0 + FIELD_SIZE - margin
        lo_y, hi_y = FIELD_Y0 + margin, FIELD_Y0 + FIELD_SIZE - margin
        return [((cx, cy), self.to_odom(cx, cy)) for cx, cy in ((lo_x, lo_y), (hi_x, lo_y), (hi_x, hi_y), (lo_x, hi_y))]


class Abort(Exception):
    pass


def watchdog(n, t_start, timeout, commanded):
    now = time.monotonic()
    if now - n.scan_t > 0.6:
        raise Abort('lidar stale')
    if now - n.pose_t > 0.5:
        raise Abort('odometry stale')
    if now - n.imu_t > 0.5:
        raise Abort('gyro stale')
    if commanded and now - t_start > 2.0 and all(abs(v) < 0.5 for v in n.fb):
        raise Abort('wheels not turning (motor power?)')
    if n.others():
        raise Abort('another /cmd_vel publisher')
    if now - t_start > timeout:
        raise Abort('timeout')


def turn(n, angle):
    """Rotate in place by `angle` rad (gyro closed loop)."""
    if abs(angle) < math.radians(3):
        return
    _, side = sector_min(n.scan)
    front, _ = sector_min(n.scan)
    if min(front, side) < CLEAR_TO_SPIN:
        raise Abort(f'not enough room to turn ({min(front, side):.2f} m)')
    start = n.gyro_yaw
    sign = 1.0 if angle > 0 else -1.0
    t0 = time.monotonic()
    while True:
        remaining = abs(angle) - sign * (n.gyro_yaw - start)
        if remaining <= math.radians(1.5):
            break
        n.send(wz=sign * (TURN_SLOW if remaining < math.radians(15) else TURN))
        time.sleep(0.05)
        front, side = sector_min(n.scan)
        if min(front, side) < SIDE_STOP:
            r, a = closest(n.scan)
            raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg (body frame) while turning')
        watchdog(n, t0, abs(angle) / TURN_SLOW * 2 + 3, True)
    n.stop()
    time.sleep(0.8)


def spin360(n):
    for _ in range(4):
        turn(n, math.radians(90))
        time.sleep(0.7)  # let slam_toolbox take a scan at each heading


def drive(n, dist, fence):
    """Drive straight forward `dist` m holding heading (EKF yaw)."""
    x0, y0, yaw0 = n.pose
    t0 = time.monotonic()
    while True:
        x, y, yaw = n.pose
        if fence.clearance(x, y) < FENCE_STOP:
            raise Abort(f'left field fence ({fence.clearance(x, y):.2f} m to the field edge, '
                        f'field pose {fence.to_field(x, y)[0]:.2f}, {fence.to_field(x, y)[1]:.2f})')
        if math.hypot(x - x0, y - y0) >= dist:
            break
        err = math.remainder(yaw - yaw0, 2 * math.pi)
        n.send(vx=SPEED, wz=max(-0.2, min(0.2, -1.5 * err)))
        time.sleep(0.05)
        front, side = sector_min(n.scan)
        if front < FRONT_STOP or side < SIDE_STOP:
            r, a = closest(n.scan)
            raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg (body frame) while driving')
        watchdog(n, t0, dist / SPEED * 2.5 + 3, True)
    n.stop()
    time.sleep(0.8)


def plan_leg(n, fence, visited, margin=FENCE_MARGIN):
    """Best (body-frame direction, distance, world target) or None."""
    x, y, yaw = n.pose
    best = None
    for k in range(36):
        d_body = math.remainder(math.radians(k * 10), 2 * math.pi)
        dist = min(LEG_MAX, free_along(n.scan, d_body) - KEEP)
        if dist < LEG_MIN:
            continue
        a = yaw + d_body
        tx, ty = x + dist * math.cos(a), y + dist * math.sin(a)
        if not fence.path_inside(x, y, a, dist, margin):
            continue  # also rejects 'open space' seen through a missing field wall
        if min(math.hypot(tx - vx, ty - vy) for vx, vy in visited) < VISITED_SEP:
            continue
        # prefer long legs that go somewhere new
        score = dist + 0.5 * min(math.hypot(tx - vx, ty - vy) for vx, vy in visited)
        if best is None or score > best[0]:
            best = (score, d_body, dist, (tx, ty))
    return best[1:] if best else None


def go_to(n, target, fence):
    x, y, yaw = n.pose
    a = math.atan2(target[1] - y, target[0] - x)
    dist = math.hypot(target[0] - x, target[1] - y)
    if not fence.path_inside(x, y, a, dist, FENCE_STOP):
        raise Abort('path back crosses the field fence')
    turn(n, math.remainder(a - yaw, 2 * math.pi))
    front, _ = sector_min(n.scan)
    if front - KEEP < dist - 0.05:
        raise Abort(f'path back blocked ({front:.2f} m free, need {dist + KEEP:.2f})')
    drive(n, dist, fence)


def final_stop(n):
    """Zero /cmd_vel STOP_REPEAT times with Ctrl-C ignored, so a second Ctrl-C cannot cut it short."""
    while True:  # a Ctrl-C can land before SIGINT is ignored: retry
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
    ap = argparse.ArgumentParser(description='Guarded slam_toolbox exploration inside a field fence. MOVES THE ROBOT.')
    ap.add_argument('--check', action='store_true', help='checks, fence and first planned leg only, no motion')
    ap.add_argument('--start-x', type=float, default=START[0], help='robot x in the field frame now (m)')
    ap.add_argument('--start-y', type=float, default=START[1], help='robot y in the field frame now (m)')
    ap.add_argument('--start-yaw', type=float, default=START[2], help='robot heading in the field frame now (deg, 0 = +x)')
    ap.add_argument('--margin', type=float, default=FENCE_MARGIN, help='planned paths stay this far inside the field edge (m)')
    args = ap.parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    check_only = args.check
    start_field = (args.start_x, args.start_y, math.radians(args.start_yaw))
    # No rclpy SIGINT handler: it shuts the context down, and then the final zero /cmd_vel cannot be published.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Explorer()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    status = 'ok'
    try:
        t0 = time.monotonic()
        while (n.scan is None or n.pose is None or n.imu_stamp is None) and time.monotonic() - t0 < 15:
            time.sleep(0.2)
        time.sleep(2.0)  # TF buffer
        ok = True

        def check(cond, label, detail=''):
            nonlocal ok
            ok &= bool(cond)
            print(f'  [{"PASS" if cond else "FAIL"}] {label:26s} {detail}', flush=True)

        print('== Checks (no motion)')
        check(n.scan is not None and n.pose is not None and n.imu_stamp is not None, 'lidar, odometry, gyro alive')
        check(n.others() == 0, 'no other /cmd_vel publisher', f'{n.others()}')
        check(all(abs(v) < 0.5 for v in n.fb), 'wheels stopped', f'{n.fb}')
        check(n.has_map_tf(), 'slam_toolbox map->odom TF')
        if n.scan is not None:
            front, side = sector_min(n.scan)
            check(min(front, side) >= CLEAR_TO_SPIN, 'room to spin in place', f'closest {min(front, side):.2f} m')
        check(0 < args.margin < FIELD_SIZE / 2 and args.margin > FENCE_STOP, 'fence margin', f'{args.margin:.2f} m '
              f'(live stop at {FENCE_STOP:.2f} m)')
        fence = None
        if n.pose is not None:
            fence = Fence(start_field, n.pose)
            x, y, yaw = n.pose
            print(f'  [INFO] start: field ({args.start_x:.2f}, {args.start_y:.2f}, {args.start_yaw:+.0f} deg) = '
                  f'odom ({x:.2f}, {y:.2f}, {math.degrees(yaw):+.0f} deg)')
            for label, m in (('field', 0.0), ('fence', args.margin)):
                print(f'  [INFO] {label} corners (field -> odom): ' + '  '.join(
                    f'({f[0]:.2f},{f[1]:.2f})->({o[0]:.2f},{o[1]:.2f})' for f, o in fence.corners(m)))
            check(fence.clearance(x, y) >= args.margin, 'start inside fence',
                  f'{fence.clearance(x, y):.2f} m to the field edge')
        if not ok:
            status = 'checks failed, not moving'
            return
        start = n.pose[:2]
        leg = plan_leg(n, fence, [start], args.margin)
        if leg:
            tf = fence.to_field(*leg[2])
            print(f'  [INFO] first leg: {math.degrees(leg[0]):+.0f} deg, {leg[1]:.2f} m -> field ({tf[0]:.2f}, {tf[1]:.2f})')
        else:
            print('  [INFO] first leg: none (no open direction inside the fence)')
        if check_only:
            status = 'check only'
            return

        visited = [start]
        print('-> spin 360 at start', flush=True)
        spin360(n)
        for i in range(MAX_LEGS):
            leg = plan_leg(n, fence, visited, args.margin)
            if leg is None:
                print('-> no new open direction, stop exploring', flush=True)
                break
            d_body, dist, target = leg
            print(f'-> leg {i + 1}: turn {math.degrees(d_body):+.0f} deg, drive {dist:.2f} m', flush=True)
            turn(n, d_body)
            drive(n, dist, fence)
            visited.append(n.pose[:2])
            spin360(n)
            if not n.has_map_tf():
                raise Abort('lost map->odom TF')
        print('-> retracing to start', flush=True)
        for p in reversed(visited[:-1]):
            go_to(n, p, fence)
        x, y, _ = n.pose
        print(f'-> back at start, odom offset {math.hypot(x - start[0], y - start[1]) * 100:.1f} cm', flush=True)
    except Abort as e:
        status = f'SAFETY STOP: {e}'
    except KeyboardInterrupt:
        status = 'interrupted (Ctrl-C)'
    finally:
        sent = final_stop(n)
        print(f'== {status} (zero /cmd_vel sent {sent}x)', flush=True)
        ex.shutdown()
        th.join(timeout=2)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
