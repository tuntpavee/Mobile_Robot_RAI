#!/usr/bin/env python3
"""One guarded move at a time, for remote "teleop" mapping. !! fwd/turn MOVE THE ROBOT !!

Start bringup and a SLAM (Cartographer slam.launch.xml or slam_toolbox) first.

  python3 guided_drive.py status        # NO motion: clearance per sector, map pose, map snapshot
  python3 guided_drive.py fwd 0.3       # drive 0.3 m forward (negative = backward), max MOVE_MAX
  python3 guided_drive.py turn -45      # turn in place, deg, + = CCW/left

Distance is measured on the SLAM pose (TF map -> base_footprint), not on wheel
odometry: the wheels slip on the competition field surface (2026-10-20: odometry
0.49 m, real ~0.18 m). Speed ramps up/down (ACCEL) to limit slip.

Safety (any one stops the move):
  beams within +-40 deg of the travel direction < FRONT_STOP, anything else < SIDE_STOP
  (while turning: anything < SIDE_STOP), lidar/odom/gyro/SLAM stale, wheels not
  turning when commanded, another /cmd_vel publisher, timeout, wheel odometry running
  ahead of the SLAM pose (slip). A fwd that the lidar says cannot fit is refused.
  The final stop sends zero /cmd_vel STOP_REPEAT times with Ctrl-C ignored.
The lidar plane is ~0.35 m high: lower obstacles are invisible. There is no field
fence here: the operator (or agent) checks the map before every move.
Written 2026-10-20; reuses explore_map.py's watchdog and stop patterns.
"""
import json
import math
import signal
import sys
import threading
import time

import rclpy
import rclpy.executors
import rclpy.time
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan, Imu
from ired_msgs.msg import MotorData
import tf2_ros

SPEED = 0.06            # m/s cruise
SPEED_MIN = 0.025       # m/s at the start/end of the ramp
ACCEL = 0.06            # m/s^2
TURN = 0.25             # rad/s
TURN_SLOW = 0.12
TURN_TOL = math.radians(3)
MOVE_MAX = 0.5          # m per fwd command
FRONT_STOP = 0.45
SIDE_STOP = 0.30
CLEAR_TO_SPIN = 0.40
CORRIDOR = math.radians(20)
FRONT_HALF = math.radians(40)
SLIP_RATIO = 1.5        # abort if odom progress > SLIP_RATIO * slam progress + SLIP_ABS
SLIP_ABS = 0.10
STOP_REPEAT = 10
SNAP = '/tmp/guided_snap.json'


class Driver(Node):
    def __init__(self):
        super().__init__('guided_drive')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.scan = None
        self.scan_t = 0.0
        self.odom = None          # (x, y, yaw) from /odometry/filtered
        self.odom_t = 0.0
        self.fb = [0.0] * 4
        self.gyro_yaw = 0.0
        self.imu_stamp = None
        self.imu_t = 0.0
        self.grid = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Odometry, '/odometry/filtered', self.on_odom, 20)
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 50)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, 1)

    def on_scan(self, m):
        self.scan, self.scan_t = m, time.monotonic()

    def on_odom(self, m):
        q = m.pose.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.odom = (m.pose.pose.position.x, m.pose.pose.position.y, yaw)
        self.odom_t = time.monotonic()

    def on_motor(self, m):
        self.fb = list(m.speed_fb)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_stamp is not None:
            self.gyro_yaw += m.angular_velocity.z * (t - self.imu_stamp)
        self.imu_stamp = t
        self.imu_t = time.monotonic()

    def on_map(self, m):
        self.grid = m

    def slam_pose(self):
        """(x, y, yaw) of base_footprint in the map frame, or None."""
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_footprint', rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        return (t.transform.translation.x, t.transform.translation.y, yaw)

    def send(self, vx=0.0, wz=0.0):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.linear.x = vx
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
            except Exception as e:  # e.g. ROS context already shut down
                print(f'  stop: publish failed: {e}', flush=True)
        if interrupted and reraise:
            raise KeyboardInterrupt
        return sent

    def others(self):
        return sum(1 for i in self.get_publishers_info_by_topic('/cmd_vel') if i.node_name != 'guided_drive')


def beams(scan):
    for i, r in enumerate(scan.ranges):
        if scan.range_min < r < scan.range_max and math.isfinite(r):
            yield math.remainder(scan.angle_min + i * scan.angle_increment, 2 * math.pi), r


def split_min(scan, direction):
    """(closest within +-FRONT_HALF of `direction`, closest elsewhere)."""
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
    if now - n.odom_t > 0.5:
        raise Abort('odometry stale')
    if now - n.imu_t > 0.5:
        raise Abort('gyro stale')
    if n.slam_pose() is None:
        raise Abort('SLAM map->base_footprint TF missing')
    if commanded and now - t_start > 2.5 and all(abs(v) < 0.5 for v in n.fb):
        raise Abort('wheels not turning (motor power?)')
    if n.others():
        raise Abort('another /cmd_vel publisher')
    if now - t_start > timeout:
        raise Abort('timeout')


def turn(n, angle):
    """Rotate in place by `angle` rad on the gyro, with up to 2 correction passes."""
    front, rest = split_min(n.scan, 0.0)
    if min(front, rest) < CLEAR_TO_SPIN:
        r, a = closest(n.scan)
        raise Abort(f'not enough room to turn ({r:.2f} m at {a:+.0f} deg)')
    target = n.gyro_yaw + angle
    for attempt in range(3):
        err = target - n.gyro_yaw
        if abs(err) <= TURN_TOL:
            break
        sign = 1.0 if err > 0 else -1.0
        t0 = time.monotonic()
        while True:
            remaining = sign * (target - n.gyro_yaw)
            if remaining <= math.radians(1.0):
                break
            w = TURN if remaining > math.radians(20) else TURN_SLOW
            w = min(w, TURN_SLOW + (time.monotonic() - t0) * 0.5)  # ramp up
            n.send(wz=sign * w)
            time.sleep(0.05)
            _, rest = split_min(n.scan, 0.0)
            front, _ = split_min(n.scan, 0.0)
            if min(front, rest) < SIDE_STOP:
                r, a = closest(n.scan)
                raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg while turning')
            watchdog(n, t0, abs(err) / TURN_SLOW * 2 + 4, True)
        n.stop()
        time.sleep(1.0)  # let it coast, then measure and correct
    print(f'  turned {math.degrees(angle - (target - n.gyro_yaw)):+.1f} deg (asked {math.degrees(angle):+.1f})', flush=True)


def drive(n, dist):
    """Straight forward (dist > 0) or backward, distance on the SLAM pose, speed ramped."""
    direction = 0.0 if dist > 0 else math.pi
    sign = 1.0 if dist > 0 else -1.0
    dist = abs(dist)
    room = free_along(n.scan, direction) - FRONT_STOP
    if room < dist:
        raise Abort(f'refused: only {max(room, 0):.2f} m free {"ahead" if sign > 0 else "behind"} '
                    f'(closest {free_along(n.scan, direction):.2f} m), asked {dist:.2f}')
    sx, sy, syaw = n.slam_pose()
    ox, oy, oyaw = n.odom
    gyro0 = n.gyro_yaw
    t0 = time.monotonic()
    while True:
        x, y, _ = n.slam_pose()
        done = math.hypot(x - sx, y - sy)
        odone = math.hypot(n.odom[0] - ox, n.odom[1] - oy)
        if done >= dist - 0.01:
            break
        if odone > SLIP_RATIO * done + SLIP_ABS:
            raise Abort(f'wheel slip: odometry {odone:.2f} m vs SLAM {done:.2f} m')
        el = time.monotonic() - t0
        v = min(SPEED, SPEED_MIN + ACCEL * el, SPEED_MIN + math.sqrt(2 * ACCEL * max(0.0, dist - done)))
        err = math.remainder(n.gyro_yaw - gyro0, 2 * math.pi)
        n.send(vx=sign * v, wz=max(-0.15, min(0.15, -1.5 * err)))
        time.sleep(0.05)
        ahead, rest = split_min(n.scan, direction)
        if ahead < FRONT_STOP or rest < SIDE_STOP:
            r, a = closest(n.scan)
            raise Abort(f'obstacle {r:.2f} m at {a:+.1f} deg while driving')
        watchdog(n, t0, dist / SPEED_MIN * 1.5 + 4, True)
    n.stop()
    time.sleep(0.8)
    x, y, _ = n.slam_pose()
    print(f'  drove SLAM {math.hypot(x - sx, y - sy):.2f} m, odometry {math.hypot(n.odom[0] - ox, n.odom[1] - oy):.2f} m '
          f'(asked {dist:.2f})', flush=True)


def report(n):
    p = n.slam_pose()
    if p:
        print(f'  SLAM pose: x {p[0]:+.2f}  y {p[1]:+.2f}  yaw {math.degrees(p[2]):+.0f} deg (map frame)')
    print('  clearance (deg body, + = left): ' + '  '.join(
        f'{d:+d}:{free_along(n.scan, math.radians(d)):.2f}' for d in range(-180, 180, 30)), flush=True)
    r, a = closest(n.scan)
    print(f'  closest {r:.2f} m at {a:+.0f} deg', flush=True)
    g = n.grid
    if g is not None and p is not None:
        cells = list(g.data)
        known = sum(1 for c in cells if c >= 0)
        print(f'  map {g.info.width}x{g.info.height} @ {g.info.resolution:.2f} m, known {known * g.info.resolution ** 2:.1f} m^2', flush=True)
        o = g.info.origin.position
        with open(SNAP, 'w') as f:
            json.dump({'w': g.info.width, 'h': g.info.height, 'res': g.info.resolution, 'ox': o.x, 'oy': o.y,
                       'data': cells, 'pose': p,
                       'scan': [[p[0] + r * math.cos(p[2] + t), p[1] + r * math.sin(p[2] + t)] for t, r in beams(n.scan)]}, f)


def final_stop(n):
    """Zero /cmd_vel STOP_REPEAT times with Ctrl-C ignored, so a second Ctrl-C cannot cut it short."""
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
    if len(sys.argv) < 2 or sys.argv[1] not in ('status', 'fwd', 'turn') or (sys.argv[1] != 'status' and len(sys.argv) < 3):
        print(__doc__)
        sys.exit(1)
    cmd = sys.argv[1]
    val = float(sys.argv[2]) if cmd != 'status' else 0.0
    if cmd == 'fwd' and abs(val) > MOVE_MAX:
        print(f'fwd is limited to {MOVE_MAX} m per command')
        sys.exit(1)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    n = Driver()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    status = 'ok'
    moved = False
    try:
        t0 = time.monotonic()
        while (n.scan is None or n.odom is None or n.imu_stamp is None or n.slam_pose() is None) \
                and time.monotonic() - t0 < 10:
            time.sleep(0.1)
        t1 = time.monotonic()
        while n.grid is None and time.monotonic() - t1 < 2.5:
            time.sleep(0.1)
        if n.scan is None or n.odom is None or n.imu_stamp is None:
            raise Abort('lidar/odometry/gyro not received')
        if n.slam_pose() is None:
            raise Abort('no SLAM map->base_footprint TF (is the SLAM running?)')
        if n.others():
            raise Abort('another /cmd_vel publisher')
        if cmd == 'fwd':
            moved = True
            drive(n, val)
        elif cmd == 'turn':
            moved = True
            turn(n, math.radians(val))
        report(n)
    except Abort as e:
        status = f'SAFETY STOP: {e}'
        try:
            report(n)
        except Exception:
            pass
    except KeyboardInterrupt:
        status = 'interrupted (Ctrl-C)'
    finally:
        sent = final_stop(n) if moved else 0
        print(f'== {cmd} {sys.argv[2] if len(sys.argv) > 2 else ""}: {status}' + (f' (zero /cmd_vel sent {sent}x)' if moved else ''), flush=True)
        ex.shutdown()
        th.join(timeout=2)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
