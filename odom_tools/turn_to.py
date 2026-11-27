#!/usr/bin/env python3
"""Turn the robot in place by a relative angle, closed loop on the gyro.

  python3 turn_to.py 66            # +66 deg = CCW (left)
  python3 turn_to.py -30 --check   # clearance/state checks only, no motion

Before moving: topics alive, no other /cmd_vel publisher, wheels stopped,
nothing within CLEAR m all around (rotating in place sweeps a circle).
While turning, stops on: obstacle within STOP m, gyro or lidar stale,
wheels not turning, another /cmd_vel publisher, timeout.
"""
import math
import sys
import threading
import time

import rclpy
import rclpy.executors
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import LaserScan, Imu
from ired_msgs.msg import MotorData

FAST, SLOW = 0.30, 0.20    # rad/s; SLOW for the last SLOW_ZONE
SLOW_ZONE = math.radians(15)
LEAD = math.radians(1.5)   # stop early to absorb ~0.1 s pipeline latency
CLEAR = 0.45               # m, required free radius before turning
STOP = 0.35                # m, emergency stop radius while turning


class Turn(Node):
    def __init__(self):
        super().__init__('turn_to')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.yaw = 0.0          # integrated gyro since start
        self.imu_t = None
        self.imu_n = 0
        self.scan = None
        self.scan_t = 0.0
        self.fb = None
        self.create_subscription(Imu, '/ired/imu/data', self.on_imu, 50)
        self.create_subscription(LaserScan, '/scan_filtered', self.on_scan, qos_profile_sensor_data)
        self.create_subscription(MotorData, '/ired/motor/data', self.on_motor, 20)

    def on_imu(self, m):
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if self.imu_t is not None:
            self.yaw += m.angular_velocity.z * (t - self.imu_t)
        self.imu_t = t
        self.imu_mono = time.monotonic()
        self.imu_n += 1

    def on_scan(self, m):
        self.scan, self.scan_t = m, time.monotonic()

    def on_motor(self, m):
        self.fb = list(m.speed_fb)

    def min_range(self):
        s = self.scan
        rs = [r for r in s.ranges if s.range_min < r < s.range_max and math.isfinite(r)]
        return min(rs) if rs else float('inf')

    def send(self, wz):
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.angular.z = wz
        self.pub.publish(msg)

    def others(self):
        return sum(1 for i in self.get_publishers_info_by_topic('/cmd_vel') if i.node_name != 'turn_to')


def main():
    target = math.radians(float(sys.argv[1]))
    check_only = '--check' in sys.argv
    rclpy.init()
    n = Turn()
    ex = rclpy.executors.SingleThreadedExecutor()
    ex.add_node(n)
    th = threading.Thread(target=ex.spin, daemon=True)
    th.start()
    reason = 'not started'
    try:
        t0 = time.monotonic()
        while (n.imu_n < 5 or n.scan is None or n.fb is None) and time.monotonic() - t0 < 15:
            time.sleep(0.1)
        ok = True

        def check(cond, label, detail):
            nonlocal ok
            ok &= bool(cond)
            print(f'  [{"PASS" if cond else "FAIL"}] {label:24s} {detail}')

        print(f'== Turn {math.degrees(target):+.1f} deg: checks (no motion yet)')
        check(n.imu_n >= 5, 'gyro alive', f'{n.imu_n} msgs')
        check(n.scan is not None, 'lidar alive', '')
        check(n.fb is not None and all(abs(v) < 0.5 for v in n.fb), 'wheels stopped', f'{n.fb}')
        check(n.others() == 0, 'no other /cmd_vel pub', f'{n.others()}')
        if n.scan is not None:
            mr = n.min_range()
            check(mr >= CLEAR, 'clear all around', f'closest {mr:.2f} m (need >= {CLEAR})')
        if not ok or check_only:
            reason = 'checks failed, not moving' if not ok else 'check only'
            return

        n.yaw = 0.0
        sign = 1.0 if target > 0 else -1.0
        start = time.monotonic()
        reason = 'target reached'
        while True:
            remaining = abs(target) - sign * n.yaw
            if remaining <= LEAD:
                break
            n.send(sign * (SLOW if remaining < SLOW_ZONE else FAST))
            time.sleep(0.05)
            now = time.monotonic()
            if n.min_range() < STOP:
                reason = f'SAFETY obstacle {n.min_range():.2f} m'
                break
            if now - n.imu_mono > 0.5:
                reason = 'SAFETY gyro stale'
                break
            if now - n.scan_t > 0.6:
                reason = 'SAFETY lidar stale'
                break
            if now - start > 2.0 and all(abs(v) < 0.5 for v in n.fb):
                reason = 'SAFETY wheels not turning'
                break
            if n.others():
                reason = 'SAFETY another /cmd_vel publisher'
                break
            if now - start > abs(target) / SLOW * 2 + 3:
                reason = 'SAFETY timeout'
                break
    finally:
        for _ in range(5):
            n.send(0.0)
            time.sleep(0.03)
        time.sleep(1.0)  # let it settle, keep integrating
        print(f'  stop: {reason}')
        if reason not in ('not started', 'check only', 'checks failed, not moving'):
            print(f'  turned {math.degrees(n.yaw):+.1f} deg by gyro (target {math.degrees(target):+.1f})')
        ex.shutdown()
        th.join(timeout=2)
        n.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
