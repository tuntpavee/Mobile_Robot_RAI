#!/usr/bin/env python3
"""Per-motor speed check, ROBOT LIFTED (wheels off the ground).

A pure rotation command (/cmd_vel wz) gives all four motors the SAME setpoint (IK: R*w*k on every wheel), so
any difference between motors comes from below the software: controller board loop, driver, motor, gearbox
or encoder. Steps through +-10/20/30 RPM, holds each 4 s, records /ired/motor/data, and prints per motor the
steady feedback / setpoint ratio and ripple.

How to read it:
  - fb/sp of M2 like the others, but M2's wheel visibly spins faster  -> M2's ENCODER reads low (encoder
    pulses lost / different encoder or gearbox ratio): the board speeds the motor up until the low reading
    matches the setpoint. Confirm with a hand count (--count): a tape mark, count turns in 30 s.
  - fb/sp of M2 clearly above the others or above 1  -> M2's speed LOOP (board channel / driver) overshoots.
  - fb noisy / jumping only on M2  -> encoder wiring or connector.

  motor_check.py check            no motion: latest motor data + who publishes /cmd_vel
  motor_check.py run [--max 30]   SPINS THE WHEELS. Aborts if the gyro sees the robot turning (not lifted).
  motor_check.py count --rpm 20 --secs 30   SPINS THE WHEELS at one speed for a hand count of turns.
"""
import argparse
import json
import math
import os
import subprocess
import threading
import time

import rclpy
from geometry_msgs.msg import TwistStamped
from ired_msgs.msg import MotorData
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu

R = 0.203                  # centre-to-wheel, m (wheel_seperation / 2)
MPS_TO_RPM = 152.9506644907
NAMES = ['M1 FL', 'M2 FR', 'M3 RL', 'M4 RR']
LIFT_GYRO = 0.15           # rad/s: more than this while commanding -> the robot is turning on the floor


class Node:
    def __init__(self):
        self.n = rclpy.create_node('motor_check')
        self.lock = threading.Lock()
        self.rows = []         # (t, sp[4], fb[4])
        self.gz = 0.0
        self.n.create_subscription(MotorData, '/ired/motor/data', self._md, 20)
        self.n.create_subscription(Imu, '/ired/imu/data', lambda m: setattr(self, 'gz', m.angular_velocity.z), 20)
        self.pub = self.n.create_publisher(TwistStamped, '/cmd_vel', 10)
        ex = SingleThreadedExecutor()
        ex.add_node(self.n)
        threading.Thread(target=ex.spin, daemon=True).start()

    def _md(self, m):
        with self.lock:
            self.rows.append((time.time(), list(m.speed_sp), list(m.speed_fb)))

    def send(self, wz):
        msg = TwistStamped()
        msg.header.stamp = self.n.get_clock().now().to_msg()
        msg.header.frame_id = 'base_link'
        msg.twist.angular.z = wz
        self.pub.publish(msg)

    def zero(self):
        for _ in range(10):
            self.send(0.0)
            time.sleep(0.05)

    def hold(self, rpm, secs, abort):
        wz = rpm / (MPS_TO_RPM * R)
        t0 = time.time()
        while time.time() - t0 < secs:
            if abort.get('flag'):
                return False
            self.send(wz)
            if time.time() - t0 > 1.0 and abs(self.gz) > LIFT_GYRO:
                abort.update(flag=True, why=f'gyro {self.gz:+.2f} rad/s: the robot is turning, NOT lifted')
                return False
            time.sleep(0.1)
        return True

    def window(self, t_from, t_to):
        with self.lock:
            return [r for r in self.rows if t_from <= r[0] <= t_to]


def stats(rows):
    out = []
    for k in range(4):
        sp = [r[1][k] for r in rows]
        fb = [r[2][k] for r in rows]
        msp = sum(sp) / len(sp)
        mfb = sum(fb) / len(fb)
        sd = math.sqrt(sum((v - mfb) ** 2 for v in fb) / len(fb))
        out.append({'sp': round(msp, 2), 'fb': round(mfb, 2), 'ratio': round(mfb / msp, 3) if abs(msp) > 1e-6 else None,
                    'ripple': round(sd, 2), 'min': round(min(fb), 2), 'max': round(max(fb), 2)})
    return out


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['check', 'run', 'count'])
    p.add_argument('--max', type=float, default=30.0, help='largest step, RPM (run)')
    p.add_argument('--rpm', type=float, default=20.0, help='speed for count')
    p.add_argument('--secs', type=float, default=30.0, help='duration for count')
    a = p.parse_args()
    rclpy.init()
    nd = Node()
    time.sleep(1.5)
    rows = nd.window(time.time() - 1.5, time.time())
    if not rows:
        print('no /ired/motor/data: is bringup running?')
        rclpy.shutdown()
        return
    last = rows[-1]
    print('motor data now:  ' + '   '.join(f'{NAMES[k]} sp {last[1][k]:+.1f} fb {last[2][k]:+.1f}' for k in range(4)))
    pubs = subprocess.run(['ros2', 'topic', 'info', '/cmd_vel', '-v'], capture_output=True, text=True, timeout=20).stdout
    print('/cmd_vel publishers:', ', '.join(l.split(':', 1)[1].strip() for l in pubs.splitlines() if 'Node name' in l) or '?')
    if a.mode == 'check':
        print('CHECK done (no motion). Lift the robot so all four wheels are off the ground before "run".')
        rclpy.shutdown()
        return

    abort = {'flag': False}
    import signal
    signal.signal(signal.SIGINT, lambda *_: abort.update(flag=True, why='Ctrl-C'))
    results = []
    try:
        if a.mode == 'count':
            print(f'spinning all wheels at {a.rpm:.0f} RPM for {a.secs:.0f} s: count the turns of M2 and one other wheel '
                  f'(expected {a.rpm * a.secs / 60:.1f} turns each)', flush=True)
            t0 = time.time()
            nd.hold(a.rpm, a.secs, abort)
            results.append({'rpm': a.rpm, 'secs': a.secs, 'motors': stats(nd.window(t0 + 2.0, time.time()))})
        else:
            steps = [s * a.max / 3 for s in (1, 2, 3)]
            for rpm in steps + [-s for s in steps]:
                print(f'step {rpm:+.0f} RPM ...', flush=True)
                t0 = time.time()
                if not nd.hold(rpm, 4.0, abort):
                    break
                results.append({'rpm': rpm, 'motors': stats(nd.window(t0 + 2.0, time.time()))})
                nd.zero()
                time.sleep(1.5)
    finally:
        nd.zero()
    if abort.get('flag'):
        print('ABORTED:', abort.get('why'))
    print()
    print(f'{"setpoint":>9} | ' + ' | '.join(f'{n:^22}' for n in NAMES))
    print(f'{"RPM":>9} | ' + ' | '.join(f'{"fb   fb/sp  ripple":^22}' for _ in NAMES))
    for r in results:
        print(f'{r["rpm"]:>+9.1f} | ' + ' | '.join(f'{m["fb"]:+6.1f} {m["ratio"] if m["ratio"] is not None else 0:6.2f} {m["ripple"]:6.2f} '
                                                   for m in r['motors']))
    if results:
        avg = [sum(r['motors'][k]['ratio'] or 0 for r in results) / len(results) for k in range(4)]
        print('mean fb/sp: ' + '  '.join(f'{NAMES[k]} {avg[k]:.2f}' for k in range(4)))
        others = [avg[k] for k in range(4) if k != 1]
        d = avg[1] - sum(others) / 3
        print(f'M2 vs the others: {d:+.2f} ({100 * d / (sum(others) / 3):+.0f} %)')
    out = os.path.expanduser(time.strftime('~/odom_tools/motor_check_%Y%m%d_%H%M%S.json'))
    json.dump({'mode': a.mode, 'results': results, 'aborted': abort.get('why')}, open(out, 'w'), indent=1)
    print('saved', out)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
