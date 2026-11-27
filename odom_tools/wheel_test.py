"""Direct wheel test: [FL, FR, RL, RR] = [+R, -R, +R, -R] RPM (forward) for T s, log sp/fb. MOVES THE ROBOT."""
import math, signal, sys, threading, time, rclpy, rclpy.executors
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from ired_msgs.msg import MotorSpeed, MotorData
from sensor_msgs.msg import LaserScan
R, T = float(sys.argv[1]), float(sys.argv[2])
rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
n = rclpy.create_node('wheel_test')
pub = n.create_publisher(MotorSpeed, '/ired/motor/speed_control', 10)
log, scan = [], [None]
t0 = [None]
n.create_subscription(MotorData, '/ired/motor/data', lambda m: log.append((time.monotonic(), list(m.speed_sp), list(m.speed_fb))), 20)
n.create_subscription(LaserScan, '/scan_filtered', lambda m: scan.__setitem__(0, m), qos_profile_sensor_data)
ex = rclpy.executors.SingleThreadedExecutor(); ex.add_node(n); threading.Thread(target=ex.spin, daemon=True).start()
def front_min():
    m = scan[0]; best = 9.9
    for i, r in enumerate(m.ranges):
        a = math.remainder(m.angle_min + i * m.angle_increment, 2 * math.pi)
        if abs(a) <= math.radians(40) and m.range_min < r < m.range_max and math.isfinite(r): best = min(best, r)
    return best
def send(s):
    msg = MotorSpeed(); msg.speed = [float(x) for x in s]; pub.publish(msg)
time.sleep(2.0)
status = 'ok'
try:
    others = [i.node_name for i in n.get_publishers_info_by_topic('/cmd_vel')]
    if others: raise RuntimeError(f'/cmd_vel publishers present: {others}')
    if scan[0] is None: raise RuntimeError("no lidar scan received")
    if front_min() < 0.6: raise RuntimeError(f"only {front_min():.2f} m ahead")
    print(f'front clear {front_min():.2f} m; sending [{R:+.0f}, {-R:+.0f}, {R:+.0f}, {-R:+.0f}] RPM for {T} s', flush=True)
    t0[0] = time.monotonic()
    while time.monotonic() - t0[0] < T:
        send([R, -R, R, -R]); time.sleep(0.01)
        if front_min() < 0.45: status = 'SAFETY STOP: obstacle ahead'; break
except Exception as e:
    status = f'not run: {e}'
finally:
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    for _ in range(30):
        try: send([0, 0, 0, 0]); time.sleep(0.01)
        except Exception: pass
    time.sleep(1.5)
    print('==', status)
    if t0[0]:
        print(' t(s)   sp FL    FR    RL    RR  |  fb FL    FR    RL    RR')
        for t, sp, fb in log:
            if t0[0] - 0.3 <= t <= t0[0] + T + 1.2:
                print(f'{t - t0[0]:+5.2f} ' + ' '.join(f'{v:+6.1f}' for v in sp) + '  | ' + ' '.join(f'{v:+6.1f}' for v in fb))
    ex.shutdown(); n.destroy_node(); rclpy.shutdown()
