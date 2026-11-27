#!/usr/bin/env python3
"""ROS side of robot_panel.py: live pose + scan on the map, wall match, camera frames, teleop, set pose.

  - pose: TF map -> base_footprint (AMCL), shown in field coordinates with the zone
  - scan: /scan_filtered points in the map frame + live wall match (% of points on a map wall, +-1 cell),
    the same measure as scan_match_check.py
  - camera: /mps/image/compressed while mps_detector runs (Mission 2); otherwise the panel opens the camera
    itself, only while someone is watching and no task is running (the task gets the device)
  - teleop: TwistStamped on /cmd_vel at 10 Hz while the page holds a button; zero 0.3 s after the last
    command; translation is blocked when the lidar sees something within STOP_DIST in the travel direction
    (or the scan is stale); speeds are clamped
  - set pose: publishes /initialpose
"""
import math
import threading
import time

import cv2
import numpy as np
import rclpy
import yaml
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, LaserScan
from tf2_ros import Buffer, TransformListener

MAX_V, MAX_W = 0.25, 0.8          # m/s, rad/s
STOP_DIST = 0.50                  # m from the robot centre, in the travel direction (+-55 deg)
STOP_HALF_ANGLE = math.radians(55)
SPIN_DIST = 0.28                  # rotation blocked if anything is this close (chassis ~0.25 m)
CMD_TIMEOUT = 0.3


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def tf2d(t):
    return t.translation.x, t.translation.y, yaw_of(t.rotation)


class PanelRos:
    def __init__(self, map_yaml, frame=None):
        rclpy.init()
        self.node = rclpy.create_node('robot_panel')
        self.tf = Buffer()
        TransformListener(self.tf, self.node)
        self.lock = threading.Lock()
        self.frame = frame                      # zone_runner.Frame or None
        self.scan = None                        # (stamp, frame_id, xs, ys) in the scan frame
        self.img = (0.0, None)                  # (time, jpeg bytes) from /mps/image/compressed
        self.cmd = (0.0, 0.0, 0.0, 0.0)         # (time, vx, vy, wz) requested by the page
        self.teleop_note = ''
        self.sent_zero = True
        self._load_map(map_yaml)
        self.node.create_subscription(LaserScan, '/scan_filtered', self._on_scan, qos_profile_sensor_data)
        self.node.create_subscription(CompressedImage, '/mps/image/compressed', self._on_img, 2)
        self.pub_cmd = self.node.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.pub_init = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.node.create_timer(0.1, self._teleop_tick)
        ex = SingleThreadedExecutor()
        ex.add_node(self.node)
        threading.Thread(target=ex.spin, daemon=True).start()

    # ---- map
    def _load_map(self, map_yaml):
        import os
        m = yaml.safe_load(open(map_yaml))
        img = cv2.imread(os.path.join(os.path.dirname(map_yaml), m['image']), cv2.IMREAD_GRAYSCALE)
        self.res, self.origin = float(m['resolution']), [float(v) for v in m['origin'][:2]]
        self.h, self.w = img.shape
        occ = (img < 100).astype(np.uint8)
        self.wall = cv2.dilate(occ, np.ones((3, 3), np.uint8)) > 0        # +-1 cell, as scan_match_check
        # display image: walls dark, free light, unknown mid
        disp = np.full(img.shape, 200, np.uint8)
        disp[img > 250] = 250
        disp[occ > 0] = 40
        self.map_png = cv2.imencode('.png', disp)[1].tobytes()

    def map_meta(self):
        fr = self.frame
        return {'res': self.res, 'origin': self.origin, 'w': self.w, 'h': self.h,
                'frame': {'tx': fr.tx, 'ty': fr.ty, 'th': fr.th} if fr else None}

    # ---- callbacks
    def _on_scan(self, msg):
        r = np.asarray(msg.ranges, dtype=np.float32)
        a = msg.angle_min + np.arange(len(r), dtype=np.float32) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < msg.range_max)
        with self.lock:
            self.scan = (time.time(), msg.header.frame_id, r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]))

    def _on_img(self, msg):
        with self.lock:
            self.img = (time.time(), bytes(msg.data))

    def topic_image(self, max_age=2.0):
        t, b = self.img
        return b if b and time.time() - t < max_age else None

    # ---- live state
    def _lookup(self, target, source):
        try:
            return tf2d(self.tf.lookup_transform(target, source, Time()).transform)
        except Exception:
            return None

    def live(self):
        out = {'pose': None, 'field': None, 'zone': None, 'scan': [], 'match': None, 'scan_age': None,
               'teleop': self.teleop_note}
        pose = self._lookup('map', 'base_footprint')
        if pose:
            out['pose'] = [round(v, 3) for v in pose]
            if self.frame:
                fx, fy, fyaw = self.frame.to_field(*pose)
                out['field'] = [round(fx, 2), round(fy, 2), round(math.degrees(fyaw) % 360)]
                out['zone'] = f'C_Z{math.floor(fx) + 1}{math.floor(fy) + 1}' if 0 <= fx < 5 and 0 <= fy < 5 else 'outside'
        with self.lock:
            sc = self.scan
        if sc:
            out['scan_age'] = round(time.time() - sc[0], 1)
            st = self._lookup('map', sc[1])
            if st:
                x0, y0, th = st
                c, s = math.cos(th), math.sin(th)
                mx = x0 + c * sc[2] - s * sc[3]
                my = y0 + s * sc[2] + c * sc[3]
                col = ((mx - self.origin[0]) / self.res).astype(int)
                row = (self.h - 1 - (my - self.origin[1]) / self.res).astype(int)
                inside = (col >= 0) & (col < self.w) & (row >= 0) & (row < self.h)
                if len(mx):
                    hit = np.zeros(len(mx), bool)
                    hit[inside] = self.wall[row[inside], col[inside]]
                    out['match'] = round(100.0 * hit.mean())
                step = max(1, len(mx) // 240)
                out['scan'] = [[round(float(a), 2), round(float(b), 2)] for a, b in zip(mx[::step], my[::step])]
        return out

    # ---- set pose
    def set_pose(self, x, y, yaw, sxy=0.15, syaw_deg=10):
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = sxy ** 2
        cov[35] = math.radians(syaw_deg) ** 2
        m.pose.covariance = cov
        for _ in range(3):
            self.pub_init.publish(m)
            time.sleep(0.1)

    # ---- teleop
    def command(self, vx, vy, wz):
        vx = max(-MAX_V, min(MAX_V, float(vx)))
        vy = max(-MAX_V, min(MAX_V, float(vy)))
        wz = max(-MAX_W, min(MAX_W, float(wz)))
        with self.lock:
            self.cmd = (time.time(), vx, vy, wz)

    def halt(self):
        with self.lock:
            self.cmd = (0.0, 0.0, 0.0, 0.0)

    def _clear(self, vx, vy, wz):
        """Lidar check in base_footprint. Returns (vx, vy, wz, note)."""
        with self.lock:
            sc = self.scan
        if sc is None or time.time() - sc[0] > 0.5:
            return 0.0, 0.0, 0.0, 'blocked: no fresh lidar scan'
        st = self._lookup('base_footprint', sc[1]) or (0.0, 0.0, 0.0)
        c, s = math.cos(st[2]), math.sin(st[2])
        bx = st[0] + c * sc[2] - s * sc[3]
        by = st[1] + s * sc[2] + c * sc[3]
        d = np.hypot(bx, by)
        note = ''
        if wz and len(d) and d.min() < SPIN_DIST:
            wz, note = 0.0, f'rotation blocked: obstacle {d.min():.2f} m'
        if vx or vy:
            ang = np.arctan2(by, bx) - math.atan2(vy, vx)
            ang = np.abs(np.arctan2(np.sin(ang), np.cos(ang)))
            near = d[(ang < STOP_HALF_ANGLE) & (d < STOP_DIST)]
            if len(near):
                vx = vy = 0.0
                note = f'blocked: obstacle {near.min():.2f} m in the travel direction'
        return vx, vy, wz, note

    def _teleop_tick(self):
        with self.lock:
            t, vx, vy, wz = self.cmd
        fresh = time.time() - t < CMD_TIMEOUT
        if not fresh or not (vx or vy or wz):
            if not self.sent_zero:
                for _ in range(3):
                    self._pub(0.0, 0.0, 0.0)
                self.sent_zero = True
                self.teleop_note = ''
            return
        vx, vy, wz, self.teleop_note = self._clear(vx, vy, wz)
        self._pub(vx, vy, wz)
        self.sent_zero = False

    def _pub(self, vx, vy, wz):
        m = TwistStamped()
        m.header.stamp = self.node.get_clock().now().to_msg()
        m.header.frame_id = 'base_footprint'
        m.twist.linear.x, m.twist.linear.y, m.twist.angular.z = vx, vy, wz
        self.pub_cmd.publish(m)


class Camera:
    """The panel's own camera reader: opens the device only while frames are requested and allowed."""

    def __init__(self, dev=0):
        self.dev = dev
        self.lock = threading.Lock()
        self.want = 0.0
        self.allowed = True
        self.frame = (0.0, None)
        self.error = ''
        threading.Thread(target=self._loop, daemon=True).start()

    def request(self):
        self.want = time.time()

    def _loop(self):
        cap = None
        while True:
            active = self.allowed and time.time() - self.want < 3.0
            if not active:
                if cap is not None:
                    cap.release()
                    cap = None
                time.sleep(0.2)
                continue
            if cap is None:
                cap = cv2.VideoCapture(self.dev, cv2.CAP_V4L2)
                cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, 640)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 480)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
                if not cap.isOpened():
                    self.error = f'cannot open /dev/video{self.dev} (in use?)'
                    cap.release()
                    cap = None
                    time.sleep(2.0)
                    continue
                self.error = ''
            ok, img = cap.read()
            if not ok:
                self.error = 'camera read failed'
                cap.release()
                cap = None
                time.sleep(1.0)
                continue
            self.frame = (time.time(), cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes())
            time.sleep(0.12)

    def release_now(self):
        """Called before a task starts, so the task (mps_detector) can open the device."""
        self.allowed = False
        time.sleep(0.6)

    def latest(self):
        t, b = self.frame
        return b if b and time.time() - t < 2.0 else None
