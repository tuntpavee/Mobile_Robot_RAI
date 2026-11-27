#!/usr/bin/env python3
"""No motion. Detect MPS ArUco markers with the C270 and estimate each machine's zone and rotation.

Rulebook (ILC): MPS box 0.20 x 0.20 x 0.30 m, one 7 cm ArUco (DICT_ARUCO_ORIGINAL) on two opposite
sides: CS1 input 102 / output 101, BS input 122 / output 121.

Pipeline per camera frame:
  marker corners -> solvePnP (7 cm) -> marker pose in camera -> base_footprint (camera mount params)
  -> map (TF at the frame time) -> field (~/odom_tools/field_frame.json, if calibrated)
  machine centre = marker centre pushed 0.10 m into the box; input-side direction = marker normal
  (flipped 180 deg for an output tag). Observations are fused per machine (median), then snapped to
  the 1 m zone C_Zxy and the nearest 45 deg rotation.
ASSUMPTION to verify against the RefBox frontend: rotation = direction the INPUT side faces, field frame.

Publishes:
  /mps/estimates          std_msgs/String (JSON, latest fused estimate per machine)
  /mps/markers            visualization_msgs/MarkerArray (map frame, for Foxglove)
  /mps/image/compressed   sensor_msgs/CompressedImage (annotated, 2 Hz, for Foxglove)
Usage: mps_detector.py [--cam-x 0.15 --cam-y 0 --cam-z 0.10 --cam-yaw 0] [--seconds 0 = run until Ctrl-C]
"""
import argparse
import copy
import json
import math
import os
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.time import Time
from sensor_msgs.msg import CompressedImage, PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener
from visualization_msgs.msg import Marker, MarkerArray

TAGS = {102: ('CS1', 'input'), 101: ('CS1', 'output'), 122: ('BS', 'input'), 121: ('BS', 'output')}
MARKER = 0.07
BOX_HALF = 0.10
FIELD = 5
CALIB = os.path.expanduser('~/odom_tools/c270_calib_used.yaml')   # try1 focal scaled to the tape (2026-11-12)
FRAME_FILE = os.path.expanduser('~/odom_tools/field_frame.json')
MAX_RANGE = 2.5          # ignore detections farther than this (pose gets noisy)
MIN_OBS = 5              # observations before an estimate counts as confirmed
MAX_TAG_Z = 0.25         # ignore tags centred above this (m): real box tags ~0.1 m, stacked marker cube ~0.39 m (stacked marker cubes, 2026-11-14)
EXTRINSICS = os.path.expanduser('~/odom_tools/cam_extrinsics.json')   # pitch/range scale from cam_pitch_calib.py
STACK_BEARING = 5.0      # deg: tags this close in bearing in one frame are on one stack; only the lowest is used
CONFIRM_RANGE = 1.5      # only sightings this close (m) can confirm; far ones only trigger an approach


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def circ_median(angles):
    """Angle that minimises the summed angular distance (robust mean for a few dozen samples)."""
    return min(angles, key=lambda a: sum(abs(wrap(a - b)) for b in angles))


class FieldFrame:
    def __init__(self):
        self.ok = os.path.exists(FRAME_FILE)
        d = json.load(open(FRAME_FILE)) if self.ok else {'tx': 0.0, 'ty': 0.0, 'th': 0.0}
        self.tx, self.ty, self.th = d['tx'], d['ty'], d['th']

    def to_field(self, mx, my, myaw):
        c, s = math.cos(self.th), math.sin(self.th)
        dx, dy = mx - self.tx, my - self.ty
        return c * dx + s * dy, -s * dx + c * dy, wrap(myaw - self.th)


def load_intrinsics(w, h):
    if os.path.exists(CALIB):
        fs = cv2.FileStorage(CALIB, cv2.FILE_STORAGE_READ)
        K = fs.getNode('camera_matrix').mat()
        fs.release()
        src = CALIB
    else:
        f = (w / 2) / math.tan(math.radians(48 / 2))
        K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1.0]])
        src = 'nominal 48 deg FOV'
    # the try-1 distortion terms were not reliable (coverage), so use the focal length/centre only
    return K, np.zeros(5), src


class Detector:
    def __init__(self, a):
        self.a = a
        self.node = rclpy.create_node('mps_detector')
        self.tf = Buffer()
        TransformListener(self.tf, self.node)
        self.pub_est = self.node.create_publisher(String, '/mps/estimates', 10)
        self.pub_mk = self.node.create_publisher(MarkerArray, '/mps/markers', 10)
        self.pub_img = self.node.create_publisher(CompressedImage, '/mps/image/compressed', 2)
        # confirmed boxes as an obstacle cloud for the Nav2 costmaps (the lidar plane is above the 0.30 m boxes)
        self.pub_obs = self.node.create_publisher(PointCloud2, '/mps/obstacles', 5)
        self.ex = SingleThreadedExecutor()
        self.ex.add_node(self.node)
        threading.Thread(target=self.ex.spin, daemon=True).start()
        self.field = FieldFrame()
        self.obs = {}                 # machine -> list of (x_map, y_map, input_yaw_map, side, range)
        self.last_img = 0.0

        self.cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
        self.cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
        self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
        self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
        self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.w = int(self.cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        self.h = int(self.cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        self.K, self.D, src = load_intrinsics(self.w, self.h)
        ex = json.load(open(EXTRINSICS)) if os.path.exists(EXTRINSICS) else {}
        self.pitch = math.radians(ex.get('pitch_deg', 0.0))      # camera tilt, down positive
        self.rscale = ex.get('range_scale', 1.0)
        cp, sp = math.cos(self.pitch), math.sin(self.pitch)
        self.Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
        print(f'camera extrinsics: pitch {math.degrees(self.pitch):+.1f} deg, range scale {self.rscale:.3f} '
              f'({"from " + EXTRINSICS if ex else "defaults, not calibrated"})', flush=True)
        self.dict = cv2.aruco.Dictionary_get(cv2.aruco.DICT_ARUCO_ORIGINAL)
        self.params = cv2.aruco.DetectorParameters_create()
        self.params.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
        h = MARKER / 2
        self.objp = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], dtype=np.float32)
        print(f'camera {self.w}x{self.h}, intrinsics: {src}; field frame: '
              f'{"calibrated" if self.field.ok else "NOT calibrated (field = map)"}', flush=True)

    def robot_pose(self):
        """map -> base_footprint now (None without localization)."""
        try:
            t = self.tf.lookup_transform('map', 'base_footprint', Time()).transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation)
        except Exception:
            return None

    def process(self, img):
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = cv2.aruco.detectMarkers(gray, self.dict, parameters=self.params)
        pose = self.robot_pose()
        seen = []
        if ids is None:
            return seen, pose
        a = self.a
        cy, sy = math.cos(a.cam_yaw), math.sin(a.cam_yaw)
        Rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
        cand = []
        for c, i in zip(corners, ids.flatten()):
            i = int(i)
            if i not in TAGS:
                continue
            ok, rvec, tvec = cv2.solvePnP(self.objp, c.reshape(4, 2).astype(np.float32), self.K, self.D,
                                          flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if not ok:
                continue
            R, _ = cv2.Rodrigues(rvec)
            p = tvec.flatten() * self.rscale         # marker centre, camera optical frame (x right, y down, z fwd)
            n = R[:, 2]                              # marker normal, points out of the box toward the camera
            rng = float(np.linalg.norm(p))
            if rng > MAX_RANGE:
                continue
            # optical -> camera body (x fwd, y left, z up) -> undo the camera tilt -> mount -> base_footprint
            pb = self.Ry @ np.array([p[2], -p[0], -p[1]])
            nb = self.Ry @ np.array([n[2], -n[0], -n[1]])
            pb = Rz @ pb + np.array([a.cam_x, a.cam_y, a.cam_z])
            cand.append((c, i, pb, nb, rng, math.degrees(math.atan2(pb[1], pb[0]))))
        for c, i, pb, nb, rng, brg in cand:
            hd = math.hypot(pb[0] - a.cam_x, pb[1] - a.cam_y)
            why = ('above box' if pb[2] > MAX_TAG_Z else
                   'upper tag of a stack' if any(abs(brg - b2) < STACK_BEARING and p2[2] < pb[2] - 0.08
                                                for _, _, p2, _, _, b2 in cand) else None)
            if why:                                  # not on a 0.30 m box: log it, never use it
                seen.append((i, *TAGS[i], hd, brg, float(pb[2]), why))
                continue
            nb = Rz @ nb
            centre_b = pb - BOX_HALF * nb / max(np.linalg.norm(nb[:2]), 1e-6) * np.array([1, 1, 0])
            normal_yaw_b = math.atan2(nb[1], nb[0])  # direction this side faces (outward)
            machine, side = TAGS[i]
            input_yaw_b = normal_yaw_b if side == 'input' else wrap(normal_yaw_b + math.pi)
            if pose is None:
                mx, my, myaw = centre_b[0], centre_b[1], input_yaw_b   # no localization: robot frame
            else:
                rx, ry, ryaw = pose
                c_, s_ = math.cos(ryaw), math.sin(ryaw)
                mx = rx + c_ * centre_b[0] - s_ * centre_b[1]
                my = ry + s_ * centre_b[0] + c_ * centre_b[1]
                myaw = wrap(ryaw + input_yaw_b)
            self.obs.setdefault(machine, []).append((mx, my, myaw, side, rng))
            ob = self.obs[machine]           # keep the last 60 close and 30 far sightings (far ones must not push
            close = [q for q in ob if q[4] <= CONFIRM_RANGE][-60:]   # the close ones out of the window)
            far = [q for q in ob if q[4] > CONFIRM_RANGE][-30:]
            self.obs[machine] = far + close
            seen.append((i, machine, side, hd, brg, float(pb[2]), None))
            cv2.aruco.drawDetectedMarkers(img, [c], np.array([[i]]))
        return seen, pose

    def estimates(self, localized):
        out = {}
        for m, ob in self.obs.items():
            close = [o for o in ob if o[4] <= CONFIRM_RANGE]
            if len(close) >= MIN_OBS:
                ob = close                       # estimate from close sightings only once there are enough
            xs, ys, yaws = [o[0] for o in ob], [o[1] for o in ob], [o[2] for o in ob]
            mx, my, myaw = float(np.median(xs)), float(np.median(ys)), circ_median(yaws)
            spread = float(np.median([math.hypot(x - mx, y - my) for x, y in zip(xs, ys)]))
            e = {'n': len(ob), 'map': [round(mx, 3), round(my, 3), round(math.degrees(myaw), 1)],
                 'spread_m': round(spread, 3), 'sides': sorted({o[3] for o in ob}),
                 'confirmed': len(close) >= MIN_OBS and spread < 0.10, 'n_close': len(close), 'frame': 'map' if localized else 'base_footprint'}
            if localized:
                fx, fy, fyaw = self.field.to_field(mx, my, myaw)
                zone = f'C_Z{int(fx) + 1}{int(fy) + 1}' if 0 <= fx < FIELD and 0 <= fy < FIELD else 'outside field'
                rot = int(round(math.degrees(fyaw) / 45.0) * 45) % 360
                e.update({'field': [round(fx, 3), round(fy, 3), round(math.degrees(fyaw), 1)],
                          'zone': zone, 'rotation_deg': rot, 'field_calibrated': self.field.ok})
            out[m] = e
        return out

    def publish(self, est, img, localized):
        self.pub_est.publish(String(data=json.dumps(est)))
        if localized:
            arr = MarkerArray()
            for k, (m, e) in enumerate(est.items()):
                x, y, yaw = e['map'][0], e['map'][1], math.radians(e['map'][2])
                box = Marker()
                box.header.frame_id = 'map'
                box.ns, box.id, box.type = 'mps', 2 * k, Marker.CUBE
                box.pose.position.x, box.pose.position.y, box.pose.position.z = x, y, 0.15
                box.pose.orientation.z, box.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
                box.scale.x = box.scale.y = 0.2
                box.scale.z = 0.3
                box.color.a = 0.8
                box.color.g = 1.0 if e['confirmed'] else 0.5
                box.color.r = 0.0 if e['confirmed'] else 1.0
                arrow = Marker()
                arrow.header.frame_id = 'map'
                arrow.ns, arrow.id, arrow.type = 'mps', 2 * k + 1, Marker.ARROW
                arrow.pose = copy.deepcopy(box.pose)
                arrow.pose.position.z = 0.32
                arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.3, 0.04, 0.04
                arrow.color.a, arrow.color.b = 1.0, 1.0
                arr.markers += [box, arrow]
            self.pub_mk.publish(arr)
        # always publish (possibly empty) so the costmap layer stays current
        pts = []
        if localized:
            for e in est.values():
                if not e['confirmed']:
                    continue
                x, y, yaw = e['map'][0], e['map'][1], math.radians(e['map'][2])
                c_, s_ = math.cos(yaw), math.sin(yaw)
                for u in np.arange(-BOX_HALF, BOX_HALF + 1e-6, 0.05):
                    for v in np.arange(-BOX_HALF, BOX_HALF + 1e-6, 0.05):
                        pts.append((x + c_ * u - s_ * v, y + s_ * u + c_ * v, 0.15))
        hdr = Header()
        hdr.frame_id = 'map'
        hdr.stamp = self.node.get_clock().now().to_msg()
        self.pub_obs.publish(point_cloud2.create_cloud_xyz32(hdr, pts))
        now = time.time()
        if now - self.last_img > 0.5:
            self.last_img = now
            msg = CompressedImage()
            msg.header.frame_id = 'camera'
            msg.format = 'jpeg'
            small = cv2.resize(img, (640, 360))
            msg.data = cv2.imencode('.jpg', small, [cv2.IMWRITE_JPEG_QUALITY, 70])[1].tobytes()
            self.pub_img.publish(msg)

    def run(self, seconds):
        t0 = time.time()
        frames, last_print = 0, 0.0
        try:
            while seconds <= 0 or time.time() - t0 < seconds:
                ok, img = self.cap.read()
                if not ok:
                    continue
                frames += 1
                seen, pose = self.process(img)
                est = self.estimates(pose is not None)
                self.publish(est, img, pose is not None)
                if time.time() - last_print > 2.0:
                    last_print = time.time()
                    fps = frames / (time.time() - t0)
                    tags = ', '.join(f'{i} {m} {s} {r:.3f} m @ {b:+.0f} deg z {z:.2f}' + (f' IGNORED ({why})' if why else '')
                                     for i, m, s, r, b, z, why in seen) or 'no tag'
                    print(f'[{time.time() - t0:5.1f}s {fps:4.1f} fps {"loc" if pose else "NO LOC"}] {tags}', flush=True)
                    for m, e in est.items():
                        where = (f'zone {e["zone"]} rot {e["rotation_deg"]} deg, field ({e["field"][0]:.2f}, {e["field"][1]:.2f})'
                                 if 'zone' in e else f'robot frame ({e["map"][0]:.2f}, {e["map"][1]:.2f}) input {e["map"][2]:.0f} deg')
                        print(f'    {m}: {where}, n {e["n"]}, spread {e["spread_m"] * 100:.0f} cm, '
                              f'sides {"/".join(e["sides"])}{" CONFIRMED" if e["confirmed"] else ""}', flush=True)
        except KeyboardInterrupt:
            pass
        finally:
            self.cap.release()
            est = self.estimates(self.robot_pose() is not None)
            out = os.path.expanduser(time.strftime('~/odom_tools/mps_est_%Y%m%d_%H%M%S.json'))
            json.dump(est, open(out, 'w'), indent=1)
            print('final:', json.dumps(est), '\nsaved', out, flush=True)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--cam-x', type=float, default=0.20, help='camera lens ahead of robot centre, m')
    p.add_argument('--cam-y', type=float, default=0.0, help='camera left of robot centre, m')
    p.add_argument('--cam-z', type=float, default=0.32, help='camera height above the floor, m')
    p.add_argument('--cam-yaw', type=float, default=0.0, help='camera heading vs robot front (lidar 0 deg), deg')
    p.add_argument('--seconds', type=float, default=0)
    p.add_argument('--dev', type=int, default=0)
    a = p.parse_args()
    a.cam_yaw = math.radians(a.cam_yaw)
    rclpy.init()
    Detector(a).run(a.seconds)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
