#!/usr/bin/env python3
"""Auto-calibrate the webcam pitch (tilt) and range scale from tags of KNOWN height on a box face.

The robot drives to standoff points straight in front of one box face (camera DIST m from the tag),
facing the tag, nearest first then backing away, and at each stop collects tag poses for a few seconds.
Fit: a pitch (positive = camera tilted down) and a range scale so that
  - every tag's height comes out at its known height (--heights), and
  - the change in tag distance between stops matches how far the robot really moved (AMCL pose).
Result -> ~/odom_tools/cam_extrinsics.json (read by mps_detector.py).

  cam_pitch_calib.py check  --zone C_Z44 --face down --heights 101:0.10,121:0.39     no motion
  cam_pitch_calib.py run    --zone C_Z44 --face down --heights 101:0.10,121:0.39     MOVES THE ROBOT
  cam_pitch_calib.py fit    [samples json]                                            refit saved samples
--face: the field direction the measured face points to: up (+y, far wall), down (-y, START wall), left (-x), right (+x).
--dists 1.0,1.5,2.0 camera-to-tag distances (m). Ctrl-C cancels the goal and zeroes /cmd_vel.
"""
import argparse
import json
import math
import os
import signal
import sys
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cv2                                                   # noqa: E402
import numpy as np                                           # noqa: E402

OUT = os.path.expanduser('~/odom_tools/cam_extrinsics.json')
FACES = {'up': 90.0, 'down': 270.0, 'left': 180.0, 'right': 0.0}
CAM_X, CAM_Z = 0.20, 0.32
BOX_HALF = 0.10


def open_camera(dev=0):
    from mps_detector import load_intrinsics, MARKER
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*'MJPG'))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    K, D, src = load_intrinsics(w, h)
    d = cv2.aruco.Dictionary_get(cv2.aruco.DICT_ARUCO_ORIGINAL)
    prm = cv2.aruco.DetectorParameters_create()
    prm.cornerRefinementMethod = cv2.aruco.CORNER_REFINE_SUBPIX
    hm = MARKER / 2
    objp = np.array([[-hm, hm, 0], [hm, hm, 0], [hm, -hm, 0], [-hm, -hm, 0]], dtype=np.float32)
    return cap, K, D, d, prm, objp, src


def capture(cam, ids_wanted, seconds):
    """Median camera-body position (x fwd, y left, z up; m, NOT corrected) per wanted tag id."""
    cap, K, D, d, prm, objp, _ = cam
    got = {i: [] for i in ids_wanted}
    for _ in range(3):
        cap.read()                                            # flush stale frames
    t0 = time.time()
    while time.time() - t0 < seconds:
        ok, img = cap.read()
        if not ok:
            continue
        corners, ids, _ = cv2.aruco.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY), d, parameters=prm)
        if ids is None:
            continue
        for c, i in zip(corners, ids.flatten()):
            if int(i) not in got:
                continue
            ok, rvec, tvec = cv2.solvePnP(objp, c.reshape(4, 2).astype(np.float32), K, D, flags=cv2.SOLVEPNP_IPPE_SQUARE)
            if ok:
                p = tvec.flatten()
                got[int(i)].append([p[2], -p[0], -p[1]])
    return {i: (np.median(np.array(v), axis=0).tolist(), len(v)) for i, v in got.items() if len(v) >= 5}


def apply(v, pitch, scale):
    """camera-body vector -> robot-frame offset from the camera, with pitch (down +) and range scale."""
    c, s = math.cos(pitch), math.sin(pitch)
    x, y, z = (scale * np.asarray(v, dtype=float)).tolist()
    return c * x + s * z, y, -s * x + c * z


def fit(samples, heights):
    """samples: [{'robot_along': m along the face normal, 'tags': {id: [x,y,z]}}]. Returns pitch, scale, report."""
    def cost(p, sc):
        e = 0.0
        for smp in samples:
            for i, v in smp['tags'].items():
                _, _, z = apply(v, p, sc)
                e += (CAM_Z + z - heights[int(i)]) ** 2
        for a, b in zip(samples, samples[1:]):              # distance change between stops vs robot motion
            for i in set(a['tags']) & set(b['tags']):
                da = apply(a['tags'][i], p, sc)[0]
                db = apply(b['tags'][i], p, sc)[0]
                e += ((db - da) - (b['robot_along'] - a['robot_along'])) ** 2
        return e
    best = (1e9, 0.0, 1.0)
    for pd in np.arange(-12, 12.01, 0.1):
        for sc in np.arange(0.80, 1.20, 0.005):
            e = cost(math.radians(pd), sc)
            if e < best[0]:
                best = (e, pd, sc)
    e, pd, sc = best
    rows = []
    for k, smp in enumerate(samples):
        for i, v in sorted(smp['tags'].items()):
            z0 = CAM_Z + apply(v, 0.0, 1.0)[2]
            z1 = CAM_Z + apply(v, math.radians(pd), sc)[2]
            r1 = apply(v, math.radians(pd), sc)[0]
            rows.append(f'  stop {k + 1}  tag {i}  range {r1:.2f} m  height before {z0:.3f}  after {z1:.3f}  true {heights[int(i)]:.3f}')
    return pd, sc, math.sqrt(e / max(1, sum(len(s['tags']) for s in samples))), rows


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('mode', choices=['check', 'run', 'fit'])
    p.add_argument('samples', nargs='?')
    p.add_argument('--zone', default='C_Z44')
    p.add_argument('--face', choices=list(FACES), default='down')
    p.add_argument('--heights', default='101:0.10,121:0.39', help='tag_id:height_m of tag centres on that face')
    p.add_argument('--dists', default='1.0,1.5,2.0')
    p.add_argument('--seconds', type=float, default=4.0)
    p.add_argument('--timeout', type=float, default=60.0)
    a = p.parse_args()
    heights = {int(k): float(v) for k, v in (kv.split(':') for kv in a.heights.split(','))}

    if a.mode == 'fit':
        d = json.load(open(a.samples))
        pd, sc, rms, rows = fit(d['samples'], {int(k): v for k, v in d['heights'].items()})
        print('\n'.join(rows))
        print(f'fit: pitch {pd:+.1f} deg (down +), range scale {sc:.3f}, rms {rms * 100:.1f} cm')
        return

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from zone_runner import Runner, load_frame, zone_centre
    from rth import ensure_localized, self_check_ok, plan
    from omni_escape import go_with_escape

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    r = Runner()
    fr, fd = load_frame()
    zx, zy = zone_centre(a.zone)
    nrm = math.radians(FACES[a.face])
    nx, ny = math.cos(nrm), math.sin(nrm)
    tag_f = (zx + BOX_HALF * nx, zy + BOX_HALF * ny)
    dists = [float(x) for x in a.dists.split(',')]
    stops = []
    for d in dists:                                          # robot centre = tag + (d + CAM_X) along the normal
        fx, fy = tag_f[0] + (d + CAM_X) * nx, tag_f[1] + (d + CAM_X) * ny
        mx, my, myaw = fr.to_map(fx, fy, nrm + math.pi)       # face the tag
        stops.append((d, fx, fy, mx, my, myaw))
    print(f'box {a.zone} face {a.face}: tag at field ({tag_f[0]:.2f}, {tag_f[1]:.2f}); known heights {heights}', flush=True)

    if not ensure_localized(60, r.pose()):
        print('ABORT: not localized'); rclpy.shutdown(); return
    if not self_check_ok(r):
        print('ABORT: self-check'); rclpy.shutdown(); return
    ok_all = True
    for d, fx, fy, mx, my, myaw in stops:
        inside = 0.45 <= fx <= 4.55 and 0.45 <= fy <= 4.55
        reach = inside and bool(plan(r, mx, my, myaw))
        ok_all &= reach
        print(f'  stop camera {d:.1f} m: field ({fx:.2f}, {fy:.2f})  {"reachable" if reach else "NOT reachable / outside field"}', flush=True)
    cam = open_camera()
    print(f'camera intrinsics: {cam[6]}', flush=True)

    if a.mode == 'check':
        seen = capture(cam, list(heights), 2.0)
        print(f'tags visible from here now: {sorted(seen) or "none"}')
        print('CHECK', 'PASS' if ok_all else 'FAIL', '(no motion)')
        cam[0].release(); rclpy.shutdown(); return
    if not ok_all:
        print('ABORT: a stop is not reachable'); cam[0].release(); rclpy.shutdown(); return

    stop = {'flag': False}

    def on_sigint(*_):
        stop['flag'] = True
        print('\ninterrupted: cancelling goal, zero /cmd_vel', flush=True)
        r.cancel(); r.stop()
    signal.signal(signal.SIGINT, on_sigint)
    samples = []
    for d, fx, fy, mx, my, myaw in stops:
        if stop['flag']:
            break
        st, dt = go_with_escape(r, mx, my, myaw, a.timeout)
        print(f'  stop {d:.1f} m: {st} in {dt:.0f} s', flush=True)
        if st != 'succeeded':
            continue
        time.sleep(1.5)
        px, py, pyaw = r.pose()
        pfx, pfy, _ = fr.to_field(px, py, pyaw)
        along = (pfx - tag_f[0]) * nx + (pfy - tag_f[1]) * ny
        tags = capture(cam, list(heights), a.seconds)
        samples.append({'dist': d, 'robot_along': along, 'robot_field': [pfx, pfy],
                        'tags': {i: v for i, (v, n) in tags.items()}, 'n': {i: n for i, (v, n) in tags.items()}})
        print(f'    robot {along:.2f} m from the tag along the normal; tags: ' +
              (', '.join(f'{i} ({n} frames)' for i, (v, n) in tags.items()) or 'NONE'), flush=True)
    cam[0].release()
    stamp = time.strftime('%Y%m%d_%H%M%S')
    sfile = os.path.expanduser(f'~/odom_tools/cam_pitch_samples_{stamp}.json')
    json.dump({'zone': a.zone, 'face': a.face, 'heights': heights, 'samples': samples}, open(sfile, 'w'), indent=1)
    print(f'saved samples {sfile}')
    if sum(len(s['tags']) for s in samples) < 3:
        print('FIT SKIPPED: too few tag sightings'); rclpy.shutdown(); return
    pd, sc, rms, rows = fit(samples, heights)
    print('\n'.join(rows))
    print(f'fit: pitch {pd:+.1f} deg (down +), range scale {sc:.3f}, rms {rms * 100:.1f} cm')
    json.dump({'pitch_deg': round(pd, 2), 'range_scale': round(sc, 4), 'rms_m': round(rms, 4), 'samples': sfile,
               'time': time.strftime('%Y-%m-%d %H:%M:%S')}, open(OUT, 'w'), indent=1)
    print(f'saved {OUT} (mps_detector.py reads it at start)')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
