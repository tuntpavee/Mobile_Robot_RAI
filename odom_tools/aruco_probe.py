#!/usr/bin/env python3
"""No motion. Find which ArUco dictionary the competition markers use, and how far the camera sees them.

Usage: aruco_probe.py [seconds] [--dev 0] [--size 0.07]
Grabs frames from the C270, tries every predefined OpenCV dictionary, prints marker ID, dictionary,
distance and bearing (nominal C270 intrinsics, ~60 deg horizontal FOV, not calibrated yet), and saves
/tmp/aruco_probe.jpg with the detections drawn.
Known competition tags (rulebook p.5): C-CS1 input 102 / output 101, C-BS input 122 / output 121.
"""
import argparse
import math
import time

import cv2
import numpy as np

DICTS = [n for n in dir(cv2.aruco) if n.startswith('DICT_')]
KNOWN = {101: 'CS1 output', 102: 'CS1 input', 121: 'BS output', 122: 'BS input'}


def main():
    p = argparse.ArgumentParser()
    p.add_argument('seconds', type=float, nargs='?', default=15)
    p.add_argument('--dev', type=int, default=0)
    p.add_argument('--size', type=float, default=0.07, help='marker side in m (rulebook: 7 cm)')
    a = p.parse_args()

    cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    f = (w / 2) / math.tan(math.radians(60 / 2))
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]])
    dist = np.zeros(5)
    params = cv2.aruco.DetectorParameters_create()
    dicts = {n: cv2.aruco.Dictionary_get(getattr(cv2.aruco, n)) for n in DICTS}
    half = a.size / 2
    obj = np.array([[-half, half, 0], [half, half, 0], [half, -half, 0], [-half, -half, 0]], dtype=np.float32)

    hits = {}
    best_frame = None
    t_end = time.time() + a.seconds
    frames = 0
    print(f'camera {w}x{h}, looking for markers for {a.seconds:.0f} s...', flush=True)
    while time.time() < t_end:
        ok, img = cap.read()
        if not ok:
            continue
        frames += 1
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        for n, d in dicts.items():
            corners, ids, _ = cv2.aruco.detectMarkers(gray, d, parameters=params)
            if ids is None:
                continue
            for c, i in zip(corners, ids.flatten()):
                ok2, rvec, tvec = cv2.solvePnP(obj, c.reshape(4, 2).astype(np.float32), K, dist,
                                               flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok2:
                    continue
                x, y, z = tvec.flatten()
                key = (n, int(i))
                hits.setdefault(key, []).append((z, math.degrees(math.atan2(x, z))))
                if best_frame is None or key[1] in KNOWN:
                    cv2.aruco.drawDetectedMarkers(img, [c], np.array([[i]]))
                    best_frame = img.copy()
    cap.release()
    print(f'{frames} frames ({frames / a.seconds:.1f} fps)')
    if not hits:
        print('no markers seen')
        return
    # the same physical marker often decodes in several related dictionaries: show the most frequent
    for (n, i), v in sorted(hits.items(), key=lambda kv: -len(kv[1])):
        zs = [z for z, _ in v]
        print(f'  id {i:4d} {KNOWN.get(i, ""):11s} {n:24s} seen {len(v):4d}x  '
              f'distance {np.median(zs):.2f} m  bearing {np.median([b for _, b in v]):+.0f} deg')
    if best_frame is not None:
        cv2.imwrite('/tmp/aruco_probe.jpg', best_frame)
        print('saved /tmp/aruco_probe.jpg')


if __name__ == '__main__':
    main()
