#!/usr/bin/env python3
"""No motion. Calibrate the C270 with a printed checkerboard (calib_checkerboard_9x6_25mm_A4.pdf).

Usage: cam_calib.py [--views 25] [--timeout 180] [--square 0.025] [--dev 0]
Hold the board in front of the camera and move it slowly: near/far, left/right/top/bottom of the
image, tilted ~30 deg in different directions. A view is kept only when the board is sharp and its
position differs from the views already kept. Writes ~/odom_tools/c270_calib.yaml (OpenCV format) and
/tmp/calib_last.jpg. Prints the reprojection error (good: < 0.5 px).
"""
import argparse
import os
import time

import cv2
import numpy as np


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--views', type=int, default=25)
    p.add_argument('--timeout', type=float, default=180)
    p.add_argument('--square', type=float, default=0.025)
    p.add_argument('--cols', type=int, default=9, help='inner corners per row')
    p.add_argument('--rows', type=int, default=6, help='inner corners per column')
    p.add_argument('--dev', type=int, default=0)
    p.add_argument('--fresh', action='store_true', help='forget views saved by earlier passes')
    a = p.parse_args()
    pat = (a.cols, a.rows)

    cap = cv2.VideoCapture(a.dev, cv2.CAP_V4L2)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1280)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 720)
    w, h = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    objp = np.zeros((a.cols * a.rows, 3), np.float32)
    objp[:, :2] = np.mgrid[0:a.cols, 0:a.rows].T.reshape(-1, 2) * a.square

    obj_pts, img_pts, keys = [], [], []
    store = os.path.expanduser(f'~/odom_tools/calib_views_{a.cols}x{a.rows}.npz')
    if os.path.exists(store) and not a.fresh:
        old = np.load(store)
        img_pts = [v for v in old['img']]
        obj_pts = [objp for _ in img_pts]
        keys = [k for k in old['keys']]
        print(f'loaded {len(img_pts)} views from earlier passes ({store})')
    n_start = len(img_pts)
    crit = (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001)
    t_end = time.time() + a.timeout
    last_print = 0
    prev = None
    grid = np.zeros((3, 3), int)
    for k in keys:
        grid[min(int(3 * k[1]), 2), min(int(3 * k[0]), 2)] += 1
    print(f'camera {w}x{h}: show the board, move it around. Need {a.views} views.', flush=True)
    while len(obj_pts) < n_start + a.views and time.time() < t_end:
        ok, img = cap.read()
        if not ok:
            continue
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        found, c = cv2.findChessboardCorners(
            gray, pat, flags=cv2.CALIB_CB_FAST_CHECK | cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE)
        if not found:
            if time.time() - last_print > 5:
                print(f'  ... no board in view ({len(obj_pts)}/{a.views})', flush=True)
                last_print = time.time()
            continue
        c = cv2.cornerSubPix(gray, c, (7, 7), (-1, -1), crit)
        moved = 99 if prev is None or prev.shape != c.shape else float(np.max(np.linalg.norm((c - prev).reshape(-1, 2), axis=1)))
        prev = c
        if moved > 3.0:
            continue                                            # board still moving
        sharp = cv2.Laplacian(gray, cv2.CV_64F).var()
        pts = c.reshape(-1, 2)
        cx, cy = pts.mean(0)
        size = np.linalg.norm(pts[0] - pts[-1])
        tilt = np.linalg.norm(pts[0] - pts[a.cols - 1]) / max(np.linalg.norm(pts[-a.cols] - pts[-1]), 1)
        key = np.array([cx / w, cy / h, size / w, tilt])
        if sharp < 30:
            continue                                            # motion blur
        if keys and min(np.linalg.norm(key - k) for k in keys) < 0.08:
            continue                                            # too similar to a kept view
        keys.append(key)
        obj_pts.append(objp)
        img_pts.append(c)
        np.savez(store, img=np.array(img_pts), keys=np.array(keys))
        cv2.drawChessboardCorners(img, pat, c, True)
        cv2.imwrite('/tmp/calib_last.jpg', img)
        grid[min(int(3 * cy / h), 2), min(int(3 * cx / w), 2)] += 1
        need = [n for (r, q), n in zip([(r, q) for r in range(3) for q in range(3)],
                ['top-left', 'top', 'top-right', 'left', 'centre', 'right', 'bottom-left', 'bottom', 'bottom-right'])
                if grid[r, q] < 2]
        print(f'  kept view {len(obj_pts):2d}/{a.views}: centre ({cx:4.0f},{cy:4.0f}) px, size {size:4.0f} px'
              f'{"   still need: " + ", ".join(need) if need else "   all areas covered"}', flush=True)
    cap.release()
    if len(obj_pts) < 10:
        print(f'only {len(obj_pts)} views, need at least 10: not calibrated')
        return
    flags = cv2.CALIB_FIX_K3
    for rnd in range(3):
        rms, K, D, rvecs, tvecs = cv2.calibrateCamera(obj_pts, img_pts, (w, h), None, None, flags=flags)
        errs = []
        for o, i, r, t in zip(obj_pts, img_pts, rvecs, tvecs):
            proj, _ = cv2.projectPoints(o, r, t, K, D)
            errs.append(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - i.reshape(-1, 2)) ** 2, 1))))
        lim = max(2.5 * float(np.median(errs)), 0.5)
        keep = [k for k, e in enumerate(errs) if e <= lim]
        print(f'round {rnd + 1}: rms {rms:.3f} px over {len(errs)} views, dropping {len(errs) - len(keep)} above {lim:.2f} px')
        if len(keep) == len(errs) or len(keep) < 10:
            break
        obj_pts = [obj_pts[k] for k in keep]
        img_pts = [img_pts[k] for k in keep]
    hfov = 2 * np.degrees(np.arctan(w / 2 / K[0, 0]))
    out = os.path.expanduser('~/odom_tools/c270_calib.yaml')
    fs = cv2.FileStorage(out, cv2.FILE_STORAGE_WRITE)
    fs.write('image_width', w)
    fs.write('image_height', h)
    fs.write('camera_matrix', K)
    fs.write('dist_coeffs', D)
    fs.write('rms_px', rms)
    fs.write('date', time.strftime('%Y-%m-%d %H:%M'))
    fs.release()
    print(f'\nviews {len(obj_pts)}, reprojection rms {rms:.3f} px (worst view {max(errs):.2f} px)')
    print(f'fx {K[0, 0]:.1f} fy {K[1, 1]:.1f} cx {K[0, 2]:.1f} cy {K[1, 2]:.1f}  -> horizontal FOV {hfov:.1f} deg')
    print(f'distortion k1 {D[0, 0]:+.4f} k2 {D[0, 1]:+.4f} p1 {D[0, 2]:+.4f} p2 {D[0, 3]:+.4f} k3 {D[0, 4]:+.4f}')
    print('saved', out)


if __name__ == '__main__':
    main()
