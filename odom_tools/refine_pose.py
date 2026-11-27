#!/usr/bin/env python3
"""No motion. Refine the current map pose by a local scan-to-map search, optionally publish it to
/initialpose. Reads /tmp/guided_snap.json written by scan_match_check.py.
Usage: python3 refine_pose.py [--publish]"""
import json, math, subprocess, sys
import numpy as np
s = json.load(open('/tmp/guided_snap.json'))
g = np.array(s['data']).reshape(s['h'], s['w']) > 50
d = g.copy()                       # dilate walls by one cell
for di in (-1, 0, 1):
    for dj in (-1, 0, 1):
        d |= np.roll(np.roll(g, di, 0), dj, 1)
x0, y0, th0 = s['pose']
P = np.array(s['scan']) - [x0, y0]          # scan points relative to the robot centre

def score(dx, dy, dth):
    c, sn = math.cos(dth), math.sin(dth)
    q = P @ np.array([[c, sn], [-sn, c]]) + [x0 + dx, y0 + dy]
    i = ((q[:, 0] - s['ox']) / s['res']).astype(int); j = ((q[:, 1] - s['oy']) / s['res']).astype(int)
    ok = (i >= 0) & (i < s['w']) & (j >= 0) & (j < s['h'])
    return d[j[ok], i[ok]].sum() / len(P)

best = (score(0, 0, 0), 0, 0, 0)
for span, step, aspan, astep in ((0.4, 0.05, 10, 1.0), (0.06, 0.01, 1.5, 0.25)):
    _, bx, by, bt = best
    for dx in np.arange(-span, span + 1e-9, step):
        for dy in np.arange(-span, span + 1e-9, step):
            for dt in np.arange(-aspan, aspan + 1e-9, astep):
                sc = score(bx + dx, by + dy, bt + math.radians(dt))
                if sc > best[0]:
                    best = (sc, bx + dx, by + dy, bt + math.radians(dt))
sc, dx, dy, dt = best
x, y, th = x0 + dx, y0 + dy, th0 + dt
print(f'before: {100 * score(0, 0, 0):.0f}% on walls   after: {100 * sc:.0f}%')
print(f'refined pose x {x:.2f} y {y:.2f} yaw {math.degrees(th):.1f} deg (moved {math.hypot(dx, dy) * 100:.0f} cm, {math.degrees(dt):+.1f} deg)')
if '--publish' in sys.argv:
    cov = [0.0] * 36; cov[0] = cov[7] = 0.05 ** 2; cov[35] = math.radians(3) ** 2
    msg = {'header': {'frame_id': 'map'}, 'pose': {'pose': {'position': {'x': x, 'y': y, 'z': 0.0},
           'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(th / 2), 'w': math.cos(th / 2)}}, 'covariance': cov}}
    subprocess.run(['ros2', 'topic', 'pub', '--once', '-w', '1', '/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                    json.dumps(msg)], timeout=20, capture_output=True)
    print('published to /initialpose')
