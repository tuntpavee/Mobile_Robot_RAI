#!/usr/bin/env python3
"""No motion. Global scan-to-map localization: try the live scan at every free map cell (0.1 m grid)
and every heading (2 deg), score how many points fall near a wall, then refine the best candidates.
Reads /tmp/guided_snap.json (from scan_match_check.py). Prints the top distinct candidates.
Usage: global_match.py [--publish]   (publishes the best one to /initialpose)"""
import json
import math
import subprocess
import sys

import numpy as np

s = json.load(open('/tmp/guided_snap.json'))
res, W, H, ox, oy = s['res'], s['w'], s['h'], s['ox'], s['oy']
g = np.array(s['data']).reshape(H, W)
wall = g > 50
near = wall.copy()                                   # wall dilated by one cell (5 cm)
for di in (-1, 0, 1):
    for dj in (-1, 0, 1):
        near |= np.roll(np.roll(wall, di, 0), dj, 1)
free = g == 0
x0, y0, th0 = s['pose']
P = np.array(s['scan']) - [x0, y0]                   # scan relative to the robot centre, map-aligned
c0, s0 = math.cos(-th0), math.sin(-th0)
P = P @ np.array([[c0, s0], [-s0, c0]])              # -> robot frame (x forward)
P = P[np.hypot(P[:, 0], P[:, 1]) < 5.0]
sub = P[::3]                                         # coarse pass uses every 3rd point


def score(pts, x, y, th):
    c, sn = math.cos(th), math.sin(th)
    q = pts @ np.array([[c, sn], [-sn, c]]) + [x, y]
    i = ((q[:, 0] - ox) / res).astype(int)
    j = ((q[:, 1] - oy) / res).astype(int)
    ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
    return near[j[ok], i[ok]].sum() / len(pts)


# candidate robot positions: free cells at least 0.25 m from any wall, on a 0.1 m grid
clear = free.copy()
r = int(0.25 / res)
for di in range(-r, r + 1):
    for dj in range(-r, r + 1):
        if di * di + dj * dj <= r * r:
            clear &= ~np.roll(np.roll(wall, di, 0), dj, 1)
js, is_ = np.nonzero(clear)
keep = (js % 2 == 0) & (is_ % 2 == 0)
cands = [(ox + (i + 0.5) * res, oy + (j + 0.5) * res) for j, i in zip(js[keep], is_[keep])]
ths = np.radians(np.arange(0, 360, 2))
results = []
for x, y in cands:
    best = max((score(sub, x, y, t), t) for t in ths)
    results.append((best[0], x, y, best[1]))
results.sort(reverse=True)

# refine the top candidates locally with all points, keep distinct ones
final = []
for sc, x, y, t in results[:40]:
    b = (score(P, x, y, t), x, y, t)
    for span, step, aspan, astep in ((0.1, 0.02, 3, 0.5), (0.02, 0.005, 0.6, 0.1)):
        _, bx, by, bt = b
        for dx in np.arange(-span, span + 1e-9, step):
            for dy in np.arange(-span, span + 1e-9, step):
                for dt in np.radians(np.arange(-aspan, aspan + 1e-9, astep)):
                    v = score(P, bx + dx, by + dy, bt + dt)
                    if v > b[0]:
                        b = (v, bx + dx, by + dy, bt + dt)
    if all(math.hypot(b[1] - f[1], b[2] - f[2]) > 0.3 or abs(math.remainder(b[3] - f[3], 2 * math.pi)) > 0.3 for f in final):
        final.append(b)
final.sort(reverse=True)
print(f'{len(cands)} positions x {len(ths)} headings searched')
for k, (v, x, y, t) in enumerate(final[:5], 1):
    print(f'  {k}. {100 * v:4.0f}% on walls  x {x:6.2f} y {y:6.2f} yaw {math.degrees(t):7.1f} deg')
if len(final) > 1:
    print(f'margin best vs 2nd: {100 * (final[0][0] - final[1][0]):.0f} points')
json.dump([list(f) for f in final[:5]], open('/tmp/global_match.json', 'w'))
if '--publish' in sys.argv:
    v, x, y, t = final[0]
    cov = [0.0] * 36
    cov[0] = cov[7] = 0.05 ** 2
    cov[35] = math.radians(3) ** 2
    msg = {'header': {'frame_id': 'map'}, 'pose': {'pose': {'position': {'x': x, 'y': y, 'z': 0.0},
           'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(t / 2), 'w': math.cos(t / 2)}}, 'covariance': cov}}
    subprocess.run(['ros2', 'topic', 'pub', '--once', '-w', '1', '/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                    json.dumps(msg)], timeout=20, capture_output=True)
    print('published best to /initialpose')
