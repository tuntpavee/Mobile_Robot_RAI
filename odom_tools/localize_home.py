#!/usr/bin/env python3
"""No motion. The robot stands at home (START area, as on competition day): publish home_pose.json as the
AMCL initial pose, then refine it against the map walls (refine_pose.py) and report the wall match."""
import json
import math
import os
import subprocess
import sys
import time

HOME = os.path.dirname(os.path.abspath(__file__))
h = json.load(open(os.path.join(HOME, 'home_pose.json')))
cov = [0.0] * 36
cov[0] = cov[7] = 0.10 ** 2
cov[35] = math.radians(8) ** 2
msg = {'header': {'frame_id': 'map'}, 'pose': {'pose': {'position': {'x': h['x'], 'y': h['y'], 'z': 0.0},
       'orientation': {'x': 0.0, 'y': 0.0, 'z': math.sin(h['yaw'] / 2), 'w': math.cos(h['yaw'] / 2)}}, 'covariance': cov}}
print(f'home pose -> /initialpose: ({h["x"]:.2f}, {h["y"]:.2f}, {math.degrees(h["yaw"]):.0f} deg)', flush=True)
subprocess.run(['ros2', 'topic', 'pub', '--once', '-w', '1', '/initialpose', 'geometry_msgs/msg/PoseWithCovarianceStamped',
                json.dumps(msg)], timeout=20, capture_output=True)
time.sleep(3)
for step in (['python3', 'scan_match_check.py'], ['python3', 'refine_pose.py', '--publish']):
    out = subprocess.run(step, cwd=HOME, capture_output=True, text=True, timeout=60).stdout
    print('\n'.join(l for l in out.splitlines() if 'wall' in l or 'pose' in l or 'refined' in l or 'before' in l), flush=True)
time.sleep(2)
out = subprocess.run(['python3', 'scan_match_check.py'], cwd=HOME, capture_output=True, text=True, timeout=60).stdout
line = [l for l in out.splitlines() if 'on a map wall' in l]
pct = float(line[0].split('=')[-1].strip(' %')) if line else 0.0
print(line[0] if line else 'no scan match result', flush=True)
print('LOCALIZED' if pct >= 60 else 'LOW MATCH: check the robot really stands at home, or run RTH check (global search)')
sys.exit(0 if pct >= 60 else 1)
