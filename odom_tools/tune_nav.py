"""Smooth-travel tuning of navigation.yaml (2026-10-22). Targeted line edits, comments kept."""
import re
import sys

path = sys.argv[1]
s = open(path).read()
NOTE = '  # 2026-10-22 smooth tune'
edits = [
    # DWB: accel limits the motors can follow (PID rise ~1.5 s to 0.1 m/s)
    (r'acc_lim_x: [-\d.]+.*', 'acc_lim_x: 0.3' + NOTE),
    (r'acc_lim_y: [-\d.]+.*', 'acc_lim_y: 0.3' + NOTE),
    (r'acc_lim_theta: [-\d.]+.*', 'acc_lim_theta: 0.6' + NOTE),
    (r'decel_lim_x: [-\d.]+.*', 'decel_lim_x: -0.3' + NOTE),
    (r'decel_lim_y: [-\d.]+.*', 'decel_lim_y: -0.3' + NOTE),
    (r'decel_lim_theta: [-\d.]+.*', 'decel_lim_theta: -0.6' + NOTE),
    (r'vtheta_samples: \d+.*', 'vtheta_samples: 10' + NOTE),
    (r'sim_time: [\d.]+.*', 'sim_time: 2.0' + NOTE + ' (was 1.5: only 15 cm lookahead at 0.1 m/s)'),
    (r'trans_stopped_velocity: [\d.]+.*', 'trans_stopped_velocity: 0.03' + NOTE + ' (was 0.25 > max speed)'),
    # omni: keep heading steady (strafe along the path) instead of turning the nose along it
    (r'critics: \["RotateToGoal".*', 'critics: ["RotateToGoal", "Oscillation", "BaseObstacle", "PathDist", "GoalDist", "Twirling"]'
     + NOTE + ' (was + PathAlign, GoalAlign)\n      Twirling.scale: 10.0'),
    # velocity smoother: same limits as DWB
    (r'max_velocity: \[.*', 'max_velocity: [0.10, 0.10, 0.25]' + NOTE),
    (r'min_velocity: \[.*', 'min_velocity: [-0.10, -0.10, -0.25]' + NOTE),
    (r'max_accel: \[.*', 'max_accel: [0.3, 0.3, 0.6]' + NOTE),
    (r'max_decel: \[.*', 'max_decel: [-0.3, -0.3, -0.6]' + NOTE),
]
for pat, new in edits:
    s, n = re.subn(pat, new, s)
    assert n == 1, f'{pat}: {n} matches'
open(path, 'w').write(s)
print('applied', len(edits), 'edits')
