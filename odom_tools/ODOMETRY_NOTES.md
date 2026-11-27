# iRED Robot Odometry: Working Notes

Handoff file for anyone (human or AI) continuing this work. Keep it updated.
Last updated: 2026-10-16 (evening)

## Goal
Reliable 2D odometry (`odom -> base_footprint`) for the iRED robot by fusing:
- **Wheel encoders** (4 motors, RPM feedback from the custom controller board)
- **IMU** (MPU9250 on the same board, gyro + accel)
- **2D RPLidar A1** (laser scan matching / ICP)

Visualize in Foxglove: on the robot run `ros2 run foxglove_bridge foxglove_bridge`, connect Foxglove to `ws://robotg1.local:8765`, 3D panel with display frame `odom`.

## Status (2026-10-16)
**Odometry working and calibrated; slam_toolbox ready.**
- Rotation: encoders/gyro/ICP agree within ~1.3% (motion test).
- Translation: calibrated against a lidar wall test, within about ±2% per leg.
- Drift at rest: **0.00 cm / 0.00° per 60 s** (gyro zero-velocity update + ICP gate).
- Latency: wheels → `/odom` **~3 ms** (was ~73 ms), gyro → `/ired/imu/data` ~2 ms (was ~81 ms).
- slam_toolbox (mapping + localization) configured and verified **stationary**: `map → odom` TF, map save/load.
- Driving regression after all changes **passed** (evening run): wall test ±2%; turn yaw `/odom` 63.8° vs ICP 64.0° vs EKF 63.9°; backward 0.189/0.189/0.191 m.
- Mapping: guarded explorer (`explore_map.py`) built a **partial** room map (owner asked to stop mid-run). Saved as `~/maps/ired_room_partial.{posegraph,data,pgm,yaml}` (333×255 px at 5 cm). Walls come out straight and consistent.

## Access / environment
- SSH: `ssh ired@robotg1.local` (key auth set up from the Mac `~/.ssh/id_ed25519`; password login also works)
- Raspberry Pi 5, Ubuntu 24.04 server, ROS 2 Jazzy, `ROS_DOMAIN_ID=101`
- Every non-interactive remote shell needs: `source /opt/ros/jazzy/setup.bash; source ~/ired_ws/install/setup.bash; export ROS_DOMAIN_ID=101`
- Workspace: `~/ired_ws` (NOT `/home/ired_ws`). Not a git repo. Build: `cd ~/ired_ws && colcon build --symlink-install`
- Bringup in the background: **`~/odom_tools/bringup.sh start|stop|restart|status`** (log `/tmp/bringup.log`). Interactive: `ros2 launch ired_bringup bringup.launch.py`
  - ⚠ Don't kill the launch with `pkill -f "ros2 launch ..."` over ssh: the pattern also matches the ssh command itself and kills your session. Use `bringup.sh`.
- Teleop: `ros2 run ired_teleop teleop_keyboard`. `/cmd_vel` is **TwistStamped**, not Twist.
- Devices: `/dev/ttyLiDAR -> ttyUSB0`, `/dev/ttyMicro -> ttyUSB1` (controller board, Modbus RTU 115200)
- Installed and relevant: `robot_localization`, `laser_filters`, `slam_toolbox`, `nav2_bringup`, `foxglove_bridge`. Not installed: `rf2o_laser_odometry`, `imu_tools`.
- **Backups**: original code `~/odom_tools/backup_20261016/{ired_bringup,ros2_laser_scan_matcher}`; after calibration, before the drift fix: `~/odom_tools/backup_20261016_b_calibrated/ired_bringup`

## Robot hardware model (measured by owner 2026-10-16)
- **4-wheel X-drive omni base**: wheels at the corners, rollers at 45°.
- **Wheel diameter 0.127 m** (r = 0.0635), **center-to-wheel 0.203 m**.
  - nominal `rpm_to_mps = 2π·0.0635/60 = 0.0066497045`. **In use (calibrated ×0.9832 by the wall test): `rpm_to_mps 0.0065380559`, `mps_to_rpm 152.9506644907`, effective wheel radius 0.06245 m**
  - `wheel_seperation` param = 2 × center-to-wheel = **0.406**
  - URDF wheel joints at (±0.1435, ±0.1435), i.e. 0.203 m.
  - The old values (r = 0.034, R = 0.0995) were wrong. Commands were 1.87× too fast.
  - Validated against the old motion data: encoder model vs ICP backward speed **−5.7%**, vs gyro rotation rate **+4.3%**.
- Motor index order everywhere: `[FL, FR, RL, RR]`. `speed_fb` has the **same sign** as `speed_sp`.
- Kinematics (k = rpm_to_mps, R = 0.203, a = 1/√2):
  ```
  IK:  FL = ( a·vx − a·vy + R·w)/k   FR = (−a·vx − a·vy + R·w)/k
       RL = ( a·vx + a·vy + R·w)/k   RR = (−a·vx + a·vy + R·w)/k
  FK:  vx = (√2/4)( FL − FR + RL − RR)·k
       vy = (√2/4)(−FL − FR + RL + RR)·k      # vy sign not yet verified by a strafe test
       wz = (FL + FR + RL + RR)·k / (4R)
  ```
- Motor PID (Kp=4, Ki=11, Kd=0) undershoots: wheels reach 87% of the setpoint (translation) and 78% (rotation). Odometry uses `speed_fb`, so this doesn't hurt odometry, only command tracking. Tune separately.

## Data pipeline (current)
```
controller board --Modbus 10 Hz--> modbus_serial.py
   ├─ /ired/motor/data  (MotorData: speed_sp[4], speed_fb[4] in RPM)
   └─ /ired/imu/raw     (Twist: linear = accel in g, angular = gyro in deg/s)
/ired/imu/raw -> imu.py (on arrival; ZUPT/bias from wheel stillness) -> /ired/imu/data (frame imu_link, m/s², rad/s, cov set)
/ired/motor/data -> forward_kinematics.py (on arrival) -> /ired/speed (TwistStamped, body vel, stamped at arrival)
/ired/speed + IMU yaw -> odom.py (on arrival, dt from header stamps) -> /odom (odom->base_footprint, twist cov vx/vy 4e-4, wz 2.5e-3)
   (each node keeps a 10 Hz timer only as a watchdog: publishes zeros if its input stops for 1 s)
/scan (rplidar ~7.2 Hz, frame base_scan) -> laser_filters -> /scan_filtered (4 chassis pillars removed)
/scan_filtered -> ros2_laser_scan_matcher (node icp_odometry, remapped) -> /odom_icp (odom_icp->base_footprint, cov 1e-2)
/odom_icp -> icp_gate.py (only while wheels turn) -> /odom_icp_gated
robot_localization ekf (ekf.yaml, 20 Hz, two_d_mode):
   /odom vx,vy  +  /ired/imu/data vyaw  +  /odom_icp_gated vx,vy,vyaw  -> /odometry/filtered + TF odom->base_footprint
optional: slam_toolbox (ired_navigation/launch/slam_toolbox.launch.py) on /scan_filtered -> /map + TF map->odom
TF: map -> odom -> base_footprint -> base_link -> {base_scan, imu_link, wheel_*}
```

## Changes made 2026-10-16 (all in `~/ired_ws/src`)
| File | Change |
|---|---|
| `ired_bringup/forward_kinematics.py` | Correct FK (pseudo-inverse of IK, no left-side sign flip). Param name fixed to `robot_speed_topic`. New defaults. |
| `ired_bringup/inverse_kinematics.py` | Rotation term `-R*w` changed to `+R*w` (+wz used to spin CW). New defaults. |
| `ired_bringup/odom.py` | child frame `base_footprint`. Real twist covariance. `wheel_radius` 0.0635. |
| `ired_bringup/imu.py` | Covariances set (were 0). Accel converted g to m/s². |
| `ired_bringup/param/ired.yaml` | Measured geometry (above). |
| `ired_bringup/param/ekf.yaml` | `base_link_frame: base_footprint`. IMU vyaw only. 20 Hz. |
| `ired_bringup/urdf/ired.urdf.xacro` | Added `imu_link`. Wheel positions 0.1435. |
| `ired_bringup/launch/bringup.launch.py` | ICP: remap `scan -> /scan_filtered` (the old `laser_scan_topic` param did not exist), `base_frame: base_footprint`, covariance params. |
| `ired_bringup/imu.py` (2nd change) | Zero-velocity update + gyro bias learning from wheel stillness. |
| `ired_bringup/icp_gate.py` (new) + `setup.py` + launch | ICP forwarded to the EKF only while the wheels turn. |
| `ired_bringup/param/ekf.yaml` (2nd change) | `odom1: /odom_icp_gated`. |
| `ired_bringup/forward_kinematics.py`, `odom.py`, `imu.py` (3rd change) | Event-driven: compute and publish on input arrival, stamped with measurement/arrival time; timers are watchdogs only. `odom.py` no longer resets yaw to 0 when the IMU goes stale (holds the last heading, warns). |
| `ired_navigation/param/slam_toolbox_mapping.yaml`, `slam_toolbox_localization.yaml` (new) | slam_toolbox tuned for RPLidar A1: `/scan_filtered`, `base_footprint`, 12 m range, 0.2 m / 0.2 rad node spacing, map update 2 s, no interactive mode. |
| `ired_navigation/launch/slam_toolbox.launch.py` (new) | `mode:=mapping|localization`, `map_file:=...`; lifecycle autostart, `use_sim_time` false. |
| `ros2_laser_scan_matcher/src/laser_scan_matcher.cpp` + `.h` | New params `twist_cov_xy`, `twist_cov_yaw`, written into pose and twist covariance (were all 0). |

## Measurements
Stationary, before fixes (30 s):
| Item | Value |
|---|---|
| Modbus / IMU / motor / FK / odom rate | 10.0 Hz |
| Lidar `/scan`, `/odom_icp` rate | ~7.2 Hz |
| Gyro z bias / noise | ≈ −0.01 deg/s, std 0.12 deg/s (units deg/s, quantized ~0.03) |
| Accel z | 1.000 (**units g**) |
| Integrated yaw drift at rest | 0.07–0.54 deg/min (firmware calibrates gyro at startup) |
| Encoder RPM at rest | exactly 0 |
| ICP at rest | pose jitter ±1 cm. Twist noise std 0.01 m/s with **spikes up to 0.3 m/s**, because velocity = pose diff / 0.14 s |
| Scan | 720 beams, ~520–560 valid, 0.15–12 m |
| CPU | load 0.7, 56 °C, not throttled |

Stationary, after fixes (40 s): `/odometry/filtered` drift **0.01 cm**, yaw +0.1°, twist vx std 0.0002 m/s. (With ICP cov 4e-4 it drifted ~3 cm from ICP velocity spikes. That's why ICP is now 1e-2.)

Motion test before fixes (old code, cmd vx −0.10 then wz +0.5):
```
vx-  sp RPM [-19.86 +19.86 -19.86 +19.86]  fb [-17.46 +17.20 -17.31 +17.26]  FK vx=+0.001 wz=-0.619 (WRONG)  ICP vx=-0.154  gyro -0.008
wz+  sp RPM [-13.97 x4]                    fb [-10.93 -10.82 -10.94 -10.90]  FK vx=+0.078 wz=-0.001 (WRONG)  ICP wz=-0.414  gyro -0.373
```

Motion test AFTER fixes (cmd vx −0.10 for 3 s, then wz +0.5 for 3 s):
```
vx-  sp [-10.63 +10.63 -10.63 +10.63]  fb [-8.52 +7.81 -8.40 +8.38]
     FK vx=-0.081   ICP vx=-0.055 vy=-0.024   EKF vx=-0.067   gyro -0.006
     displacement: /odom 0.197 m (yaw -0.8°) | /odom_icp 0.177 m
wz+  sp [+15.26 x4]                    fb [+12.05 +11.73 +11.89 +11.86]
     FK wz=+0.380   gyro +0.385   ICP wz=+0.442 (mean of spiky velocity)   EKF wz=+0.380
     displacement yaw: /odom +63.1° | /odom_icp +62.3° | /odometry/filtered +63.2°
```
- **Turn direction fixed**: +wz is now CCW. FK vs gyro rate within 1.3%. Total yaw from all three sources within 1.3%.
- FK no longer mixes translation and rotation (vx- gives wz ≈ 0; wz+ gives vx ≈ 0).
- PID tracking is still ~80% (commanded 0.10 m/s, got 0.081).

## Translation scale: measured by lidar wall test (2026-10-16)
Robot square to a flat wall 0.72 m ahead (3 mm flatness, 48 beams, scan-to-scan std 0.2 mm). Drove 0.27 m forward at 0.08 m/s and back:
```
forward: wall 0.7209 -> 0.4325 m, truth 0.2884 m | /odom 0.2955 (+2.5%) | /odom_icp 0.2866 (-0.6%) | filtered 0.2965 (+2.8%)
return:  wall 0.4325 -> 0.7180 m, truth 0.2855 m | /odom 0.2909 (+1.9%) | /odom_icp 0.2849 (-0.2%) | filtered 0.2921 (+2.3%)
```
After correcting for the ~5° path angle to the wall normal (lidar measures only the perpendicular part): **encoders read +1.4…+2.0% high**. ICP is within 0.6% here, at a good spot with a close flat wall. The earlier 10% ICP/encoder gap was ICP being poor in an open area.
**Calibration APPLIED 2026-10-16:** `rpm_to_mps` scaled by 0.9832, giving `rpm_to_mps 0.0065380559`, `mps_to_rpm 152.9506644907`, odom `wheel_radius 0.06245` (effective rolling diameter 12.49 cm vs 12.7 nominal, typical for omni rollers). The return position matched the start within 2.9 mm.

**Confirmation run after calibration** (same spot, angle-corrected):
```
                 forward leg   return leg   mean
before cal       +2.03%        +1.39%       +1.71%
after cal        +0.58%        +2.38%       +1.48%
raw after cal:   fwd truth 0.2882 | /odom 0.2916 | /odom_icp 0.2843 (-1.3%) | filtered 0.2924
                 ret truth 0.2790 | /odom 0.2876 | /odom_icp 0.2821 (+1.1%) | filtered 0.2885
```
The forward leg improved as expected (−1.45 points). The return leg got worse, and its "truth" changed by 2.3% between runs (0.2855 vs 0.2790), while the forward truth repeated to 0.2 mm (0.2884 vs 0.2882). The robot also came back 9.2 mm short of its start this time (2.9 mm before). Most likely the return-leg measurement is noisier: the robot drifts ~1.5° per leg, so the beams hit different parts of the wall, and a small sideways slip isn't captured. **Conclusion: translation is now within about ±1–2.5% per leg. The single-run resolution of this test (~±1%) isn't enough to tune further.** Next refinement: repeat 3–5 runs and average, or use only forward legs.

Older notes for history: before the wall test, encoders said 0.197 m backward and ICP said 0.177 m (−10%). Ground-truth options considered:
- **Lidar wall test** (no extra hardware): park the robot facing or backing straight at a flat wall ~1 m away, drive straight, and compare the change in the raw `/scan` range at the beam pointing at the wall (median of ±3° around 0 or π) with `/odom` and `/odom_icp` displacement. Lidar range accuracy is ~1% at 1 m.
- Floor tiles of known size, or a sheet of A4 paper (297 mm) as a ruler.
If the encoders read high, scale `rpm_to_mps` down (the effective rolling diameter of omni wheels is often smaller than nominal). If ICP reads low, it's the scan matcher (keyframe/corridor geometry).

## Known remaining issues / ideas
0. **FIXED 2026-10-16: EKF drift at rest.** (was:) At the second test spot (open area, nearest surfaces 1–2.4 m) `/odometry/filtered` moved **2.4 cm in 20 s** (mostly y) while `/odom` didn't change at all. A biased ICP velocity leaks in even at cov 1e-2 (a 0.002 m/s bias integrates to cm). The first spot showed 0.01 cm / 40 s, so it depends on the environment. Fix options: (a) raise ICP twist cov further, or fuse only ICP `vyaw` and not `vx/vy`; (b) gate ICP when the wheels report zero speed; (c) recommended: drop ICP from the EKF and use slam_toolbox for `map -> odom` correction.
   **Fix applied:** (1) `imu.py` zero-velocity update: when all wheels are below 0.5 RPM for 1 s (with fresh motor data), it learns the gyro bias (EMA α = 0.02) and publishes yaw rate 0. While moving it publishes gyro minus the learned bias. Params `still_rpm`, `still_settle`, `bias_alpha` in `ired.yaml`. (2) New node `icp_gate.py` (`icp_gate_node`): forwards `/odom_icp` to `/odom_icp_gated` only while any wheel is above 0.5 RPM (+0.5 s hold). The EKF `odom1` now reads `/odom_icp_gated`; `/odom_icp` is unchanged for viewing.
   **Result, same spot, 60 s at rest:** before: `/odom` yaw −1.02°, filtered 0.03 cm / −1.06°. After: `/odom` and `/odometry/filtered` **0.00 cm, 0.00°**. `/odom_icp_gated` is silent at rest.
   **Not yet verified:** (a) the gated ICP while moving (motors were off afterwards); (b) the open-area spot where the 2.4 cm/20 s drift was seen; (c) the learned bias while turning. Edge case: if Modbus reads fail, `modbus_serial.py` publishes `speed_fb = 0`, so imu.py would treat the robot as still. Acceptable because no motion control works then either, but worth knowing.
1. Translation scale: see above.
- **Robot "front" vs lidar:** +x (odometry/cmd_vel forward) = lidar angle 0. The X-drive base looks symmetric, so it's easy to place it 90° off. At the 2nd wall attempt the wall the owner meant as "front" was at lidar +90° (robot's left). Confirm with the 45° sector summary in `wall_test.py --preflight`.
2. vy (strafe) sign untested. Add a `vy+` segment to `motion_check.py` when there's room.
3. **FIXED 2026-10-16:** Latency. (was:) Each stage ran its own 10 Hz timer and stamps with `now()` at publish, up to ~200 ms lag. Better: compute FK and odom in the modbus read callback, stamp at serial read time.
4. ICP velocity is noisy because it differentiates the pose over one scan period. Options: (a) keep its low weight (current); (b) feed ICP **pose** to the EKF with `odom1_differential: true`; (c) better: use wheel+gyro EKF as `odom`, and run **slam_toolbox** (installed) for scan-matching drift correction `map -> odom`. That's the standard architecture.
5. EKF prints one `Failed to meet update rate` at startup (harmless) and `parameter 'imu1' is not initialized` (from Foxglove param polling, harmless).
6. Motor PID undershoot (87%/78%). Tune via `/ired/pid/tuning` service.
7. Unused files `odom_.py`, `__odom.py` can be deleted.

## SLAM (slam_toolbox), added 2026-10-16
Standard ROS layering (REP-105): the EKF gives smooth, continuous `odom -> base_footprint`, and slam_toolbox scan-matches against a map and publishes `map -> odom` to remove long-term drift.
```
# after bringup is running:
ros2 launch ired_navigation slam_toolbox.launch.py                     # mapping: drive around slowly
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: /home/ired/maps/ired_map}"
ros2 run nav2_map_server map_saver_cli -f /home/ired/maps/ired_map --ros-args -p save_map_timeout:=15.0   # .pgm/.yaml for Nav2
ros2 launch ired_navigation slam_toolbox.launch.py mode:=localization map_file:=/home/ired/maps/ired_map
```
- Verified stationary: mapping node `active`, `/map` published (5 cm), `map->odom->base_footprint` resolves, no warnings, **5.7% CPU / 60 MB**. Serialized the pose graph and reloaded it in localization mode (`active`, TF OK). `map_saver_cli` needs `save_map_timeout:=15.0` (the default 2 s timed out).
- `~/maps/ired_map.*` on the robot is a **test map from one standing spot only**. Re-map by driving around before using it.
- Foxglove: 3D panel with display frame `map`, add the `/map` topic.
- Existing Nav2 setup (`navigation.launch.xml`, `navigation.yaml`, not touched): (a) it starts a **second** `scan_to_scan_filter_chain` with `param/laser_filters.yaml`, which **does not exist** in ired_navigation, and bringup already runs the filter, so remove that node or point it at `ired_bringup/param/laser_config.yaml`; (b) it uses `base_link` as the robot frame (works, but `base_footprint` matches the odometry); (c) `slam.launch.xml` uses Cartographer, which is **not installed**, so use `slam_toolbox.launch.py` instead; (d) the X-drive base is holonomic, so check that the Nav2 controller/AMCL motion model is set to omni. `ired_navigation` is a git repo with uncommitted owner changes; the new slam_toolbox files are untracked and not committed.

## Evening session (2026-10-16): driving regression + mapping
- **Wall test:** angle-corrected encoder error fwd +2.1%, return +0.3%; ICP +0.8% / +0.3%. No regression.
- **Motion test, first run:** yaw `/odom` 60.8° vs ICP 63.2°. Cause: the ZUPT zeroed the gyro at the start of a turn, because wheel feedback (10 Hz Modbus) lags the gyro by up to one cycle. **Fix:** `imu.py` treats the robot as still only if the wheels are stopped **and** |gyro − bias| < `still_gyro_dps` (0.6 deg/s, 5× noise). Rerun: 63.8 / 64.0 / 63.9°. Drift at rest still 0.00.
- `motion_check.py` switched to a background executor (was `spin_once`).
- **Lidar pillar filter widened 3° per side** (`ired_bringup/param/laser_config.yaml`): the rear-right pillar edge (−138.1°) was 0.5° inside its window. Raw pillar extents at rest: FR −49.2…−42.7°, RR −138.1…−131.1°, RL 130.6…139.1° (the FL pillar wasn't visible in that capture).
- **explore_map.py** got 2 safety stops ("obstacle 0.24 m while turning"), both before the filter change and once after. A 30 s logged turn and the third run showed nothing under 0.30 m (one 0.312 m return at +81.6° during driving). The cause is not confirmed: likely a sporadic single-beam lidar return or a real passer-by. The stop message now reports range and body angle. Possible improvement: require 2 adjacent beams or 2 consecutive scans before stopping (adds ≤0.14 s, ~1.4 cm at 0.1 m/s).
- Third run: start spin + legs 1–2 done, interrupted by the owner during leg 3. The wheels stopped via the inverse_kinematics 1 s command timeout. **Bug:** a second Ctrl-C during `finally` interrupted `explore_map.stop()`; it should catch KeyboardInterrupt around the stop. Robot is now ~2 m from the wall-test spot.
- ⚠ **SSH pitfall again:** `pgrep -f "odom_tools/explore_map.py"` / `pkill` inside `ssh '...'` matches the ssh command's own argv and kills the session. Use `ps -eo pid,args | grep -E "[e]xplore_map"` **in a command line that does not contain the plain name**, or kill by saved PID.

## Plan
- [x] Phase 0: explore code, stationary check
- [x] Phase 1: motion test with old code: found FK swap, IK rotation sign, geometry
- [x] Phase 2: fix TF frames, FK, IK, geometry
- [x] Phase 3: ICP on `/scan_filtered`, covariances
- [x] Phase 4: EKF config
- [ ] Phase 5: validation while moving
  - [x] re-run `motion_check.py` (backward + turn): rotation verified, translation scale open
  - [x] lidar wall test for translation ground truth: encoders +1.7%, so the calibration was applied
  - [x] re-run `wall_test.py` after calibration: forward leg +0.6%, return leg +2.4%. Spread between legs (~±1%) is now larger than the remaining bias. Run it 3–5× and average before any further tweak.
  - [x] fix EKF drift at rest (issue 0): ZUPT in imu.py + icp_gate; 0.00 cm / 0.00° per 60 s
  - [ ] re-run motion_check / wall_test once to confirm nothing regressed while moving (gate + bias-corrected gyro)
  - drive exactly 1.0 m (tape), compare `/odom`, `/odom_icp`, `/odometry/filtered`
  - rotate 360° in place, compare yaw
  - ~1 m square back to start, measure return-to-start error
- [x] Phase 6: latency fix (issue 3) and slam_toolbox, both verified stationary
- [x] Phase 7a: motion_check + wall_test regression after all changes: pass (after the ZUPT gyro-gate fix)
- [~] Phase 7b: map the room: partial map saved (`~/maps/ired_room_partial`), stopped by owner
- [ ] Phase 7c: finish mapping (continue from the partial pose graph or re-run `explore_map.py`, or teleop), strafe (vy) test, square loop test in `map` frame

## Helper scripts (`~/odom_tools/` on robot; copies in `tools/` next to this file)
- `bringup.sh start|stop|restart|status`: background bringup with safe stop.
- `static_check.py [sec]`: robot still. Prints rates, gyro bias, yaw drift, encoder noise, drift and covariance of each odom source, scan info.
- `motion_check.py`: **moves the robot.** −0.10 m/s backward 3 s, then +0.5 rad/s turn 3 s. Prints mean commanded RPM, measured RPM, FK twist, ICP twist and gyro per segment. `--dry` prints the plan only.
- `wall_test.py [--preflight]`: translation ground truth. `--preflight` = checks only, **no motion**: topic rates, no other `/cmd_vel` publisher, wheels stopped, gyro still, level, 360° closest-range summary, wall distance (0.7–1.8 m), squareness (≤6°), flatness, front/rear/side clearance. Without the flag it runs the preflight, and only if everything passes drives up to 0.40 m toward the wall at 0.08 m/s and back again, with live safety stops (front/rear < 0.38 m, sides < 0.28 m, heading change > 8°, stale lidar, wheels not turning, another `/cmd_vel` publisher, timeout). Prints lidar-measured distance vs `/odom`, `/odom_icp`, `/odometry/filtered` for each leg.
  - Lesson: `rclpy.spin_once` in a loop starves subscriptions (only 4 of ~21 scans received in 3 s). `wall_test.py` spins an executor in a background thread. `motion_check.py` and `static_check.py` still use `spin_once`; switch them over too.
- `turn_to.py <deg> [--check]`: **moves the robot** (in-place turn, + = CCW). Closed loop on gyro, 0.3 then 0.2 rad/s, ±3° accuracy. `--check` = clearance/state only. Requires ≥0.45 m free all around; stops if anything comes within 0.35 m.
- `find_walls.py`: no motion. Lists flat walls within 3 m: perpendicular distance, direction (0 = front, + = left) and the turn needed to face each. Use it to position the robot for `wall_test.py`.
- `drift_check.py [sec]`: robot still, no motion. Drift, worst excursion and yaw change of `/odom`, `/odom_icp`, `/odometry/filtered`.
- `latency_check.py [sec]`: no motion. Arrival-time latency along motor → FK → odom → EKF and raw IMU → IMU, plus header-stamp age.
- `explore_map.py [--check]`: **moves the robot.** Needs bringup + `slam_toolbox.launch.py`. Spin 360°, up to 4 legs ≤1 m toward the most open direction (within 2.5 m of start, ≥0.6 m from visited points), 360° spin at each stop, then retraces to the start. Safety: front < 0.45 m / sides < 0.30 m, stale lidar/odom/gyro, wheels not turning, another `/cmd_vel` publisher, timeouts, map→odom TF lost. 0.10 m/s, 0.30 rad/s.
- `startup_watch.py [sec]`: start before bringup. Prints any odometry twist above threshold (finds spikes).

## Log
- 2026-10-16: Set up key SSH. Read all code. Stationary check. Found TF split, FK/IK mismatch.
- 2026-10-16: Motion test (owner asked for backward + turn instead of forward/left). First run: motors unpowered. Second run: FK swaps translation and rotation; IK rotation sign inverted; geometry ambiguous.
- 2026-10-16: Owner measured wheel Ø 12.7 cm, center-to-wheel 20.3 cm, which fits the gyro/ICP within ~5%. Backed up code, applied all fixes in the table above, rebuilt. Stationary result: TF tree connected, filtered drift 0.01 cm / 40 s. Lowered the ICP weight after seeing its velocity spikes.
- 2026-10-16: Motion test with the fixed code: rotation verified (3 sources within 1.3%, CCW correct), encoders vs ICP translation differ by 10%. `motion_check.py` now also prints EKF twist and per-segment displacement.
- 2026-10-16: Wrote `wall_test.py`. Preflight (no motion): robot state all PASS (topics healthy, wheels stopped, gyro still, tilt 0.6°, EKF yaw +63.5°). Wall checks FAIL: no flat wall in front (closest ahead 1.69 m, beams scattered; objects ~0.53–0.58 m on the left side). Waiting for the robot to be placed facing a flat wall 0.8–1.5 m away.
- 2026-10-16: Owner placed the robot "facing a wall ~1 m". Preflight run 1 failed on motor/IMU topics at 0 Hz (DDS discovery delay of a fresh node; the topics were fine). Fixed: preflight now waits for all topics (2.8 s). Run 2: robot state all PASS, but the wall is at **0.99 m on the robot's left** (+y). Front has nothing within ~2 m. Robot needs a 90° CCW rotation. Also found the EKF drifting at rest here (issue 0).
- 2026-10-16: After the owner's "90° CCW" turn, the gyro/EKF showed only +16° (96.7° → 112.8°). Preflight still failed (no wall straight ahead; robot did not move). New tool `find_walls.py` (no motion, RANSAC line fit over 5 scans) found the intended wall: **0.72 m away at +66° (left of front)**, 2.3 m long, 9 mm flat. Robot must turn +66° CCW to face it. Fixed the core dump on exit in `wall_test.py` (join spin thread).
- 2026-10-16: New `turn_to.py` (gyro closed-loop in-place turn with clearance checks). Clearance check passed (closest 0.71 m). Turned +66° CCW, and the gyro measured +68.9°. `find_walls.py` then showed the wall at 0.72 m, −2.4°. Wall-test preflight all PASS. **Wall test run: encoders +1.4…2.0% high, ICP within 0.6%** (see "Translation scale"). No safety stops.
- 2026-10-16: Applied the encoder calibration (×0.9832) in `ired.yaml` and the code defaults of `forward_kinematics.py`, `inverse_kinematics.py`, `odom.py` (+ `wheel_radius` 0.06245). Rebuilt and restarted. Live params verified with `ros2 param get`. `wall_test.py --preflight` all PASS (wall 0.716 m, +4.9°). Not yet confirmed by a moving wall test.
- 2026-10-16: Full wall test after calibration: forward +0.6%, return +2.4% (angle-corrected), mean +1.5% (was +1.7%). Forward leg confirms the change; return leg noisier. Left calibration as is. Translation ≈ ±2%, rotation ≈ ±1.3%.
- 2026-10-16: Drift fix (issue 0). Baseline at the wall spot (60 s): filtered 0.03 cm, yaw −1.06° (gyro bias). Added ZUPT/gyro-bias learning to imu.py and the icp_gate node. After: 0.00 cm / 0.00°. Owner then turned the motors off and left. **Next session: stationary work only until the owner says motors are on.**
- 2026-10-16: (motors off, stationary only) **Latency fix**: baseline motor→/odom 73 ms, IMU 81 ms (phase-dependent, up to ~100 ms per stage). Made FK/odom/IMU event-driven; now 3 ms / 2 ms. Drift at rest still 0.00. Also fixed `odom.py` resetting yaw to 0 on IMU timeout.
- 2026-10-16: **slam_toolbox** configs + launch in ired_navigation. Verified stationary: mapping active, /map, TF map->odom, serialize to `~/maps/ired_map`, reload in localization mode, Nav2 pgm saved. Noted Nav2 launch issues (missing laser_filters.yaml, duplicate filter node, Cartographer not installed).
- 2026-10-16 (evening): Motors back on. Regression passed after the ZUPT gyro-gate fix. Widened the pillar filter. Wrote `explore_map.py`. Partial room map saved; mapping stopped at the owner's request. Bringup still running, slam_toolbox stopped.
- 2026-10-16: Added `~/ired_ws/CLAUDE.md` (compact working guide for AI agents: env, run commands, architecture, gotchas, safety rules). Added `render_map.py` (map .yaml/.pgm → annotated PNG).
- 2026-10-20: Uploaded new `explore_map.py` (5x5 m rectangular field fence via `--start-x/--start-y/--start-yaw`, full-path fence check in planning, live stop 0.20 m from the field edge, Ctrl-C-proof zero /cmd_vel; old copy in `backup_20261020/`). Not yet run on the robot. Plan in `~/odom_tools/TASKS.md`. Bringup started.
- 2026-10-20: First runs on the ILC field (Cartographer slam.launch.xml). explore_map leg 1 stopped by the fence (odom 0.49 m vs real ~0.18 m: heavy wheel slip on the field surface). New `guided_drive.py` (one guarded move per call, distance on the SLAM pose, ramped speed, slip abort): turn -84 exact; fwd 0.5 stopped by slip (odom 0.22 vs SLAM 0.08) and the robot yawed +15 deg (gyro and SLAM agree) despite full heading correction -> suspect traction/mechanical (wheel not loaded on uneven floor?). Partial map: `~/maps/ilc_field_partial_20261020.{pgm,yaml}`.
- 2026-10-20: First Nav2 goal on the ILC field: nav2_bringup navigation_launch.py (no AMCL/map_server) on Cartographer /map, params copy /tmp/nav2_carto.yaml (collision_monitor PolygonStop 0.35 m on, goal_checker xy 0.10, bt default_server_timeout 500 ms; composition on with a manually started nav2_container). 1st try aborted (bt 20 ms server timeout, Pi load 13.9). 2nd: map goal (0.60, 0.09, -45) SUCCEEDED in 31 s, 0.06 m off, yaw 13 deg off; stalled at 0.09 m for ~14 s (Failed to make progress -> 1 recovery). Wheel slip still unexplained.
- 2026-10-20: (owner OK) Backups in `~/odom_tools/backup_20261020/{ired_bringup,ired_navigation}`. **odom.py twist cov vx/vy 4e-4 -> 4e-2** (field wheel slip; EKF now ~80% ICP while moving; note pcov is not fused by the EKF). **ired_navigation**: `navigation.launch.xml` new args `map_path` (any map yaml) and `use_scan_filter` (default false: bringup already filters); `navigation.yaml` inflation 0.20 -> 0.35 (local+global, >= inscribed 0.31), collision_monitor PolygonStop on r 0.35, PolygonSlow on r 0.50, bt_navigator default_server_timeout 500 ms. Map saved `~/maps/ilc_field_20261020` (Cartographer, partial). Running: `ros2 launch ired_navigation navigation.launch.xml map_path:=/home/ired/maps/ilc_field_20261020.yaml` + /initialpose (0.57, 0.135, -34.5 deg); AMCL agreed within 1 cm / 1 deg. Not yet driven with the new covariance. docking_server also publishes /cmd_vel directly (bypasses collision_monitor; only matters if docking is used). Not committed.
- 2026-10-21: Odometry comparison setup: `odom_compare_setup.sh` (extra EKFs enc_old / noenc_gated / noenc_raw, no TF) + `odom_compare.py` (one guarded move, all estimators logged to `odom_compare_log.jsonl`, tape = ground truth). At rest 40 s: gated variants 0 drift, noenc_raw 0.5 cm, icp 0.6 cm. **noenc_gated diverges** (no velocity input at rest; jumped ~30 m) -> not viable. Direct wheel test 20 RPM 0.6 s: FL and RR fb ~0 (before the owner fixed motor power); after the fix, 1 m leg: FL erratic stick-slip (fb 0 -> 6.5 -> 0 within 0.2 s, mean 21 % of sp), FR/RL/RR 62-74 %, all wheels ~1.5-2 s rise time (PID Kp 4 Ki 11 Kd 0). Robot yawed 9 deg with heading hold saturated (wz cap 0.15). odom_compare drive loop now line-tracking: heading K 2.0 cap 0.40 rad/s (gyro) + sideways K 1.5 cap 0.04 m/s (ICP), progress = projection on the start line; offline sim with erratic FL: lateral 0.19 m (old) -> 0.01 m (new). Lidar filter: box filter filter5 (base_scan x 0.28-0.47, y 0.12-0.25) for a thin robot-mounted part at +26 deg; a swinging cable still shows at +20 deg 0.33 m. Backup `backup_20261020/laser_config.yaml.20261021`.
- 2026-10-21: **Odometry comparison vs tape, 5 legs** (fwd 0.565/1.0, back 1.0, strafe L 0.57, R 0.55; all wheels 84-93 % tracking): RMS error encoder 4.0 cm, ICP pose 2.9, enc_old EKF (enc cov 4e-4) 3.8, **enc_now EKF (enc cov 4e-2) 7.2**, noenc_raw 9.7; noenc_gated diverges. Fusing ICP velocity over-counts 11-15 % on 1 m legs. Recommendation: keep encoder in EKF, revert odom.py twist cov to 4e-4. First verified strafe: vy sign correct. Full table: `odom_compare_results.md`. Lidar box filter5 now x 0.10-0.47, y 0.08-0.25 (loose robot part at +19..+25 deg).
- 2026-10-21: **Circle test** (odom_compare.py circle 0.5, heading fixed, slide left 0.5 m then one CW lap steered on ICP; plot_circle.py): deviation from the ideal circle max / rms: encoder 1.6 / 0.7 cm, enc_old 1.7 / 0.7, **enc_now 11.9 / 6.9**, noenc_raw 16.3 / 9.6, noenc_gated diverged. All estimators: end ~2.8 cm forward of the slide point (tape closure not measured). Same conclusion as the straight legs: ICP-velocity fusion over-counts; encoder (cov 4e-4) is good when all wheels drive. Owner kept cov 4e-2 for now. Extra EKFs stopped; bringup left running.

### 2026-10-22 Field map + Nav2 smooth tune + hands-free localization
- New map ~/maps/ilc_field_20261022 (.yaml/.pgm/.pbstream), Cartographer slam.launch.xml, manual teleop.
- navigation.yaml (backup ~/odom_tools/backup_20261022/navigation.yaml), DWB + velocity_smoother:
  acc 1.0 -> 0.3 m/s2 (theta 1.5 -> 0.6), sim_time 1.5 -> 2.0, trans_stopped_velocity 0.25 -> 0.03,
  vtheta_samples 20 -> 10, critics: dropped PathAlign/GoalAlign, added Twirling (10) so the omni base
  keeps its heading; smoother limits [0.10,0.10,0.25]. Reason: motors reach 0.1 m/s in ~1.5 s, old
  limits let DWB pick speeds the wheels could not follow; align critics wobbled the heading.
- auto_localize.sh: AMCL global loc (stationary) lands within ~0.6 m / 12 deg only (particles collapse
  without motion, 38% scan-on-wall); local scan-to-map refine fixes it (75%). nav_restart.sh <map.yaml>
  restarts Nav2 keeping the pose (saved from TF). nav_smooth_rec.py <s> <label> scores a run.
- Test (nav_smooth_tune2): goal succeeded; travel 1.3 m at a steady 0.092 m/s, max cmd step 0.015 m/s,
  heading held (wz ~0) while driving, then a 10 s rotate-in-place at 0.25 rad/s to the goal yaw. The earlier
  jerk (tune1, 252 stop-go) was teleop_keyboard left open, publishing zero /cmd_vel at 10 Hz: close teleop before Nav2.

### 2026-11-12 Exploration: camera + MPS marker detector
- Webcam Logitech C270 on /dev/video0, MJPG 1280x720 ~7 fps in mps_detector.py. Mount: 0.20 m ahead of centre, 0.32 m high, facing front.
- Markers are ArUco DICT_ARUCO_ORIGINAL, 7 cm (rulebook p.4-5): CS1 in 102 / out 101, BS in 122 / out 121. Confirmed id 121 on a real box.
- Calibration: try1 8x6 board 25 mm, 2.06 px rms (views only top third). c270_calib_used.yaml = try1 fx/fy x 1.40/1.47
  (tape check: box 1.40 m from camera, detector 1.47 -> 1.405 m after). Distortion not used. Proper recalibration still open.
- mps_detector.py: tag -> box centre (0.10 m behind tag) -> map -> field (field_frame.json) -> zone C_Zxy + rotation (45 deg steps).
  ASSUMPTION: rotation = direction the input side faces. Verify on the RefBox frontend.
- Lidar (0.35 m plane) cannot see the 0.30 m MPS boxes: Nav2 will not avoid them unless added to the costmap.
- Lab refbridge (mqtt_forward.py) only forwards <ip>/pose; <ip>/machine_report from ired_refbox is dropped.
- 2026-11-12 Home re-recorded by hand placement: map (-4.50, 0.93, 49 deg), 83% scan on walls (old Oct-22 home kept in
  home_pose_20261022.json; it sits in a pocket Nav2 cannot plan into). global_match.py = brute-force scan-to-map
  localization (35 s on the Pi), used when AMCL is lost. rth.py record|check|go = return to home with localization check,
  path plan, nearest-reachable fallback and --avoid x,y for MPS boxes the lidar cannot see.

### 2026-11-12 Stuck-near-wall fixes (Nav2 + runners). Backups: backup_20261112/navigation*.yaml
- Narrow-gap fix: no Spin recovery (param/navigate_to_pose_no_spin.xml, BackUp 0.15 m @ 0.05), progress allowance 20 s.
- Inflation 0.35 -> 0.55 m, cost_scaling 12 -> 4 (both costmaps); DWB BaseObstacle.scale 0.02 -> 0.2 (keep centred).
- Collision monitor: fixed PolygonStop removed from polygons; VelocityPolygonStop holonomic: rotate (octagon r 0.44,
  |v| < 0.02) + front/left/back/right (footprint + 1 cm sides, + 10 cm in the travel direction). Moving away is allowed.
- omni_escape.py: self_check (lidar points inside the footprint = something on the robot in the lidar plane; aborts
  rth/mission), escape (slide 10 cm to the most open of 16 directions, square footprint sweep, live check),
  go_with_escape (abort/timeout -> escape -> retry, max 2). Used by rth.py and mission1_mock.py.
- Mission 1 mock run 1 (seed 1112): stuck in the 0.85 m corridor gap at (-2.9, 2.2), 0/12. Cause: circle stop zone +
  Spin recovery. Then RTH blocked by points inside the footprint (rear-right, y -0.19; later right edge y -0.30).
- 2026-11-13 Corridor stall (controller would not progress with local inflation 0.55/scale 4): local costmap
  0.40/10, BaseObstacle 0.05, PolygonSlow footprint+6 cm, progress radius 0.05 (backup navigation_before_corridor_20261113.yaml).
  Home re-recorded at corridor top (-3.02, 2.62, -129 deg). Mock mission 1 seed 1113: 12/12 zones, 315 s total,
  19.4 s/point, stop error mean 13 cm / max 20 cm (goal tolerance 0.25 m), returned home 21 cm off. No escapes needed.
- 2026-11-13 Mock mission 1 seed 2026: 12/12, 320 s, 19.3 s/point, stop error mean 14 cm / max 32 cm, home 24 cm off.
  Started at 62-63% localization (--min-match 58): the corridor-top home scores lower than at recording (71%);
  the global search cannot confirm there (field corners look alike), AMCL had tracked the previous run.
- 2026-11-13 Field frame (field_frame.json): 5x5 square fitted to the walls of ilc_field_20261022, oriented so the
  START corridor = C_Z31..C_Z51 (Z31 at its opening, home in Z31) and red C_Z32 just outside. The TA built the
  practice field differently from the rulebook diagram (opening at the Z31 end, not Z51).
- 2026-11-13 explore_mps.py first run (mock report): both boxes found from C_Z32 in 26 s of exploring.
  Reported C-BS C_Z34 rot 270 (44 sightings, input side), C-CS1 C_Z13 rot 180 (11 sightings, output side, field x 0.91 =
  9 cm from the zone edge). Owner: boxes at C_Z13 and C_Z34 -> both zones correct. Rotation not yet checked.
  Return home took 131 s with one escape (timeout near the corridor).
- 2026-11-13 New map ilc_field_20261113_walls (.pgm/.yaml) = ilc_field_20261022 + outer field walls drawn along the
  measured real wall lines (left x 0.04, right x 5.32, bottom y 0.01, top y 5.14 in the field frame: the real field is
  5.28 x 5.13 m), 1 m gaps left open where the owner says walls are missing (top @Z55, left @Z13, right @Z51, bottom @Z21).
  Old map untouched. Global search margin went from 1-5 points to 12 points. Nav2 now runs on the new map.
  Same map frame as before, so field_frame.json and home_pose.json still apply.
- 2026-11-13 17:10 Lidar was re-plugged during repair (ttyLiDAR -> ttyUSB2), so there were no scans until a bringup restart.
  Nav2 was restarted on ilc_field_20261113_walls. Robot placed in C_Z55: global search #1 = C_Z41 at 81% (wrong),
  #2 = C_Z55 at 78% (owner confirmed: field (4.79, 4.66), heading 138 deg). Refined to 73-75%. Near-tie between the
  START-side corner and the Z55 corner (top gap), so global search alone is NOT trustworthy there; use a zone hint or
  the current AMCL pose (rth.ensure_localized does the latter).
- 2026-11-13 17:20 laser_config.yaml: added filter6 rear_right_part (box in base_scan x -0.37..-0.24, y -0.31..-0.18),
  owner-approved. 2 returns at -142 deg / 0.38 m (just past the filter3 pillar window) failed the RTH self-check
  after the repair. Backup: backup_20261113/laser_config_before_rr_box_1715.yaml. After it: self-check clear, and
  rth check from C_Z55 passes (4.92 m path).
- 2026-11-13 17:25 rth.py go from C_Z55 on the walled map: 4.92 m in 79 s, no escapes, stopped 4 cm / 12 deg from home.
- 2026-11-13 17:35 explore_mps run (walled map), owner layout: box at C_Z21 arrow +y, box at C_Z44 arrow -x.
  New guard in explore_mps: skip viewpoints within 0.7 m of a seen box. Result after 66 s (both "confirmed" from C_Z32):
  BS C_Z21 rot 270, 60 sightings, both sides -> zone RIGHT. CS1 C_Z54 rot 0, field (4.38, 3.24), 6 sightings,
  output only, ~2.5 m range -> zone WRONG (real C_Z44). Both rotations = arrow + 180, i.e. the owner arrows mark
  the OUTPUT side this time. Problem: far, few sightings count as confirmed. Return home needed 1 escape (125 s).
- 2026-11-13 17:55 explore_mps: viewpoints are now picked by coverage (greedy set cover on a 0.5 m grid of open spots;
  model: tag readable within 2.0 m and 50 deg off its normal, every box zone x 8 rotations, C_Z32 counted as seen).
  6 views + C_Z32 cover 160/168 cases (the rest: corner boxes with both tags facing walls). Owner chose 2 m / 50 deg
  without measuring. mps_detector: CONFIRM_RANGE 1.5 m. Only sightings within 1.5 m confirm a box, and the
  estimate uses close sightings once there are 5 or more (a far one triggers the approach). Backups:
  backup_20261113/explore_mps_before_coverage.py, mps_detector_before_closeconfirm.py. check PASS.
- 2026-11-14 ROTATION CONVENTION SETTLED (local RefBox on the Mac, ~/refbox_local, exploration_easy):
  rotation = direction the INPUT side (tags 102 CS1 / 122 BS) faces, deg CCW from field +x (toward C_Z5x), 0-315.
  Evidence: the frontend help text says each conveyor has "an input side (marked blue)", the machine SVG with
  rotation 90 is drawn unrotated with the blue end at +y, and the frontend rotates each image by (rotation - 90).
  mps_detector already uses this convention (no change). The report goes over MQTT <robot-ip>/machine_report
  {machine:"C-BS", x, y (field m), yaw (deg 0-360, snapped to 45)}. The bridge maps 172.16.0.211 = CYAN.
  Test from the Mac (mosquitto_pub in refbridge_broker): C-BS C_Z14/270 and C-CS1 C_Z44/90 -> all 4 partial points
  "correct" (zone + rotation for both).
- 2026-11-14 RTH from C_Z55 reached the home xy (2 cm) but could not turn from 167 to -129 deg in the START corridor
  (2 escapes, cut off by the owner after ~4 min). The current pose was recorded as home on the owner request
  (old home: home_pose_old_20261114_before_rth_cut.json). TODO: in-place rotation is blocked in the corridor, so
  RTH should accept a home heading within ~60 deg or plan the final turn outside the corridor.
- 2026-11-14 Box test layout = two cubes stacked (lower = real 0.30 m MPS box, upper = cube so the lidar sees it).
  The upper cubes also carry tags (upper tag centre 0.39 m): the C_Z44 upper cube has BS tags, the C_Z14 upper cube has
  printed tags reversed relative to its lower box. That made the phantom "BS at C_Z44". mps_detector: MAX_TAG_Z 0.25.
  Tags centred higher are logged as IGNORED (above box) and never used. Sightings now log the tag height z.
  Backup: backup_20261113/mps_detector_before_heightfilter.py. Run 2 (lower boxes) was right: CS1 C_Z44 rot 270,
  BS C_Z14 rot 90. The boxes sat 180 deg from the RefBox layout (C-BS C_Z14/270, C-CS1 C_Z44/90).
- 2026-11-14 15:27 FIRST FULL CHALLENGE-2 PASS against the RefBox: exploration (height filter on) found C-BS C_Z14 rot 270
  and C-CS1 C_Z44 rot 90 in 339 s, home in 66 s. Report relayed from the Mac (mosquitto_pub as 172.16.0.211/machine_report):
  the RefBox logged correct zone + rotation for both machines (all 4 partial points).
  Tag heights: lower-box tags read z 0.20-0.24 (true ~0.10, biased up ~0.1 m), upper-cube tags 0.26-0.74 -> the 0.25 m
  cut-off margin is thin for 122 at C_Z14. TODO: calibrate camera pitch, or cut on bearing elevation.
- 2026-11-14 New cam_pitch_calib.py (check|run|fit). It drives to 3 standoffs in front of a known box face (camera
  1.0/1.5/2.0 m, facing the tag), collects tag poses, and fits the camera pitch (down +) and range scale from the known
  tag heights plus the true robot motion between stops. Writes ~/odom_tools/cam_extrinsics.json. The synthetic test
  recovers 3.0 deg / 1.050 exactly. mps_detector now applies pitch + range scale from that file (defaults 0 / 1.0)
  and drops the upper tag when two tags are within 5 deg bearing and >=8 cm apart in height ("upper tag of a stack").
  Backup: backup_20261113/mps_detector_before_pitch.py. check PASS for C_Z44 face down (stops at y 2.2/1.7/1.2).
- 2026-11-14 16:00 cam_pitch_calib run (C_Z44 face down, lower tag 0.08 m, upper 0.39 m): joint fit 9.3 deg / scale 1.11
  (scale poorly constrained: 0.27-0.37 m AMCL steps). Pitch-only refit with scale 1.0 (tape-checked focal): 9.8 deg
  down, height rms 0.8 cm -> cam_extrinsics.json. Live check at 1.56 m: lower 101 z 0.09, upper 122 z 0.39 IGNORED.
  Margin to the 0.25 cut is now ~0.15 m each side (it was 1 cm). The camera is tilted ~10 deg down.
- 2026-11-14 RefBox mission 1 link (nothing installed on the robot). On the Mac, tools/refbox_relay.sh start|stop|status|report:
  pose = ssh "python3 -u refbox_pose_stream.py" (field x,y,yaw rad at 5 Hz) | mosquitto_pub -l 172.16.0.211/pose;
  inbox = mosquitto_sub phase/game_state/teamColor/private/navigation_routes | ssh "refbox_inbox.py" -> refbox_state.json.
  RefBox rule (challenges.clp): a zone counts when the beacon pose stays in ANY remaining zone > VISIT-ZONE-DURATION,
  then it leaves "remaining" (order free). New mission1_refbox.py check|run: nearest reachable remaining zone, hold until
  the RefBox confirms (max 10 s), skip a zone after 2 failures, home at the end. Route msg: {"routes":[{"route","remaining"}]}.
  Test: the RefBox frontend shows "R2 has joined" (robot ACTIVE at home); check PASS, all 12 nav_easy zones reachable.
- 2026-11-14 16:23-16:28 MISSION 1 vs RefBox (nav_easy, boxes C-BS C_Z13 / C-CS1 C_Z45 as stacks): 12/12 zones confirmed
  by the RefBox in ~5 min of PRODUCTION (log mission1_refbox_run1.log). The last zone (C_Z55) was confirmed while the robot
  was still stuck on its corner target (2 escapes), so the runner was stopped by hand. Fix: a watcher thread cancels the
  Nav2 goal as soon as the zone leaves "remaining" ("confirmed en route"). Machine info: this config sends real machine
  positions only in PRODUCTION (send-mps-ground-truth); machine_info in SETUP is stale. The RefBox log line
  "C-BS: C_Zxx with <rot>" is authoritative. The setup phase auto-advances to PRODUCTION after 5 min.
- 2026-11-14 16:38-16:45 FULL REHEARSAL PASSED. Mission 1 (nav_easy): 12/12 confirmed, then RTH. Mission 2 (exploration_easy,
  C-BS C_Z54/270, C-CS1 C_Z12/90): found both in 301 s, home in 42 s; relayed report -> RefBox: zone + rotation correct for both.
- 2026-11-14 COMPETITION-DAY SETUP (backups: backup_20261114/{rth,explore_mps,mission1_refbox}.py)
  * robot_panel.py (panel.sh start|stop|restart|status): web panel at http://<robot-ip>:8000. Buttons: bringup, Nav2,
    RefBox link + referee broker IP, localize at home, RTH check, record home, RTH, Mission 1, Mission 2, Reset, STOP.
    Logs: panel_logs/. Optional PIN in panel_config.json. One task at a time; STOP = SIGINT task + zero /cmd_vel.
  * refbox_link.py + mqtt_mini.py (pure-python MQTT, nothing installed): the robot joins the referee RefBox with its own IP
    (topic_ip "auto"). Beacons 5 Hz; refbox_state.json (phase, route, machines from PRODUCTION only); reports dropped in
    refbox_outbox/ are sent to <ip>/machine_report. Tested on the Mac RefBox (topic_ip 172.16.0.211 = test bridge mapping).
  * mission1_refbox.py: RefBox machines -> /mps/obstacles (costmap); costmaps cleared at start.
  * explore_mps.py --refbox: waits for PRODUCTION, then hands the report to refbox_link.
  * rth.drive_home: drive facing the travel direction, try the final turn for 20 s, accept home if only the turn fails.
  * localize_home.py: home pose -> /initialpose + refine (tested: 61 -> 74%, LOCALIZED).
- 2026-11-14 18:0x Shutdown for charging. The last panel task, RTH, aborted without moving: localization 6% (robot moved?),
  global search ambiguous (77 vs 75%). At next start: bringup, Nav2, put the robot at home, "Localize at home".
  A copy of odom_tools, maps and params is on the Mac (robot_backup_20261114).

### 2026-11-14 panel autostart
- User crontab @reboot (no sudo): sleep 15, then ~/odom_tools/panel.sh start; output in panel_logs/boot.log. Remove with crontab -e.

### 2026-11-15 panel: refuse map tasks without Bringup/Nav2
- After a reboot only the panel autostarts; pressing RTH then crashed (no map->base_footprint TF) and looked like "nothing happens". robot_panel.py now refuses localize/check/record/RTH/missions/reset with a red message until Bringup and Nav2 run. Backup in backup_20261115/.

### 2026-11-15 panel: live map, set pose, camera, teleop (panel_ros.py)
- Map card: walled map in field frame with zone grid, robot pose (AMCL), live /scan_filtered points, live wall match %. Set pose on map = click + drag -> /initialpose; Refine pose task = refine_pose.py --publish.
- Camera: /mps/image/compressed while mps_detector runs, else the panel opens /dev/video0 (640x480) only while viewed and no task runs; released before any task starts.
- Teleop: hold-to-move pad / WASD QE -> /cmd_vel TwistStamped 10 Hz, clamp 0.25 m/s 0.8 rad/s, zero 0.3 s after release, translation blocked if lidar < 0.50 m within +-55 deg of travel, rotation blocked < 0.28 m; refused while a task runs. NOT yet driven.
- panel.sh now sources the ROS env itself. Backups: backup_20261115/.

### 2026-11-15 missions trust only a live RefBox link
- mission1_refbox.py / explore_mps.py --refbox start only when refbox_state.json says link connected AND updated < 10 s ago (an old file from a past game could have started them). refbox_link.py rewrites the file at least every 2 s. Waiting prints the RefBox phase every ~15 s.

### 2026-11-15 RTH two-stage approach (rth.py drive_home)
- Mission 1 rehearsal: 12/12 zones in 341 s, but the return home aborted twice ~1.1 m short: home (field 2.92, 0.52) is in the START pocket, opening ~0.3 m wider than the 0.6 m footprint; Nav2 gave up.
- drive_home now: (1) Nav2 to a staging point 0.7-1.3 m out, open (cost <= 50), turned to the home heading; picked from the global costmap so the straight line into home crosses no obstacle/unknown cell, lowest max cost wins; (2) final_approach: straight P-controlled move holding the home heading, <= 0.10 m/s (min 0.04), tol 5 cm / 6 deg, lidar guard = footprint swept min(10 cm, remaining+2 cm) in the travel direction (stop, give up after 3 s blocked; within 0.25 m still counts as home). Skips Nav2 when already <= 1.4 m with a clear line from an open spot. Old behaviour kept as drive_home_nav2 (used when no staging point).
- Current home: staging (2.34, 1.69) field, line max cost 70.
- Ctrl-C / panel STOP set r.abort so the final loop stops (rth, mission1_refbox, explore_mps). NOT yet driven.

### 2026-11-15 Mission 2 performance review (no motion)
- RefBox scoring (exploration.clp): zone +1 / -1, rotation +1 / -1 only when the zone is right; max 4. Reports accepted in PRODUCTION.
- Coverage model re-run (offline, current code): 6 viewpoints, single box 162/168 cases; 2-box games (13440 layouts, other box occluding / blocking viewpoints): both found 85.9%, one 14.0%, none 0.1%; blind = diagonal rotations in corners Z11/Z15/Z55.
- Rehearsal 2026-11-14 16:44: both boxes right (C_Z54/270, C_Z12/90) in 301 s, budget 510 s. Log header MOCK REPORT renamed REPORT.

### 2026-11-15 panel map: RefBox route + boxes
- Map draws Mission 1 route zones from refbox_state (teal = remaining, grey check = reached), boxes as 0.4 m squares with blue input edge / orange output edge: solid = RefBox machines in PRODUCTION, else the test layout (panel input "Test boxes", saved in test_layout.json, e.g. BS C_Z45 0, CS1 C_Z12 270); dashed = newest explore_report (< 6 h).
- refbox_link.py clears route/remaining/reached when a new game starts (phase -> PRE_GAME/SETUP); the old route stayed on the map before.
- Current local test game: exploration_easy, C-BS C_Z45/0, C-CS1 C_Z12/270, paused in SETUP.

### 2026-11-15 M2 (FR) runs too fast: its ENCODER reads 0 (hardware)
- Software checked identical for all motors: IK (same mps_to_rpm, symmetric X-drive), modbus_serial (plain float passthrough), board PID FL/FR/RL/RR all Kp 4 Ki 11 Kd 0.
- motor_check.py run (robot lifted, pure rotation = same setpoint on all 4, +-10/20/30 RPM, 4 s each): FL/RL/RR fb/sp 0.90-0.92, ripple 0.4-1.2 RPM; M2 FR fb = 0.00 exactly at every step and direction (also 0.0 during a teleop snapshot with sp -32.4). The board sees no speed on M2, its PI integrator winds up to full output -> M2 spins at max while the others hold the setpoint.
- Consequences: M2 cannot be speed-controlled (runs away whenever commanded); odometry/EKF get 0 for FR -> wrong motion estimate (likely part of the localization drops / wheel-slip symptoms).
- Next: check the M2 encoder (connector, 5 V/GND, A/B wires, magnet/disc); swap M2 and M4 encoder cables at the board: zero follows the cable/motor = encoder side, stays on channel 2 = board input. Results: motor_check_20261115_205912.json.

### 2026-11-15 end of day
- Stopped: panel task (none), RefBox link, Nav2, bringup; /cmd_vel zeroed. Panel itself left running (autostarts on boot anyway). Backup synced to the Mac (robot_backup_20261114/).
- Open: M2 encoder reads 0 (hardware, do not drive until fixed; rerun motor_check.py run lifted after the fix); two-stage RTH not yet driven; Mission 2 needs 2-3 more runs; local test RefBox paused in SETUP with exploration_easy (BS C_Z45/0, CS1 C_Z12/270).

### 2026-11-16 panel autostart waits for the network
- At boot the panel started before Wi-Fi was up: its ROS node never discovered the others (no scan, no TF; teleop said no fresh lidar scan) until a panel restart. Cron @reboot now waits up to 180 s for an IP, then 10 s, then panel.sh start (which sources ROS itself).

### 2026-11-16 Mission 1 RefBox run (nav_easy, boxes C_Z23 / C_Z34)
- 12/12 zones in 242 s, then home (two-stage) in 49 s; still localized at home (79%).

### 2026-11-16 referee RefBox: topic IP must be auto
- Robot connected to the referee broker 172.16.0.11 but did not appear: topic_ip was still 172.16.0.211 (the local Mac bridge maps CYAN to that fake IP). Set topic_ip auto (= robot IP 172.16.0.33) -> referee answered PRE_GAME / CYAN at once. Local Mac RefBox tests need topic_ip 172.16.0.211 again.

### 2026-11-16 Mission 2 on the referee RefBox + end of day
- Mission 2 (layout BS C_Z13/270, CS1 C_Z34/270, both at zone centres): report BS C_Z13 270 (right), CS1 C_Z44 270 (zone WRONG, rotation right) in 228 s.
- Both estimates shifted to the robot right (+x when looking +y), growing with range: BS +0.23 m (seen ~1 m), CS1 +0.53 m (seen 1.4-1.9 m) -> camera yaw offset ~13-15 deg, probably knocked during the wheel/encoder repair. cam_extrinsics.json only has pitch: next = add yaw_deg to the extrinsics + mps_detector, fit it with cam_pitch_calib (drive in front of a tag at a known spot).
- Stopped: link, Nav2, bringup. Panel left running.
- Lesson again: pgrep/pkill -f with the pattern on the ssh command line killed my own ssh session; use ps | grep "[n]ame".
