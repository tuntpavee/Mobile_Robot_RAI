# Mobile_Robot_RAI: iRED

**iRED** is a 4-wheel X-drive omni robot built for the KMITL *Mobile Robots* final project, the **Industrial Logistics Challenge (ILC)**. It runs ROS 2 Jazzy on a Raspberry Pi 5. It navigates with a 2-D lidar and Nav2, finds MPS stations by their ArUco tags, and talks to the competition RefBox over MQTT.

<p align="center"><img src="docs/ired_cad.png" width="380" alt="CAD render of the iRED robot"></p>

<p align="center"><em>CAD model of iRED: a round, multi-deck chassis on four omni wheels in an X layout. Aluminium standoffs separate the decks, and the top deck carries a small arm mechanism.</em></p>

<p align="center"><img src="docs/map_zones.png" width="520" alt="Competition map with the 25 ILC zones"></p>

<p align="center"><em>Competition field with the 25 ILC zones.</em></p>

## The two missions

| Mission | Task | Result in RefBox runs |
|---|---|---|
| **1 · Navigation** | Leave START, pass the red zone C_Z32, then visit the 12 zones the RefBox sends, holding 5 s in each (10 min limit) | **12/12 zones** in 341 s and in 242 s, then back home on its own |
| **2 · Exploration** | Pass C_Z32, find the 2 MPS boxes, report zone + rotation + type to the RefBox (10 min limit) | Both boxes right in the rehearsal (301 s). Latest run: 1 of 2 zones right, traced to a camera yaw offset (see *Known issues*) |

Returning home is not scored, but both missions drive back to START by themselves.

## Odometry test: 0.5 m circle

<p align="center"><img src="docs/odom_circle_test.png" width="440" alt="Odometry estimates compared with an ideal 0.5 m circle"></p>

The robot slid 0.5 m to the left, then drove one clockwise lap of a 0.5 m-radius circle with its heading held fixed, steered on lidar scan matching. Every odometry estimate was logged at once (`odom_tools/odom_compare.py`) and compared with the ideal circle (black dashed line).

| Estimate | What it uses | Deviation from the ideal circle (max / RMS) |
|---|---|---|
| `encoder` | Wheel encoders only | **1.6 / 0.7 cm** |
| `enc_old` | EKF: encoders (low covariance) + IMU | 1.7 / 0.7 cm |
| `enc_now` | Main EKF: encoders (high covariance) + IMU + gated ICP velocity | 11.9 / 6.9 cm |
| `noenc_raw` | EKF without encoders | 16.3 / 9.6 cm |
| `noenc_gated` | EKF without encoders, ICP gated | diverged |
| `icp` | Lidar scan matching only | follows the circle closely (plotted for reference) |

**What it shows:** wheel odometry is accurate when all four wheels drive. Fusing ICP velocity over-counts distance, which stretches the `enc_now` loop outward. An EKF without encoders isn't usable: the gated variant drifts away completely. The same result showed up on straight 0.55–1 m legs measured with a tape: RMS error 4.0 cm for the encoders, 2.9 cm for ICP and 7.2 cm for `enc_now`. Full log: `odom_tools/ODOMETRY_NOTES.md`.

## Hardware

| Part | Detail |
|---|---|
| Computer | Raspberry Pi 5, Ubuntu 24.04, ROS 2 Jazzy |
| Drive | 4 omni wheels in an X layout, Ø 0.127 m, 0.203 m centre-to-wheel |
| Controller board | Modbus RTU (115200): 4 motor speed PID loops + MPU9250 IMU |
| Lidar | RPLidar A1, 10 Hz |
| Camera | USB camera, 9.8° down, for the 7 cm ArUco tags |

## How it works

```
wheels + IMU ─► modbus_serial ─► forward kinematics ─► /odom ─┐
lidar ─► scan filter ─► ICP odometry (gated) ───────────────────┼─► EKF ─► odom→base_footprint
                     └─► AMCL on the competition map ─► map→odom│
Nav2 (planner, DWB, collision monitor) ─► /cmd_vel ─► inverse kinematics ─► wheel RPM
camera ─► ArUco detector ─► box estimates ─► Mission 2 report ─► RefBox
robot pose (field frame, 5 Hz) ─► RefBox beacons ─► zone confirmations ─► Mission 1
```

- **Odometry:** wheel feedback, the IMU and lidar scan-matching, fused by a `robot_localization` EKF.
- **Localization:** AMCL on a walled slam_toolbox map, plus a scan-to-wall match check (60% or more counts as localized).
- **Field frame:** a 5 × 5 m grid fitted to the map walls, so zone `C_Zxy` covers field x∈[x−1,x], y∈[y−1,y].
- **Mission 1:** nearest-remaining-zone order. A goal is cancelled as soon as the RefBox confirms the zone, and a zone is skipped after 2 failed tries.
- **Mission 2:** look-around spots chosen by set cover (model: tag readable within 2 m and 50°). Every tag seen gets a close approach, and only boxes confirmed within 1.5 m are reported. Rotation is the direction the **input** tag faces:

  | Machine | Input tag | Output tag |
  |---|---|---|
  | BS | 122 | 121 |
  | CS1 | 102 | 101 |

- **Return home:** Nav2 drives to an open staging point, then a straight, lidar-guarded move takes the robot into the narrow START pocket (within 2 cm).
- **RefBox link:** a pure-Python MQTT client (nothing to install) for beacons, game state, routes and machine reports.
- **Control panel:** a web page served by the robot at `http://<robot>:8000`. It has mode buttons, a live map with the lidar view and set-pose, the camera view, lidar-guarded teleop and a STOP button.

Full detail: **[docs/SYSTEM_OVERVIEW.md](docs/SYSTEM_OVERVIEW.md)**. Step-by-step competition procedure: **[docs/COMPETITION_DAY.md](docs/COMPETITION_DAY.md)**.

## Repository layout

```
odom_tools/            competition software (installed on the robot as ~/odom_tools)
  mission1_refbox.py     Mission 1 (navigation) against the RefBox
  explore_mps.py         Mission 2 (exploration) + mps_detector.py (ArUco camera detector)
  rth.py                 return home (two-stage approach), zone_runner.py, omni_escape.py
  refbox_link.py         RefBox MQTT link (mqtt_mini.py: pure-Python MQTT client)
  robot_panel.py         web control panel (+ panel_ros.py, panel.sh)
  localize_home.py, refine_pose.py, global_match.py, scan_match_check.py   localization tools
  cam_pitch_calib.py, motor_check.py, ...   calibration and test tools
  *.json, c270_calib*.yaml   field frame, home pose, camera calibration, RefBox settings
  results/               mission reports from the RefBox runs
  ODOMETRY_NOTES.md      full development log
config/                ROS parameters: ired_bringup (EKF, robot, lidar filter), ired_navigation (Nav2/AMCL, slam_toolbox)
maps/                  competition map ilc_field_20261113_walls and the slam_toolbox source map
docs/                  system overview, competition-day guide, field map
ros2_ws/src/           ROS 2 packages (ired_bringup, ired_navigation, ired_msgs, ired_teleop, rplidar_ros,
                       ros2_laser_scan_matcher, csm): copy from the robot's ~/ired_ws/src
```

## Quick start (on the robot)

```bash
source /opt/ros/jazzy/setup.bash && source ~/ired_ws/install/setup.bash && export ROS_DOMAIN_ID=101
cd ~/ired_ws && colcon build --symlink-install
~/odom_tools/panel.sh start        # then open http://robotg1.local:8000
```

From the panel: **Bringup start**, then **Nav2 start**, then **Localize at home**, then **Link start**, then **Mission 1** or **Mission 2**.

## Testing with a local RefBox

For practice without the referee, run the ILC RefBox (server, frontend and MQTT bridge) in Docker on a laptop: **[tuntpavee/Refbox_local](https://github.com/tuntpavee/Refbox_local)**.

```bash
git clone https://github.com/tuntpavee/Refbox_local.git && cd Refbox_local
./refbox.sh challenge nav_easy        # Mission 1; exploration_easy for Mission 2
./refbox.sh start                     # frontend: http://localhost:8080, robot broker: <laptop IP>:1883
```

In the robot panel, set the broker to the laptop's IP and the topic IP to the address that laptop's bridge maps to CYAN, then press **Link start**.

## Known issues

- **Camera yaw:** box positions come out shifted sideways, more with distance (about 14°). Only the camera pitch is calibrated so far; a yaw calibration is the next step.
- **Localization after carrying:** it is lost whenever the robot is carried. Always run *Localize at home* before a mission.
- **Motors:** the PID undershoots (feedback about 91% of setpoint), so odometry always uses the measured feedback.
