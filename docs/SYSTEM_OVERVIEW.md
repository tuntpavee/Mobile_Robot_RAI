# iRED robot: system overview

State as of 2026-11-16. Field map with zones: [map_zones.png](map_zones.png). iRED is a 4-wheel X-drive omni robot built for the KMITL Industrial Logistics Challenge (ILC).
- **Mission 1 (navigation):** visit 12 RefBox zones and hold 5 s in each.
- **Mission 2 (exploration):** find 2 MPS boxes by their ArUco tags and report zone, rotation and type.

Both missions start from the START pocket and must pass the red zone C_Z32 first.

Full development log, measurements and history: `odom_tools/ODOMETRY_NOTES.md`.

---

## 1. Hardware

| Part | Detail |
|---|---|
| Computer | Raspberry Pi 5, Ubuntu 24.04 server (aarch64), ROS 2 Jazzy, hostname `robotg1` |
| Drive | 4 omni wheels in an X layout. Wheel Ø 0.127 m, centre-to-wheel 0.203 m |
| Controller board | Custom board on `/dev/ttyMicro`, Modbus RTU 115200: 4 motor speed loops (PID Kp 4 Ki 11 Kd 0, per motor) plus an MPU9250 IMU |
| Lidar | RPLidar A1 on `/dev/ttyLiDAR`, 10 Hz, scan plane about 0.35 m high (lower objects are invisible) |
| Camera | USB camera `/dev/video0`, pitched 9.8° down (calibrated), used for the ArUco tags |
| Footprint | 0.6 × 0.6 m square for Nav2. The 4 chassis pillars are masked out of the lidar scan |

Motor order everywhere is `[FL, FR, RL, RR]` = M1..M4. `+x` is the robot front (lidar 0°) and `+wz` is counter-clockwise.

## 2. Software layout

```
~/ired_ws/src/                ROS 2 workspace (colcon, --symlink-install)
  ired_bringup/               drivers, kinematics, odometry, EKF, lidar filter, URDF
  ired_navigation/            Nav2 + AMCL config, maps, slam_toolbox launch
  ired_msgs/                  MotorData, MotorSpeed, PIDTuning
  ired_teleop/                keyboard teleop
  rplidar_ros/                lidar driver
  ros2_laser_scan_matcher/, csm/   ICP scan-matching odometry (local covariance patch)
~/odom_tools/                 competition tools (Python, standard library + rclpy, nothing extra installed)
~/maps/                       maps; the competition map is ilc_field_20261113_walls.yaml
```

Every shell needs:
```bash
source /opt/ros/jazzy/setup.bash && source ~/ired_ws/install/setup.bash && export ROS_DOMAIN_ID=101
```

## 3. Data flow

```mermaid
flowchart LR
  subgraph Board["Controller board (Modbus)"]
    M[4 motor PID loops]
    IMU[MPU9250]
  end
  MB[modbus_serial 10 Hz] -->|speed_sp RPM| M
  M -->|speed_fb RPM| MB
  IMU --> MB
  MB -->|/ired/motor/data| FK[forward_kinematics] --> ODOM[odom_node] -->|/odom| EKF
  MB -->|/ired/imu/raw| IMUN[imu_node] -->|/ired/imu/data| EKF
  LID[rplidar_node] -->|/scan| LF[laser filter] -->|/scan_filtered| ICP[icp_odometry] --> GATE[icp_gate] -->|/odom_icp_gated| EKF
  EKF[robot_localization EKF] -->|TF odom→base_footprint| NAV
  LF --> AMCL[AMCL] -->|TF map→odom| NAV[Nav2]
  NAV -->|/cmd_vel_smoothed| CM[collision_monitor] -->|/cmd_vel TwistStamped| IK[inverse_kinematics] -->|/ired/motor/speed_control| MB
  CAM[camera] --> DET[mps_detector] -->|/mps/estimates| M2[explore_mps]
```

**TF tree:** `map → odom → base_footprint → base_link → {base_scan, imu_link, wheel_*}`. AMCL owns `map→odom` and the EKF owns `odom→base_footprint`; `odom.py` only publishes the `/odom` topic, no TF.

**Key nodes (bringup):**
- `modbus_serial.py`: writes the 4 wheel setpoints and reads back feedback and IMU every 0.1 s. It zeroes the wheels 1 s after the last command.
- `inverse_kinematics.py`: turns `/cmd_vel` (**TwistStamped**) into wheel RPM with the X-drive equations and `mps_to_rpm = 152.95`, calibrated against a wall (×0.9832 of nominal). It also zeroes after 1 s without commands.
- `forward_kinematics.py` and `odom.py`: compute the body twist and odometry from `speed_fb` (never the setpoint, because the PID undershoots). FK is the exact pseudo-inverse of IK. Both are event-driven: they publish when data arrives, and their 10 Hz timers are only watchdogs.
- `imu.py`: converts units, applies a zero-velocity update and learns the gyro bias.
- `icp_odometry` and `icp_gate.py`: lidar scan-matching odometry, passed to the EKF only while the wheels turn (this prevents drift at rest).
- EKF (`param/ekf.yaml`): 20 Hz, 2-D, fuses wheel odometry, the IMU and the gated ICP odometry.

**Navigation (`ired_navigation/param/navigation.yaml`):**
- AMCL with the omni motion model and a likelihood-field laser model (500–2000 particles; updates every 8 cm or 0.15 rad).
- DWB controller, max 0.1 m/s and 0.25 rad/s, critics RotateToGoal, Oscillation, BaseObstacle, PathDist, GoalDist and Twirling.
- Collision monitor, velocity smoother.
- `/mps/obstacles` is a PointCloud2 obstacle source: RefBox machines and detected boxes are pushed into the costmaps there.

## 4. Field frame and localization

- The competition map was made with slam_toolbox and then walled (`ilc_field_20261113_walls`).
- `field_frame.json` holds a 5 × 5 m square fitted to the map walls: `map = R(th)·field + t`.
  - Zone `C_Zxy` covers field x∈[x−1,x], y∈[y−1,y].
  - START is the pocket at Z31..Z51; red C_Z32 sits just outside its opening.
- **Localize at home** (`localize_home.py`):
  1. publishes the recorded home pose to `/initialpose`;
  2. refines it against the map walls (`refine_pose.py`);
  3. reports the **wall match**: the share of scan points that land on a map wall. 60% or more counts as localized; at home it's typically 70–85%.
- If the pose is unknown, `global_match.py` searches the whole map for the scan. It only accepts a clear winner, because the corners look alike.
- `scan_match_check.py` measures the wall match; RTH and the missions refuse to start below the threshold.

## 5. Mission software (`~/odom_tools`)

| Tool | What it does |
|---|---|
| `zone_runner.py` | Shared helpers: field↔map frame, Nav2 goal sending, pose lookup, stop |
| `omni_escape.py` | Lidar footprint check. If Nav2 times out, it slides the robot a few cm toward free space and retries |
| `rth.py` | Return to home: `record`, `check` (no motion), `go`. Two-stage (2026-11-15): Nav2 drives to an open staging point and turns to the home heading there, then a straight lidar-guarded move (≤0.10 m/s, no turning) brings it into the narrow START pocket. Result: within 2 cm and 0° |
| `mission1_refbox.py` | Mission 1: waits for RefBox PRODUCTION with a route → passes C_Z32 → goes to the nearest remaining zone → holds until the RefBox confirms it (a watcher cancels the goal as soon as a zone counts on the way) → skips a zone after 2 failed tries → drives home |
| `mps_detector.py` | Camera ArUco detection (7 cm tags, solvePnP). Applies the camera tilt from `cam_extrinsics.json` and a tag-height filter (`MAX_TAG_Z` 0.25 m), and ignores the upper tag of a stacked pair. A box is only confirmed from sightings within 1.5 m. Publishes `/mps/estimates` and an annotated image |
| `explore_mps.py` | Mission 2: plans look-around spots by greedy set cover (model: tag readable within 2 m and 50°) → passes C_Z32 → drives to the spots and turns 360° at each → approaches every tag it sees to confirm it → stops at both confirmed or 510 s → writes the report → drives home |
| `cam_pitch_calib.py` | Auto-calibrates the camera tilt by driving back from a tag to several distances |
| `motor_check.py` | Wheels-lifted test: same setpoint on all 4 motors, prints feedback/setpoint per motor (found the dead M2 encoder) |

**Rotation convention for the report:** rotation is the direction the **input** side faces, 0–315° in 45° steps, counter-clockwise from field +x. Tags:

| Machine | Input tag | Output tag |
|---|---|---|
| BS | 122 | 121 |
| CS1 | 102 | 101 |

## 6. RefBox connection

- The RefBox (RCLL) talks MQTT through the "thopen" bridge.
- The robot's own client, `refbox_link.py`, uses `mqtt_mini.py`: a pure-Python MQTT 3.1.1 client, so nothing has to be installed on the robot.
  - It publishes the field pose at 5 Hz to `<topic-ip>/pose` (the RefBox counts a zone after the robot holds in it for 5 s).
  - It subscribes to `phase`, `game_state`, `teamColor`, `private/navigation_routes` and `private/machine_info`.
  - It writes everything to `refbox_state.json`.
  - It sends report files dropped in `refbox_outbox/` to `<topic-ip>/machine_report` as `{machine, x, y, yaw}`.
  - It reconnects by itself and clears the route when a new game starts.
- The missions only act on a **live** link: connected, and state updated in the last 10 s.
- Settings live in `refbox_config.json` (set them from the panel):

| RefBox | broker | topic IP |
|---|---|---|
| Referee's PC (competition) | referee's IP | `auto` (the robot's own IP, which the referee's bridge maps to CYAN) |
| Local test RefBox on the Mac (`~/refbox_local`, Docker/OrbStack) | the Mac's IP | `172.16.0.211` |

## 7. Robot control panel

`robot_panel.py` plus `panel_ros.py` serve a web page from the robot at **http://robotg1.local:8000**. It uses the Python standard library and rclpy only.

- **Autostart:** a user crontab `@reboot` entry starts it once the network is up, then runs `panel.sh start`.
- **Buttons:** Bringup start/stop, Nav2 start, RefBox link start/stop (with broker and topic IP fields), Localize at home, RTH check, Record home, Return to home, Mission 1, Mission 2, Reset (clears the costmaps), and a big **STOP**.
  - STOP sends SIGINT to the running task and zeroes `/cmd_vel`.
  - Only one task runs at a time. Tasks that need the map are refused until Bringup and Nav2 run.
- **Live map:**
  - the walled map in the field frame with the zone grid and the robot pose;
  - live lidar points and the wall match %;
  - click and drag to set the pose, then **Refine pose**;
  - Mission 1 zones: teal = still to visit, grey ✓ = reached;
  - boxes with their input and output edges: solid = where to place them (test layout or RefBox truth), dashed = what the robot reported.
- **Camera view** and **hold-to-move teleop** (W/A/S/D, Q/E): speed is clamped to 0.25 m/s, the robot stops 0.3 s after release, and the lidar blocks moves toward obstacles.
- Nav2 start (`nav_restart.sh`) now stops every running Nav2 first, so two navigation stacks can never run at once.

## 8. Competition-day procedure

1. Laptop on the robot's Wi-Fi. Open http://robotg1.local:8000.
2. Set the broker to the referee's IP and the topic IP to `auto`, then **Link start**. Check that the referee's screen shows **R2 ACTIVE**.
3. **Bringup start** → **Nav2 start** → robot at home → **Localize at home** (green wall match).
4. The referee starts SETUP (2 minutes). Place the boxes as shown on the referee's screen.
5. Press **Mission 1** or **Mission 2** to match the game. The robot waits at home for PRODUCTION, then runs and returns home by itself.

## 9. Results and known issues

**Results:**
- **Mission 1:** 12/12 zones in 341 s (2026-11-15) and in 242 s (2026-11-16), with boxes on the field, plus the two-stage return home in 49 s.
- **Mission 2:** RefBox rehearsal on 2026-11-14 got both boxes' zone and rotation right in 301 s.
  - Coverage model: one box is visible in 162/168 zone × rotation cases. With two boxes, both are found in about 86% of layouts and at least one in 99.9%.
  - Blind spots: corner boxes (Z11, Z15, Z55) turned diagonally.

**Scoring (rulebook):**
- Mission 1: tiers for at least 4, at least 8 and all 12 confirmed zones.
- Mission 2, per machine:

  | Report | Points |
  |---|---|
  | Right zone | +3.5 |
  | Right rotation | +2 |
  | Wrong rotation | −2 |
  | Wrong zone | −2 |

- Returning home is not required for points.

**Known issues and lessons:**
- **M2 (FR) encoder:** it read 0 (2026-11-15), so the board drove M2 at full power. The owner fixed it; the tolerance is accepted.
- Localization is lost whenever the robot is carried: always run Localize at home before a mission.
- At boot the panel must start after Wi-Fi; otherwise its ROS node sees nothing (fixed with the network wait).
- The local RefBox server can start before MongoDB is ready (it now auto-restarts), and its websocket on port 1234 can die after a game ends (restart the `refbox` container).
- Over ssh, never run `pkill -f <name>` with the name on the same command line: it kills the ssh session itself.

## 10. Backups

On the robot, every file is copied to `~/odom_tools/backup_<date>/` before it is edited.
