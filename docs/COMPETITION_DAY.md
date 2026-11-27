# Competition day: step by step

All steps are done from the robot's control panel at **http://robotg1.local:8000**. The referee hosts the RefBox.

## 1. Connect

1. Put the laptop on the same Wi-Fi as the robot.
2. Open the panel. If the page doesn't load, the robot's IP may have changed: use `robotg1.local` or check `hostname -I` on the robot.
3. Under **System**, set the broker and topic IP, then press **Save**:

   | RefBox | Broker | Topic IP |
   |---|---|---|
   | Referee's PC | the referee's IP | `auto` (the robot's own IP, which the referee's bridge maps to CYAN) |
   | Local test RefBox on a laptop | that laptop's IP | the IP that laptop's bridge maps to CYAN |

4. Press **Link start**, or **Link stop** then **Link start** if you changed a setting. The *Broker connected* dot turns green.
5. Check that the referee's screen shows **R2 … ACTIVE** under TEAM_CYAN. If it doesn't, ask the referee to add the robot's IP to the bridge's CYAN mapping.

## 2. Prepare the robot

1. **Bringup start**, then wait about 15 s.
2. **Nav2 start**. It always restarts a single Nav2, even if one is already running.
3. Put the robot at **home** in the START pocket, facing into the field.
4. **Localize at home**. The map's *Wall match* must be green (60% or more), and the red lidar points should sit on the walls. If they don't, use **Set pose on map** (click the robot's position and drag toward its front), then **Refine pose**.

## 3. Run a mission

1. The referee starts the game: **SETUP, 2 minutes**. The panel's RefBox card shows `SETUP / RUNNING`.
2. Place the MPS boxes where the referee's screen shows them. Rotation is the direction the **input** tag faces: 122 for BS, 102 for CS1. Type the layout into **Test boxes** to check the placement on the map.
3. Press **Mission 1** or **Mission 2**, matching the game type. The robot stays home and waits for `PRODUCTION / RUNNING`.
4. The referee switches to **PRODUCTION**. ⚠ The robot moves immediately:
   - **Mission 1:** it passes C_Z32, then visits the 12 zones (teal on the map, turning grey ✓ when confirmed), then drives home.
   - **Mission 2:** it passes C_Z32, looks around at its planned spots, approaches each tag it sees, reports both boxes (at the latest after 510 s), then drives home. Its report appears as dashed boxes on the map.
5. **STOP** halts any task and zeroes the wheels.

## Troubleshooting

| Symptom | Cause / fix |
|---|---|
| Mission button refused (red message) | Bringup or Nav2 is not running: start them first |
| Mission waits with "RefBox link NOT live" | The link isn't connected: check the broker IP and press Link start |
| Mission 1 waits forever in PRODUCTION | The game is an exploration game (no route): press STOP and use Mission 2 |
| Teleop says "no fresh lidar scan" / the map shows nothing after a reboot | The panel started before Wi-Fi was up: restart it with `~/odom_tools/panel.sh restart` |
| Robot not on the referee's screen | The topic IP isn't `auto`, or the referee's bridge doesn't list the robot's IP |
| Wall match stays red | The robot isn't where it thinks it is: Set pose on map, then Refine pose |

## Scoring (rulebook)

- **Mission 1:** points for at least 4, at least 8 and all 12 RefBox-confirmed zones. The tier points depend on difficulty, up to 6, 9 or 11.
- **Mission 2,** per machine:

  | Report | Points |
  |---|---|
  | Right zone | +3.5 |
  | Right rotation | +2 |
  | Wrong rotation | −2 |
  | Wrong zone | −2 (rotation not checked) |

  The total is never below 0, and the robot only reports boxes it has confirmed up close.
- Returning home is not scored.
