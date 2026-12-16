# ATLAS Recruitment – Task 5: Autonomous Missions with ROS 2 + MAVROS

**Author:** Luís Machado (Control & Mission Planning recruit, AeroTec ATLAS)
**Date:** December 2026

Three missions flown in simulation **only from Python code** (ROS 2 Humble + MAVROS).
No QGroundControl, no Mission Planner, no manual MAVProxy commands.

| Mission | Vehicle | What it does | How it is controlled |
|---|---|---|---|
| 1 | Iris quadcopter | Square with altitude steps (staircase: 6 → 8 → 10 → 12 m) | GUIDED mode, position setpoints |
| 2 | Iris quadcopter | 8 points on a circle (R = 8 m) around a point of interest, yaw always pointing at it | GUIDED mode, setpoints + yaw computed every cycle |
| 3 | ArduPlane QuadPlane (VTOL): the team's Gazebo VTOL model, and ArduPilot's built-in QuadPlane | Vertical takeoff → transition → straight legs → return turn → vertical landing at home | AUTO mode, mission uploaded from Python |

---

## 1. Architecture

```
Gazebo (physics) ⇄ ArduPilot SITL (flight controller) ⇄ MAVProxy ⇄ MAVROS ⇄ my Python nodes
     JSON plugin, lockstep         MAVLink tcp:5760     UDP 14550    ROS 2 topics / services
```

- **Gazebo** simulates the vehicle physics and sensors.
- **ArduPilot SITL** is the real autopilot firmware (EKF3, attitude/position controllers) running on the PC.
- **MAVROS** translates MAVLink into ROS 2 topics and services.
- **My nodes** only talk to MAVROS: they read the state and position and send modes, arming, takeoff, setpoints and missions.

Everything runs inside the team's Docker environment (`AeroTec-ATLAS/caixa_magica_controlo`) under WSL2 Ubuntu 22.04. This repository is mounted into the container at `~/atlas`.

## 2. Repository structure

```
atlas_task5/
├── README.md
├── vtol_fix/
│   └── gazebo-vtol-gimbal.parm    team VTOL parameter file with the airspeed fix (see section 8)
└── task5_ws/                      ROS 2 workspace (build/ install/ log/ are git-ignored)
    └── src/atlas_missions/        ament_python package
        ├── setup.py               entry points (ros2 run atlas_missions <name>)
        └── atlas_missions/
            ├── copter_base.py     shared base class: subscriptions, services, safe takeoff/land, goto()
            ├── state_monitor.py   prints connected / armed / mode changes (debug tool)
            ├── takeoff_land.py    Step 1 test: arm, take off, land
            ├── mission1.py        Mission 1 – staircase square
            ├── mission2.py        Mission 2 – circle with yaw locked on the POI
            └── mission3.py        Mission 3 – VTOL mission upload + AUTO
```

## 3. Environment setup (once)

On top of the team image, the container needed:

1. ROS 2 apt key fix (`ros2-apt-source`), then `ros-humble-mavros`, `ros-humble-mavros-extras` and the GeographicLib datasets.
2. Building `ardupilot_sitl` and `ardupilot_gz_bringup` in `~/ardu_ws` (the image skipped it).
3. `~/.bashrc`: `source /opt/ros/humble/setup.bash`, `export DISPLAY=:0`, `source ~/ardu_ws/install/setup.bash`.

Build this package (inside the container):

```bash
cd ~/atlas/task5_ws
colcon build --symlink-install
source install/setup.bash
```

## 4. How to run

Each block runs in its own terminal inside the container (`docker exec -it atlas bash`).

### Missions 1 and 2 (Iris in Gazebo)

```bash
# Terminal 1 – simulator + ArduPilot SITL + MAVProxy
ros2 launch ardupilot_gz_bringup iris_runway.launch.py rviz:=false

# Terminal 2 – MAVROS
ros2 launch mavros apm.launch fcu_url:=udp://:14550@ namespace:=mavros

# Terminal 3 – mission
cd ~/atlas/task5_ws && source install/setup.bash
ros2 run atlas_missions mission1      # or mission2
```

### Mission 3 (team Gazebo VTOL model)

Copy `vtol_fix/gazebo-vtol-gimbal.parm` over `~/ardu_ws/src/ardupilot_gazebo/config/gazebo-vtol-gimbal.parm`, then rebuild it with `colcon build --packages-select ardupilot_gazebo` (once).

```bash
# Terminal 1
ros2 launch ardupilot_gz_bringup vtol_test.launch.py rviz:=false
# Terminal 2 – MAVROS (same command as above), then:
ros2 param set /mavros/sys conn_timeout 60.0
# Terminal 3
ros2 run atlas_missions mission3
```

### Mission 3 (alternative: ArduPilot built-in QuadPlane model, no Gazebo)

```bash
# Terminal 1 – SITL QuadPlane (no Gazebo)
ros2 launch ardupilot_sitl sitl_mavproxy.launch.py command:=arduplane model:=quadplane \
  defaults:=$(ros2 pkg prefix ardupilot_sitl)/share/ardupilot_sitl/config/default_params/quadplane.parm wipe:=True

# Terminal 2 – MAVROS (same command as above)
# Terminal 3
ros2 run atlas_missions mission3
```

## 5. Mission details

**Mission 1.** Takes off to 4 m, then flies through (x, y, z) ENU in metres: (10, 0, 6) → (10, 10, 8) → (0, 10, 10) → (0, 0, 12), then lands. Each waypoint is accepted within 0.5 m.

**Mission 2.** POI at (10, 0). 8 points on a circle of radius 8 m at 5 m altitude, flown clockwise from the 180° point and closing the loop. On every 10 Hz cycle, the yaw setpoint is recomputed as `atan2(POI − position)`, so the nose points at the POI during the whole circle, not only at the waypoints. The heading error is logged.

**Mission 3.** The mission is built and uploaded from Python with `/mavros/mission/push`:

| seq | Command | Position (north, east from home) | Alt |
|---|---|---|---|
| 0 | home | — | — |
| 1 | `NAV_VTOL_TAKEOFF` (84) | home | 30 m |
| 2–4 | `NAV_WAYPOINT` (16) | (200, 0) → (400, 0) → (600, 0), straight line north | 50 m |
| 5–6 | `NAV_WAYPOINT` (16) | (600, 200) → (200, 200), return turn | 50 m |
| 7 | `NAV_VTOL_LAND` (85) | home | 0 |

Then the node sets AUTO, arms, and monitors `/mavros/mission/reached` plus the autopilot's status text (`Transition airspeed wait`, `Transition done`, …) until the vehicle has landed and disarmed.

## 6. Design decisions

- **GUIDED for the copter, AUTO for the plane.** Missions 1 and 2 need continuous control (altitude steps, yaw updated every cycle), so setpoints in GUIDED fit best. For the VTOL, ArduPilot's mission logic already handles takeoff, transition and VTOL landing safely. Uploading a mission is the standard way to use it, and a fixed-wing aircraft can't hover on a setpoint anyway.
- **State-based waits, not `sleep()`.** The simulation speed varied between ~8 % and 100 % of real time, so every step waits for a condition (altitude reached, mode confirmed, distance below tolerance) with a timeout.
- **Takeoff confirmed by physics, not by the reply.** At low simulation speed the takeoff ACK can arrive after MAVROS's timeout. The code therefore checks that the drone is actually climbing, retries, and **lands if takeoff fails**, so the vehicle is never left armed.
- **"Landed" requires `connected == true`.** When the link drops, MAVROS publishes a placeholder state with `armed = false`. Without this check, a disconnection looked like a successful landing (seen once: "landed" after 14 s).
- **Correct QoS.** Position topics are published as best-effort sensor data, so the nodes subscribe with `qos_profile_sensor_data`.
- **Shared `CopterBase` class.** Connection, arming, mode changes, takeoff, landing and `goto()` are written once and reused by every copter mission.

## 7. Results

- **Mission 1:** completed several times, including after the robustness fixes (landing ≈ 190 s of real time at low simulation speed, consistent with the autopilot's own `Disarming motors` message).
- **Mission 2:** completed. Heading error ≈ −3.1° to −3.5° during the circle, caused by the yaw controller lagging behind a continuously moving target.
- **Mission 3 (team Gazebo VTOL):** completed after the airspeed fix below: VTOL takeoff, `Transition done`, all waypoints including the return turn, VTOL landing at home (`Mission 3 complete`, ≈ 16 min of real time). Altitude was held at ≈ 50 m during the whole cruise: MAVProxy reported no height change from the transition until the landing, and ArduPilot logged `VTOL airbrake … h=49.9` at the start of the approach. The quad-motor assist never triggered. Before the fix, the same mission sank to 14 m and needed `Alt assist` / `Angle assist … p=-32`.
- **Mission 3 (built-in QuadPlane):** completed in ≈ 2.2 min: VTOL takeoff, `Transition done`, all waypoints, VTOL landing at home.
- Videos of the three missions are attached to the delivery (sped up; the simulation ran at ~10–20 % of real time).

## 8. Known limitations

1. **Slow simulation with Gazebo.** Under WSLg, Gazebo renders on the CPU, so the real-time factor dropped to ~8–18 % (≈ 100 % without Gazebo). Because ArduPilot sends heartbeats once per *simulated* second, MAVROS sometimes declared the link lost. Raising `conn_timeout` (`ros2 param set /mavros/sys conn_timeout 60.0`) helps.
2. **Plane waypoint acceptance.** ArduPlane accepts a waypoint within `WP_RADIUS` (≈ 90 m by default), so "reached" is logged well before the aircraft is over the point. This is expected fixed-wing behaviour.
3. **Flat-earth conversion.** North/east offsets are converted to latitude/longitude with a local flat-earth approximation. That's fine at this scale (< 1 km), but not for long routes.
4. **Team Gazebo VTOL: altitude loss in cruise (diagnosed and fixed).** On the first runs, the aircraft slowly lost altitude after the transition (55 m → ground) and crashed. What the logs showed:
   - `ArduPilot controller has reset` was a packet-timing hiccup (`Drained n packets`), not an autopilot reboot. There were no boot messages during the flight.
   - `/mavros/vfr_hud`: the world has **no wind**, yet the estimated airspeed differed from groundspeed by ~3 m/s, with the sign depending on the heading (east: airspeed 7.8 vs groundspeed 11.4, throttle 1.0; south: airspeed 11.2 vs groundspeed 9.8, throttle 0.25). The model has no airspeed sensor (`ARSPD_TYPE 0`), so ArduPilot *estimates* airspeed and that estimate invented a phantom wind. On some headings it believed it was below the 9 m/s minimum, so TECS applied full throttle and pitched down to gain speed (`Angle assist … p=-32`). That traded height for speed, and the aircraft sank.
   - **Fix:** a simulated airspeed sensor, `ARSPD_TYPE 100` + `ARSPD_USE 1`. With the JSON/Gazebo backend, SITL computes it from Gazebo's true velocity. Also `Q_ASSIST_SPEED 8` + `Q_ASSIST_ALT 15` as a quad-motor safety net (`-1` disables it). See `vtol_fix/gazebo-vtol-gimbal.parm`.
   - Side note: the original `.parm` file had no final newline, so a line appended with `>>` was glued into the last comment and silently ignored.
5. **No plots yet.** Position and heading are only logged to the terminal. Next step: record with `ros2 bag` or use ArduPilot `.BIN` logs to plot the tracking error.
