# ROS_Drone: decentralised UAV swarm on ROS 2

> Part of the FYP **"AI-Powered Cooperative Drone Swarm for Autonomous Area Coverage and Object Detection"**
> (Department of Computer Engineering, UET Taxila · industry partner SkyTech).
> Stack: **ROS 2 Humble · MAVROS · ArduPilot Copter SITL · QGroundControl** · Python 3

**Status (16 Dec 2026):** coverage plan steps 1 and 2 are in: every agent loads and checks one shared [mission file](#61-mission-file) and reports its position in one [shared map frame](#62-shared-map-frame). Coverage cells and strips come next.

**Earlier (2 Dec 2026):** 3 drones flew a full mission in ArduPilot SITL, each controlled by its own identical ROS 2 node, with **no central controller**. All 3 armed, waited for each other at their altitude layers, flew 4/4 waypoints, and landed and disarmed.

---

## Table of contents
1. [Goal](#1-goal)
2. [How the swarm works](#2-how-the-swarm-works)
3. [Repository structure](#3-repository-structure)
4. [Setup (one time)](#4-setup-one-time)
5. [Run: one drone](#5-run-one-drone)
6. [Run: 3-drone decentralised swarm](#6-run-3-drone-decentralised-swarm)
7. [Watching the drones in QGroundControl](#7-watching-the-drones-in-qgroundcontrol)
8. [Results](#8-results)
9. [Problems we hit and how we fixed them](#9-problems-we-hit-and-how-we-fixed-them)
10. [Known issues and next steps](#10-known-issues-and-next-steps)
11. [Related repositories](#11-related-repositories)

---

## 1. Goal

The FYP aims to build a swarm of 3 drones that covers an area together and detects objects on board, **without depending on a central controller**:

| Feature | Earlier work (BCD baseline, MAVSDK) | Target (this repo, ROS 2) |
|---|---|---|
| Control | One script commands all 3 drones | Each drone runs its own identical node |
| Area split | Computed before take-off by one script | Computed on board by every drone |
| Drone loss | Its region is left uncovered | Automatic re-partition |
| Spacing | Altitude layers + hold/evade in one script | Shared states + separation rules |
| Detection | Tested separately | On board in flight, geo-tagged |

This repo builds that target step by step. First milestones (done): fly one drone through ROS 2, then fly 3 drones, decentralised.

The coverage work then follows the implementation plan (v4, section 7), one step at a time:

| Plan step | What | Status |
|---|---|---|
| 1 | Mission YAML and validation rules | done ([6.1](#61-mission-file)) |
| 2 | Common GPS → ENU conversion, one shared map frame | done ([6.2](#62-shared-map-frame)); SITL check below still to run |
| 3 | Obstacle map, coverage cells, strips | next |
| 4 | Bid cost, allocation rounds, claim/ACK messages | |
| 5 | Fly assigned strips in SITL, camera-footprint coverage | |
| 6 | ACTIVE/SUSPECT/LOST, lease expiry, regrouping, reallocation | |
| 7 | Collision decision rule | |

---

## 2. How the swarm works

```text
                    ground: ros2 topic pub /swarm/start   (the only thing the ground sends)
                                        │
          ┌──────────────── /swarm/states  (DroneState, 5 Hz from every drone) ───────────────┐
          │                             │                                                     │
   /uav1/swarm_agent             /uav2/swarm_agent                                    /uav3/swarm_agent
          │                             │                                                     │
   /uav1/mavros  ── UDP 14550    /uav2/mavros  ── UDP 14560                          /uav3/mavros  ── UDP 14570
          │                             │                                                     │
   ArduPilot SITL -I0 (sysid 1)  ArduPilot SITL -I1 (sysid 2)                         ArduPilot SITL -I2 (sysid 3)
```

Every drone runs the **same** `swarm_agent` node in its own namespace. There is no leader. Each agent:

- **broadcasts** its own `DroneState` (phase, armed, mode, GPS, height, battery, and its position in the shared map frame) on `/swarm/states` and listens to the others,
- **decides by itself** when to move on, using the same rules as its peers:
  - `READY` → waits for `/swarm/start` **and** for every peer to be READY,
  - `AT_LAYER` → waits until every live peer has reached its own altitude layer,
- flies **its own task**: for now an 8 m square around its own home, at its own layer (8 / 11 / 14 m),
- **holds** if a peer with right of way (lower id) is closer than 5 m horizontally and 2 m vertically, measured in the shared map frame when a mission is loaded (GPS distance otherwise),
- **ignores a lost peer**: messages older than 3 s, or a peer whose autopilot link is down, so one failed drone never blocks the others,
- **lands** where it is if its battery drops below 25 %.

Phases: `BOOT → READY → ARMING → TAKEOFF → AT_LAYER → MISSION → RETURN → LANDING → LANDED`

---

## 3. Repository structure

```text
ROS_Drone/                       # the repo root is the colcon workspace
├── README.md
├── .gitignore                   # build/ install/ log/
└── src/
    ├── swarm_interfaces/        # ament_cmake: messages shared by the drones
    │   ├── msg/DroneState.msg
    │   ├── CMakeLists.txt
    │   └── package.xml
    └── swarm_drone/             # ament_python: the flight nodes
        ├── swarm_drone/
        │   ├── drone_base.py    # shared MAVROS plumbing (topics, non-blocking services, setpoints)
        │   ├── geo_frame.py     # MapFrame: GPS <-> shared map frame (ENU about the mission origin)
        │   ├── geo.py           # polygon checks (area, self-crossing) in map metres
        │   ├── mission_loader.py # load + validate the mission YAML, log its settings
        │   ├── single_drone.py  # step 1: GUIDED → arm → take off → square → land
        │   └── swarm_agent.py   # step 2: one decentralised agent, run once per drone
        ├── mission/
        │   └── uet_hostels_test_01.yaml # UET hostels test area (plan v4 format)
        ├── test/                        # unit tests (no ROS needed)
        │   ├── test_mission_loader.py
        │   └── test_geo_frame.py
        ├── launch/
        │   ├── single_drone.launch.py   # MAVROS /uav1 + single_drone
        │   └── swarm.launch.py          # N × (MAVROS /uavN + swarm_agent /uavN)
        ├── package.xml
        ├── setup.py
        └── setup.cfg
```

**Topics and services used**

| Name | Type | Who |
|---|---|---|
| `/swarm/states` | `swarm_interfaces/DroneState` | every agent publishes and subscribes |
| `/swarm/start` | `std_msgs/Empty` | ground → all agents |
| `/uavN/map_pose` | `geometry_msgs/PoseStamped` (`frame_id: map`) | agent N, its position in the shared map frame (only with a mission file) |
| `/uavN/mavros/state` | `mavros_msgs/State` | MAVROS → agent N |
| `/uavN/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | MAVROS → agent N |
| `/uavN/mavros/global_position/global` | `sensor_msgs/NavSatFix` | MAVROS → agent N |
| `/uavN/mavros/battery` | `sensor_msgs/BatteryState` | MAVROS → agent N |
| `/uavN/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | agent N → MAVROS |
| `/uavN/mavros/set_mode`, `cmd/arming`, `cmd/takeoff` | MAVROS services | agent N → MAVROS |

**Swarm agent parameters** (set in `swarm.launch.py` or with `--ros-args -p name:=value`)

| Parameter | Default | Meaning |
|---|---|---|
| `drone_id` | 1 | this drone's id (also its SITL sysid) |
| `num_drones` | 3 | how many peers to wait for at start |
| `layer_alt` | 0 = auto | cruise altitude; auto = 8 + 3·(id − 1) m |
| `square_size` | 8.0 m | side of the test square |
| `wp_tolerance` | 0.8 m | waypoint reached (3-D) |
| `safe_dist` / `vertical_safe` | 5.0 / 2.0 m | separation rule |
| `peer_timeout` | 3.0 s | silence after which a peer counts as lost |
| `battery_min` | 25 % | land below this |
| `mission_file` | empty | mission YAML to load, check and log ([6.1](#61-mission-file)); empty = test square, no map frame |
| `home_alt_offset_m` | 0.0 m | this drone's home ground minus the origin ground; 0 in SITL ([6.2](#62-shared-map-frame)) |

---

## 4. Setup (one time)

Tested on Ubuntu 22.04 + ROS 2 Humble + ArduPilot SITL (ArduCopter 4.3.0-dev).

```bash
# ROS 2 Humble must already be installed
sudo apt update
sudo apt install -y ros-humble-mavros ros-humble-mavros-extras python3-colcon-common-extensions \
                    python3-yaml python3-pytest python3-matplotlib   # matplotlib only for mission_check --plot
wget https://raw.githubusercontent.com/mavlink/mavros/ros2/mavros/scripts/install_geographiclib_datasets.sh
sudo bash ./install_geographiclib_datasets.sh
echo "source /opt/ros/humble/setup.bash" >> ~/.bashrc && source ~/.bashrc

# Humble's message generator needs empy 3, not empy 4 (see problem 1 below)
pip3 install empy==3.3.4
```

Clone and build:
```bash
git clone https://github.com/oye-ahmad/ROS_Drone.git
cd ROS_Drone
colcon build --symlink-install
source install/setup.bash
```
✅ Check: `ros2 interface show swarm_interfaces/msg/DroneState` prints the message.

---

## 5. Run: one drone

Close QGroundControl first, or untick its UDP auto-connect ([section 7](#7-watching-the-drones-in-qgroundcontrol)), because it takes port 14550.

**Terminal 1: SITL**
```bash
cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter -I0 --sysid 1 --console
```
Wait for `EKF3 IMU0 is using GPS`.

**Terminal 2: ROS 2**
```bash
cd ~/ROS_Drone && source install/setup.bash
ros2 launch swarm_drone single_drone.launch.py
```
Expected log: `BOOT -> ARMING -> TAKEOFF -> MOVE`, `waypoint 1/4 … 4/4`, `LANDING -> DONE`. The drone flies a 10 m square at 10 m and lands.

---

## 6. Run: 3-drone decentralised swarm

**Terminals 1–3: three SITL drones at the UET mission origin, 5 m apart going East**
```bash
cd ~/ardupilot/ArduCopter
sim_vehicle.py -v ArduCopter -I0 --sysid 1 --custom-location=33.7703100,72.8234490,520,0 --console   # -> UDP 14550
sim_vehicle.py -v ArduCopter -I1 --sysid 2 --custom-location=33.7703100,72.8235030,520,0 --console   # -> UDP 14560
sim_vehicle.py -v ArduCopter -I2 --sysid 3 --custom-location=33.7703100,72.8235569,520,0 --console   # -> UDP 14570
```
The homes are the mission origin and the points 5 m and 10 m East of it in the map frame, all at the origin's ground altitude (520 m), so every drone's height above its own home equals its map z. Keep the altitude the same as `origin.alt_amsl_m` in the mission file. (The 2 Dec flight in section 8 used the ArduPilot default site near Canberra, `-35.3632620,149.1652380,584`, with the same 5 m spacing; that still works without a mission file.)
Do **not** add `--out=udp:...` for ports 14550/60/70: `-I N` already sends to 14550 + 10·N.

**Terminal 4: MAVROS × 3 + agents × 3**
```bash
cd ~/ROS_Drone && source install/setup.bash
ros2 launch swarm_drone swarm.launch.py num_drones:=3 \
    mission_file:=$(ros2 pkg prefix swarm_drone)/share/swarm_drone/mission/uet_hostels_test_01.yaml
```
Leave out `mission_file:=...` to fly the old test square without a mission or map frame.
Wait until every agent logs `BOOT -> READY` (each needs a heartbeat and a GPS fix).

**Terminal 5: start**
```bash
source /opt/ros/humble/setup.bash
ros2 topic pub -r 1 /swarm/start std_msgs/msg/Empty "{}"
```
Press Ctrl+C once all three agents log `start received`. Sending it more than once is harmless. Don't use `--once` (see problem 2 below).

**Useful checks**
```bash
ros2 topic list | grep mavros/state                 # /uav1, /uav2, /uav3
ros2 topic echo /swarm/states --field phase         # phases of all drones
ros2 topic echo /uav2/map_pose --field pose.position # drone 2 in the shared map frame
```

**Emergency: land all drones**
```bash
for i in 1 2 3; do ros2 service call /uav$i/mavros/set_mode mavros_msgs/srv/SetMode "{custom_mode: 'LAND'}"; done
```

### 6.1 Mission file

A mission is one YAML file shared by every agent: `src/swarm_drone/mission/uet_hostels_test_01.yaml` is the UET hostels test area (format from plan v4, section 3). Every value is concrete; `cell_size_m`, `priority` and `obstacles_gps` are optional and fall back to the defaults written next to them.

- **Map frame:** ENU (x East, y North, z Up) about `origin`, `frame_id: map` (see [6.2](#62-shared-map-frame)).
- **Altitude:** every `*_alt_m` is metres above the ground at the origin (`origin.alt_amsl_m`). Start every SITL drone with that same home altitude, e.g. `--custom-location=33.770310,72.823449,520,0`, so each drone's height above its own home equals its map z.
- **Cell size:** from the camera footprint at `survey_alt_m`, short side × (1 − overlap); the loader refuses a larger `cell_size_m`.
- **Assumed values** to replace before trusting results: ground elevation 520 m (check against a DEM), the 60° / 640×480 camera (must match the Gazebo camera SDF), and `energy.use_pct_per_km: 10` (calibrate from one SITL flight).

Check a file by hand (prints every setting, including the boundary in map coordinates, its area and side lengths; exit code 1 if it is refused):
```bash
ros2 run swarm_drone mission_check src/swarm_drone/mission/uet_hostels_test_01.yaml
ros2 run swarm_drone mission_check src/swarm_drone/mission/uet_hostels_test_01.yaml --plot uet_map.png
```
`--plot` saves a picture of the converted boundary (corners, side lengths, origin, obstacles) in the map frame, to look over before a run. With no file name it writes `<mission_id>_map.png`.
Give it to the swarm; each agent loads it, logs every setting, and refuses to start if the file is invalid or does not list its own `uavN`:
```bash
ros2 launch swarm_drone swarm.launch.py num_drones:=3 \
    mission_file:=$(ros2 pkg prefix swarm_drone)/share/swarm_drone/mission/uet_hostels_test_01.yaml
```
The loader refuses missing or duplicate points, a repeated closing point, out-of-range GPS, a vertex more than 2 km from the origin (swapped lat/lon), a boundary that crosses itself, a mission_id that differs from the file name, bad drone names, unknown keys (typos), placeholder values such as `<set per mission>`, altitudes above the geofence ceiling, a cell larger than the camera allows, bid weights that do not sum to 1, and timing out of order:
`heartbeat.period_s < suspect_timeout_s < ack_timeout_s < heartbeat.timeout_s <= lease_s` and `plan_confirm_timeout_s < heartbeat.timeout_s < lease_s`.

Without `mission_file` the agents fly the old test square, as before.

### 6.2 Shared map frame

Each drone's `mavros/local_position` is measured from **its own** take-off point, so two drones' local positions can't be compared. With a mission file, every agent instead builds the same `MapFrame` (`geo_frame.py`) from the mission origin and uses it for everything shared:

- **Frame:** ENU, x East, y North, z Up, metres, `frame_id: "map"`, origin = `origin` in the mission file. The conversion is the exact WGS84 geodetic → ECEF → ENU transform (the same one as GeographicLib's LocalCartesian and pymap3d; the tests check it against pymap3d). It is written out in plain Python, so the drones need no extra package.
- **Boundary:** converted when the mission loads. The log shows each corner in map metres, the area and every side length. For the UET area: A (64.2, 80.8), B (229.2, −60.0), C (190.6, −185.7), D (−11.1, −219.6); area 42 101 m²; sides A-B 216.9 m, B-C 131.5 m, C-D 204.5 m, D-A 309.7 m.
- **Drone positions:** x and y come from the drone's GPS fix. z is its height above its own home (from `local_position`) plus `home_alt_offset_m`, i.e. height above the origin ground. MAVROS's GPS altitude is not used for z, because it is above the WGS84 ellipsoid, not above sea level. Each agent publishes this on `/uavN/map_pose` and in the `map_x / map_y / map_z` fields of `DroneState` (`map_valid` is false until the drone has a GPS fix).
![UET boundary in the map frame](docs/uet_hostels_test_01_map.png)

- **Accuracy:** GPS → map → GPS returns the same point to well under a millimetre. Over this ~300 m area, flat map distances differ from true ground distances by under 5 cm.

**SITL check (to run):** start the three drones with the commands in section 6, launch with the mission file, and leave them on the ground. Expected:
```bash
ros2 topic echo /uav1/map_pose --field pose.position --once   # x ~ 0,  y ~ 0, z ~ 0
ros2 topic echo /uav2/map_pose --field pose.position --once   # x ~ 5,  y ~ 0, z ~ 0
ros2 topic echo /uav3/map_pose --field pose.position --once   # x ~ 10, y ~ 0, z ~ 0
```
SITL's simulated GPS adds some noise, so allow about ±0.5 m.

### 6.3 Unit tests (no ROS needed)

```bash
cd src/swarm_drone && python3 -m pytest test/ -q
```
They cover the mission loader (the UET file loads, each kind of bad file is refused, optional fields default) and the map frame (origin is (0, 0, 0), round trips stay within a centimetre, A–D side lengths match an independent distance calculation, every agent gets identical coordinates, the SITL homes come out 5 m apart). The pymap3d / GeographicLib / matplotlib comparisons run only when those packages are installed.

---

## 7. Watching the drones in QGroundControl

QGC must not take UDP 14550 (drone 1 needs it for MAVROS), so each SITL sends QGC a copy on a spare port.

1. In each MAVProxy console (the `sim_vehicle.py` terminals):
   ```
   output add 127.0.0.1:14551     # drone 1
   output add 127.0.0.1:14561     # drone 2
   output add 127.0.0.1:14571     # drone 3
   ```
2. QGC → Application Settings → General → AutoConnect: **untick UDP**.
3. QGC → Application Settings → Comm Links → Add three **UDP** links on ports **14551**, **14561**, **14571**, then **Connect** each one.

All three drones appear on one map. Switch between them with the vehicle selector at the top. For a quick look without QGC, add `--map` to each `sim_vehicle.py` (one map window per drone).

---

## 8. Results

### 8.1 First decentralised 3-drone flight (2 Dec 2026, ArduPilot SITL)

Setup: 3 × ArduCopter SITL (quad, built-in physics), homes 5 m apart, 3 × MAVROS, 3 × `swarm_agent`, QGC watching on spare ports. Times are seconds after `/swarm/start` was received, read from the ROS log.

| Event | Drone 1 | Drone 2 | Drone 3 |
|---|---|---|---|
| Start received, GUIDED accepted | 0.0 / 0.3 | 0.0 / 0.2 | 0.0 / 0.2 |
| Armed | 1.4 | **49.4** (agent kept retrying) | 1.3 |
| Reached own layer (8 / 11 / 14 m) | 9.4 | 58.6 | 11.7 |
| Left layer, started mission (sync) | 58.7 | 58.7 | 58.7 |
| Waypoints reached | 4 / 4 | 4 / 4 | 4 / 4 |
| Mission time (square) | 15.7 s | 16.4 s | 16.2 s |
| Landed and disarmed | 94.0 | 99.8 | 102.8 |

What this shows:

- **No central controller:** each drone decided every step itself from `/swarm/states`; the ground sent only the start message.
- **Layer sync works:** drones 1 and 3 reached their layers after about 10 s and **waited ~49 s** for drone 2, then all three started the mission within 0.1 s of each other.
- **Retry works:** drone 2 did not arm on its first attempts; its agent kept retrying once a second, and the swarm continued once it armed.
- **Landing:** all three hit the ground at about 0.48 m/s and ArduPilot disarmed them automatically.

`RETURN -> LANDING` happens immediately because the square's last waypoint is the home point, so the drone is already above home. That is expected, not a bug.

### 8.2 Single drone (step 1)
`single_drone` flew GUIDED → arm → take off to 10 m → 10 m square → LAND in SITL.

---

## 9. Problems we hit and how we fixed them

| # | Symptom | Cause | Fix |
|---|---|---|---|
| 1 | `colcon build` of `swarm_interfaces` failed in the message generator | empy 4 is installed by pip, but ROS 2 Humble's `rosidl` needs the empy 3 API | `pip3 install empy==3.3.4`, then rebuild (`rm -rf build install log && colcon build --symlink-install`) |
| 2 | All agents stuck in `READY`, drones never moved, no `start received` in the log | `ros2 topic pub --once` sends one message and exits before DDS discovery reaches the agents, so the message is lost | publish continuously: `ros2 topic pub -r 1 /swarm/start std_msgs/msg/Empty "{}"`, Ctrl+C after `start received` |
| 3 | Drone 2 armed ~49 s after the others | not visible in the ROS log; most likely an ArduPilot pre-arm check still settling on that instance | the agent retries automatically; check drone 2's MAVProxy console for `PreArm:` messages next run |
| 4 | Many `TM: RTT too high`, `WP: timeout`, `PR: request param timeout` warnings at start-up | MAVROS and QGC both download all parameters and missions at the same time | harmless; they stop after ~1 min (`parameters list received`) |
| 5 | `CMD: Unexpected command 11 / 512, result 0` warnings | MAVROS logs ArduPilot's acks for mode changes and message-rate requests | harmless |

Lessons carried over from the earlier MAVSDK swarm work:

- Never call `rclpy.spin_until_future_complete()` inside a timer or callback; it deadlocks. Every service call in `drone_base.py` is non-blocking (`call_async` + callback), retried at most once a second.
- Map axes are ENU: x = East, y = North.
- Close QGroundControl or move it to spare ports; port 14550 belongs to drone 1.

---

## 10. Known issues and next steps

**Known issues / limits**

- The mission is a fixed test square per drone. There is no coverage planning yet.
- The test square is still flown relative to each drone's **own** home. The shared map frame exists (plan step 2), but no task uses it for waypoints yet; that starts with the coverage strips.
- Separation is a simple "lower id has right of way → hold" rule, using map-frame distance when a mission is loaded. The full collision rule is plan step 7.
- Map z assumes every drone's home ground is at the origin's altitude unless `home_alt_offset_m` is set (true in SITL; needs a surveyed value per drone for hardware).
- Assumed values in the mission file (520 m ground, the 60° camera, 10 %/km battery use) still need checking.
- The start still comes from the ground once (`/swarm/start`). After that the ground has no role.

**Next steps**

1. **Run the step 2 SITL check** in [6.2](#62-shared-map-frame): three drones on the ground report x ≈ 0, 5, 10 m in the one map.
2. **Plan step 3:** obstacle map, coverage cells from the camera footprint, strips.
3. **Plan steps 4–7: decentralised strip auction** (the proposed method): bids on whole-route cost, claim/ACK agreement, camera-confirmed coverage, reassignment after a drone loss, and the collision rule. Compared against nearest-drone assignment as the baseline.
4. **Compare against the BCD baseline** (99.2 % coverage, 2:39 mission in the earlier MAVSDK work) on coverage, overlap and mission time.
5. **Gazebo + camera + YOLOv8** (TensorRT FP16) per drone, with geo-tagged detections on `/swarm/detections`.
6. **Hardware:** Jetson Xavier NX (ROS 2 Humble in Docker on JetPack 5), MAVROS over serial to Pixhawk + Here3, hexacopter frames, flight tests with SkyTech.

---

## 11. Related repositories

- [UAV_SWARM](https://github.com/oye-ahmad/UAV_SWARM): FYP log, computer vision (YOLOv8 on VisDrone), first ROS 2 mission controller
- [Boustrophedon-Coverage-Algorithm-with-obstacles](https://github.com/oye-ahmad/Boustrophedon-Coverage-Algorithm-with-obstacles): BCD planners and the 3-drone MAVSDK baseline (99.2 % coverage)

## Team
Zainab Abbasi · Muhammad Ahmad · Mahnoor · Ahmad

Supervisor: Dr. Muhammad Haroon Yousaf 

· Industry advisor: Engr. M. Muzammal Shahzad (SkyTechInn)

