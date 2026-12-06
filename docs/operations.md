# Operations reference

[Project overview](../README.md) · [Requirements](REQUIREMENTS.md) · [Evidence limits](verification_matrix.md)

Commands below run from the repository root. This reference describes available mechanisms; it does not certify every configuration. The flagship is the [recorded recovery demo](golden_demo.md).

## Stack

| Component | Version |
|-----------|---------|
| PX4 Autopilot (SITL) | v1.15+ |
| Gazebo Harmonic | gz-sim 8.x |
| ROS 2 | Humble |
| px4_msgs + Micro XRCE-DDS | native PX4 bridge |
| MAVROS2 | ros-humble-mavros (optional GCS relay) |
| MAVSDK-Python | 2.0+ |
| QGroundControl | Daily / Stable |
| Ubuntu | 22.04 |

---

## Architecture

```
full_stack.launch.py
  ├── PX4 SITL + Gazebo (obstacle_world)
  ├── MicroXRCEAgent :8888
  └── offboard_mission (ROS 2)
        px4_msgs + XRCE-DDS
              │
              └──── UDP :14540 ──── PX4 SITL
                                       │
                                  UDP :14550 → QGroundControl

MAVSDK scripts (mission.py / offboard_avoidance.py)
  Python → gRPC :50051 → mavsdk_server → MAVLink → PX4
```

---

## What's Included

### ROS 2 Package — `src/px4_offboard/`

| Node / Launch | Command | Description |
|---------------|---------|-------------|
| `full_stack` | `ros2 launch px4_offboard full_stack.launch.py` | One-shot: PX4 + XRCE + mission |
| `offboard_mission` | `ros2 run px4_offboard offboard_mission` | State machine + AABB avoidance + failsafes + mission executive + CSV log |
| `offboard_control` | `ros2 run px4_offboard offboard_control` | Minimal hover — baseline sanity check |
| `demo_hud` | (via full_stack / run_demo) | Presentation console: phase, avoidance, resources |
| `vv_replay` | `ros2 run px4_offboard vv_replay -- <csv>` | Offline V&V: requirement checks on flight logs |

### MAVSDK Scripts

| File | Description |
|------|-------------|
| `examples/mavsdk/mission.py` | Lawnmower grid scan — 3×3 GPS waypoint mission, CSV telemetry |
| `examples/mavsdk/obstacle_avoidance.py` | Pre-planned 8-waypoint path around all 5 obstacles |
| `examples/mavsdk/offboard_avoidance.py` | Reactive OFFBOARD loop — geometry detection, NED control |
| `examples/mavsdk/fly.py` | Minimal takeoff / 10 s hover / land test |
| `examples/mavsdk/plot_flight.py` | Post-flight plot (GPS or mission NED logs) |

### Simulation & Config

| File | Description |
|------|-------------|
| `worlds/obstacle_world.sdf` | Gazebo Harmonic world — 5 color-coded static obstacles |
| `launch/simulation.launch.py` | PX4 SITL + Gazebo (+ optional MAVROS2) |
| `config/offboard_mission.yaml` | Mission / avoidance / failsafe parameters |
| `config/mavros_params.yaml` | MAVROS2 FCU URL, plugin allowlist, TF |
| `scripts/run_full_stack.sh` | Build-if-needed + launch helper |

---

## Obstacle World Layout

Five static obstacles in `worlds/obstacle_world.sdf` (GPS origin `47.397742°N, 8.545594°E`):

The training area includes a 30×60 m high-contrast course surface, 5 m reference
grid, marked launch and landing pads, illuminated perimeter beacons, obstacle roof markers,
and visual landmarks outside the flight corridor. Decorative scenery is
visual-only and does not introduce collision geometry that is missing from the
avoidance map.

```
N (north)
^
50 |                          ★ landing pad / WP8
46 |              ● WP7
38 |                  [OB5 purple wall  0m east]
36 |                   ● WP6 (east of OB5)
32 |              ● WP5
24 | [OB3 green]      ● WP4      [OB4 blue]
15 |    ● WP2    ● WP3
10 |   [OB1 red -6m east]       [OB2 orange 10m east]
 5 |    ● WP1
 0 |  ★ SPAWN
   +---------------------------------------------> E (east)
       -10        0        10          meters
```

| Name | Position (E, N) | Size | Height | Note |
|------|-----------------|------|--------|------|
| OB1 | (-6m, 10m) | 3×3m | 11.5m | Taller than the fence ceiling — climb is not an option |
| OB2 | (10m, 10m) | 3×3m | 6m | Off to the side, rarely on the flight path |
| OB3 | (-8m, 24m) | 5×3m | 4m | Widened — tighter corridor with OB4 |
| OB4 | (6m, 24m) | 3×2m | 5m | Widened — tighter corridor with OB3 |
| OB5 | (0m, 38m) | 5×3m | 11.5m | Taller than the fence ceiling — climb is not an option |

---

## State Machine — `offboard_mission`

```
PREFLIGHT → ARMING → TAKEOFF → HOVER → MOVE → LANDING
                                 ↘ FAILSAFE (land) ↗
```

| Transition | Condition |
|-----------|-----------|
| PREFLIGHT → ARMING | 2 s setpoint pre-stream complete |
| ARMING → TAKEOFF | `nav_state=14` AND `arming_state=2` |
| TAKEOFF → HOVER | `\|z_err\|` < takeoff tolerance |
| HOVER → MOVE | hover hold complete |
| MOVE → LANDING | All waypoints reached (or circle orbits done) |
| * → FAILSAFE | Position timeout, mission timeout, or stuck in avoidance |

In **MOVE**, every setpoint passes through:

```
trajectory_generator()
    → _detect_obstacle()   # sensor topic override OR AABB vs SDF map
    → _apply_avoidance()   # climb-over if possible, else sidestep + smooth
    → publish_setpoint()
```

### Trajectory modes

```bash
# Reactive path through the obstacle field (default) — avoidance engages
ros2 launch px4_offboard full_stack.launch.py trajectory_mode:=waypoints

# Pre-planned clearance path (matches MAVSDK obstacle_avoidance.py)
ros2 launch px4_offboard full_stack.launch.py trajectory_mode:=course hover_alt_m:=8.0

# Orbit then land after max_orbits
ros2 launch px4_offboard full_stack.launch.py trajectory_mode:=circle
```

Or edit `config/offboard_mission.yaml` / pass `--params-file`.

### Sensor hook / live LiDAR

Default full-stack launch uses **`gz_x500_lidar_2d`** plus `lidar_sectors`, which reads the Gazebo GPU LiDAR and publishes:

```bash
/px4_offboard/obstacle_dir      # front | left | right | none
/px4_offboard/scan              # sensor_msgs/LaserScan (RViz)
/px4_offboard/lidar_sector_mins # [front, left, right] metres
```

Choose the evidence source with `obstacle_source:=hybrid|sensor_only|map_only`.
`hybrid` preserves map fallback for development. `sensor_only` accepts only fresh
LiDAR and enters FAILSAFE if the sensor times out; recruiter demo mode uses this
setting so avoidance cannot be attributed to the known world map.

In `course` mode, the controller now runs an eight-connected A* planner over the
known obstacle map. Obstacles are inflated by `planner_clearance_m`, grid turns
are simplified into smooth line-of-sight legs, and only a forward LiDAR blockage
can override the route. A new forward return is inserted into the map and causes
a route replan; side returns are expected while passing safely beside obstacles.
Sensor replanning is available with `planner_sensor_replan_enable:=true` and an
emergency threshold that defaults to 1.5 m. It is disabled for the known-world
demo because short body/ground returns during vehicle tilt can otherwise disturb
an already verified map route. Use `waypoints` mode for the LiDAR-only avoidance
demo and `course` mode for deterministic global planning.

```bash
ros2 launch px4_offboard full_stack.launch.py use_lidar:=true vehicle:=gz_x500_lidar_2d
ros2 launch px4_offboard full_stack.launch.py obstacle_source:=sensor_only
ros2 topic echo /px4_offboard/obstacle_dir
```

### Forward stereo camera

`models/x500_lidar_2d/model.sdf` (this repo's tracked override of PX4's stock
`x500_lidar_2d`) merges in PX4's stock `mono_cam` plus this repo's
`mono_cam_right` (identical intrinsics, 0.06m baseline) alongside the 2D
LiDAR, so the vehicle carries a real forward-facing stereo pair in Gazebo —
actual rendered sensors, not the web replay's FPV viewing angle (see below).
Install it like the LiDAR override (step 1):

```bash
cp -r models/lidar_2d_v2 models/x500_lidar_2d models/mono_cam models/mono_cam_right \
  ~/PX4-Autopilot/Tools/simulation/gz/models/
```

> **Camera consumers need PX4's `GZ_IP`.** PX4 starts the Gazebo server with
> `GZ_IP=127.0.0.1`. Gazebo's camera sensors render only while a subscriber is
> registered with them, and gz-transport registers a subscriber only when it is
> on the same interface as the server. Anything reading camera frames from a
> PX4-launched Gazebo (`camera_bridge`, `scripts/gz_cam_sub`, `gz topic -e`)
> must run with `GZ_IP=127.0.0.1` or the cameras stay dark and no error says
> why; `full_stack.launch.py` sets it for its own nodes. Details and the list
> of things ruled out are in [BUG-017](../bugs/BUG-017.md).

`camera_bridge` republishes the raw Gazebo frames as ROS `sensor_msgs/Image`:

```bash
ros2 launch px4_offboard full_stack.launch.py use_camera:=true
ros2 run rqt_image_view rqt_image_view /px4_offboard/camera/image_raw
```

`/px4_offboard/camera_healthy` (`std_msgs/Bool`) drops to false if frames go
stale for more than 1 s. The mission/avoidance stack itself still doesn't
consume this feed — `vision_marker_node` (below) is the one real consumer
so far.

> Note: the web replay's "FPV" view (`view` toggle in `web/replay/`) is a
> Three.js camera angle over recorded telemetry, unrelated to this sensor —
> it renders no imagery and reads no Gazebo topic.

### Stereo visual odometry + IMU fusion, and the velocity PID

Opt-in, none of it changes the default mission: `use_camera:=true use_stereo:=true use_sensor_fusion_vio:=true`.

```text
 mono_cam (left) ─┐                                  ┌─ vo_status ──► offboard_mission (logs it,
 mono_cam_right ──┴─ camera_bridge ×2 ─► stereo_depth ┤                 optional PID position source)
 PX4 SensorCombined (gyro/accel) ───────► ekf_fusion ─┴─ vo_pose / vehicle_visual_odometry*
 PX4 attitude + local position ─ seeds the filter before VO acquires, then only scores it
                                                          * published to PX4 only if publish_to_px4:=true
```

- **`stereo_depth.py`** — block-matching disparity → metric depth (0.06 m baseline) →
  tracked features lifted to 3D → PnP pose, expressed in body-FRD axes. Not SLAM:
  no map, no loop closure. Parameters (`VoConfig`) were chosen by replaying a
  recorded flight with `scripts/vo_offline_eval.py`, not by hand.
- **`ekf_fusion.py`** — 6-state position/velocity Kalman filter driven by IMU
  specific force, updated by VO velocity with a Mahalanobis gate and an absolute
  speed bound (stereo VO emits occasional absurd values). Attitude is gyro
  integration, tracked outside the covariance — a deliberate simplification, see
  the module docstring. VO rotation correction exists but is **off by default**
  (`vo_attitude_blend:=0.0`) because it measurably increased drift.
  The 2D LiDAR is not fused for localization: it is a planar range sensor with
  no altitude information and no map-relative measurement model here, so it
  stays an avoidance sensor.
- **`pid_control.py`** — with `control_mode:=velocity_pid` the mission node streams
  *velocity* setpoints during MOVE from a PID on (target − position), derivative
  on measurement, anti-windup, 3 m/s / 1.5 m/s limits. PX4's own cascade is
  unchanged underneath. `position_source:=fusion` closes the loop on the fused
  estimate instead of PX4's (falling back to PX4's whenever fusion is unhealthy,
  and logging which one was used).

Everything is logged per tick (`ctrl_mode`, `pos_source`, `vel_cmd_*`, `vo_*`) and
checked by `REQ-VO-001/002`, `REQ-CTL-001`, `REQ-ATT-001`, `REQ-OBS-003`
([catalog](REQUIREMENTS.md)). To fly and score one mission headless:

```bash
scripts/run_vo_validation.sh <tag> [position|velocity_pid] [px4|fusion]
#   env: HEADLESS=true  TRAJECTORY_MODE=course|waypoints  OBSTACLE_SOURCE=sensor_only|hybrid
#        VO_DEBUG_CSV=<file>  VO_DEBUG_FRAMES=<dir>  (per-update log / recorded stereo pairs)
PYTHONPATH=src/px4_offboard python3 -m px4_offboard.vv_replay demo_artifacts/vo_validation/<tag>.csv
```

Recorded stereo pairs (with PX4's pose and velocity) can be replayed offline to
tune the VO without another flight:
`scripts/vo_offline_eval.py demo_artifacts/vo_dataset --sweep`.

### Vision-based marker detection

`vision_marker_node` subscribes to `/px4_offboard/camera/image_raw` and runs
real ArUco detection (OpenCV, both the legacy `Dictionary_get`-based API and
the newer `ArucoDetector` class are supported — whichever the installed
OpenCV provides) against the actual frames, then publishes bearing,
elevation, and estimated range to the largest detected marker via pinhole
camera geometry:

```bash
/px4_offboard/vision_marker/visible  # std_msgs/Bool
/px4_offboard/vision_marker/bearing  # geometry_msgs/PointStamped: x=bearing_deg, y=elevation_deg, z=range_m
```

```bash
ros2 launch px4_offboard full_stack.launch.py use_camera:=true use_vision_marker:=true
```

`vision_marker.py` (pinhole geometry) and `vision_marker_detect.py` (the
actual OpenCV detection call, exercised against real synthetically-generated
marker images, not mocked) are both unit tested independently of ROS or
Gazebo — that part is fully verified. What is **not** yet done: there is no
physical ArUco marker placed in `worlds/obstacle_world.sdf`, since authoring
its texture/material placement can't be verified without confirming actual
camera rendering first (see the note above and in "Notes" below). Point the
node at any image topic carrying a real ArUco marker — sim or hardware — and
it will detect it; that part of the pipeline is genuinely done, just not
wired into this specific world yet.

### Precision landing

`precision_land` is the tracktor-beam landing law (spiral search, fly over the
marker at the current altitude, then a horizontal PI velocity loop while
descending) running as ordinary PX4 OFFBOARD setpoints. It is not a custom
QGroundControl flight mode: that mode in the ARK workspace comes from
`px4_ros2_interface_lib`, which this stack does not vendor. Stop
`offboard_mission` first — both nodes publish `fmu/in/trajectory_setpoint`.

The vehicle has to already be flying. With the search world up and
`camera_bridge` publishing `/px4_offboard/camera/image_raw`:

```bash
ros2 launch px4_offboard precision_land.launch.py
ros2 topic pub --once /px4_offboard/precision_land/enable std_msgs/msg/Bool "{data: true}"
ros2 run rqt_image_view rqt_image_view   # topic /image_proc
```

`/target_pose` is the marker in the camera optical frame. `/target_pose_world`
is the same point in local NED. Status is `/px4_offboard/precision_land/status`
(`idle`, `search`, `approach`, `descend`, `finished`, `failed`). Losing the
marker during approach or descent holds position; publish `enable` again to
restart the search. Defaults match the search-field markers (DICT_4X4_50,
1 m) and the downward camera 5 cm below the body origin. Gains match
tracktor-beam's `params.yaml` (`descent_vel` 0.6 m/s, `vel_p_gain` 1.7).

The controller and the solvePnP pose are unit-tested without Gazebo. Those tests check the optical-to-NED transform at several yaw angles, that a fix jumping more than 2 m is ignored, and that a lost marker publishes a position hold with NaN velocity so the previous descent command cannot keep running. A reappeared marker does not resume the descent until precision land is enabled again.

One headless SITL flight has been flown:

```bash
scripts/run_precision_land_sitl.sh
```

The vehicle took off to 6 m, flew north until the downward camera saw marker 4, then approached and descended. It touched down at north 14.088 m, east -3.877 m. The marker center in `search_field_targets.json` is north 14.17 m, east -3.93 m, so the horizontal error is **0.098 m**. Descent lasted 12.92 s. There were 0 marker-loss events. The oldest fix used during descent was 4.80 s (the timeout is 5 s), so the marker was nearly lost in the last moments and that loss path was not exercised in this flight. The report is [evidence/precision_land/sitl_report.json](../evidence/precision_land/sitl_report.json). It is one run, not a pinned manifest case, and it is not a physical-aircraft result. Ground truth was used only to score the landing after the vehicle was down.

### Integrated seeding sortie

The seeding law, the release supervisor, and precision landing can run as one sortie. `MissionOrchestrator` is the only setpoint owner. The ROS `precision_land` node must stay stopped, or it will publish a second trajectory stream.

```bash
scripts/run_integrated_seeding_sitl.sh
```

Architecture, gates, and the SITL result are in [integrated seeding](integrated_seeding.md). The low-altitude profile is the one this script flies. The 15,000 ft profile is not.


### Geo-cage & geofence

| Feature | Behavior |
|---------|----------|
| **Geo-cage** (soft) | Clamps setpoints inside a NED box (inset by `geocage_margin_m`) |
| **Geofence** (hard) | If position leaves the box → FAILSAFE (`land` / `hold` / `rtl`) |

Defaults cover the obstacle world: N∈[-5, 55], E∈[-23, 17], alt ≤ 12 m. Both start **enabled**.

```bash
# Runtime toggles
ros2 topic pub --once /px4_offboard/geocage_enable std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /px4_offboard/geofence_enable std_msgs/msg/Bool "{data: true}"

# Live status
ros2 topic echo /px4_offboard/fence_status
```

Optional: set `px4_fence_cmd: true` to also send PX4 `VEHICLE_CMD_DO_FENCE_ENABLE` (requires an onboard fence uploaded in QGC/params).

### Flight trail (Gazebo path visualization)

`flight_trail` drops cyan spheres along the path in Gazebo (orange while avoiding). Also publishes ROS Path/Marker for RViz.

```bash
ros2 run px4_offboard flight_trail
# clear trail
ros2 topic pub --once /px4_offboard/trail_clear std_msgs/msg/Bool "{data: true}"
# optional RViz
rviz2 -d $(ros2 pkg prefix px4_offboard)/share/px4_offboard/rviz/flight_trail.rviz
```

Included automatically in `full_stack.launch.py`.

The two-drone swarm runner (`python3 scripts/run_swarm_demo.py --gui`) and
`swarm_survey.launch.py` also start a trail renderer for each vehicle. Drone 1
uses a cyan trail and green planned route; drone 2 uses a pink trail and amber
planned route. Gold spheres mark planned waypoints. Each renderer uses shared
world coordinates and its own namespaced models, so trails remain aligned and
can be cleared independently (for example, `/px4_2/px4_offboard/trail_clear`).

The web replay imports its scenery from `worlds/obstacle_world.sdf`, including
the terrain, course markings, pads, landmarks, sky color and fog. After editing
the world, run `python3 scripts/export_gazebo_world.py` to refresh the checked-in
web scenery; CI checks that it stays synchronized. Historical recordings retain
their recorded obstacle geometry. Gazebo and Three.js use different renderers,
so lighting may differ slightly.

### Failsafes

| Guard | Default | Action |
|-------|---------|--------|
| Position timeout | 1.5 s | FAILSAFE → land |
| Mission timeout | 180 s | FAILSAFE → land |
| Stuck in avoidance | 12 s without WP progress | FAILSAFE → land |
| Geofence breach | when enabled | FAILSAFE → `geofence_action` |

### Mission executive + resource manager

Spacecraft-style onboard executive layered on the flight state machine. Pure logic lives in `mission_executive.py` (unit-tested); `offboard_mission` wires it into MOVE / failsafes.

| Mode | Trigger (defaults) | Action |
|------|--------------------|--------|
| `NOMINAL` | Resources healthy | Full waypoint set |
| `DEGRADED` | Battery ≤45%, link ≤55%, propellant ≤90 s, or high compute | Skip `science_waypoints` (default 2,4,6) |
| `SAFE` | Battery ≤25%, link ≤30%, propellant ≤45 s | Hold position (stop advancing) |
| `ABORT` | Battery ≤12%, link ≤10%, propellant ≤20 s, or link lost ≥8 s | FAILSAFE → land |

Simulated resources: battery fraction, link quality (tied to position freshness), compute load, propellant time budget. Drain rates rise while moving / avoiding / using LiDAR.

```bash
ros2 topic echo /px4_offboard/executive_status
ros2 topic echo /px4_offboard/mission_status   # includes executive_mode + battery/link/prop
```

Tune via `config/offboard_mission.yaml` (`executive_enable`, thresholds, `science_waypoints`).

### Flight-log replay + V&V

Offline verification maps named requirements to checks against `flight_log_mission_*.csv` (no Gazebo required). Extended logs include raw sector minima, sensor freshness, obstacle-source mode, nominal versus commanded targets, mapped clearance, FAILSAFE/LANDING rows, and executive resources.

| ID | Requirement |
|----|-------------|
| `REQ-STATE-01` | Legal mission state transitions |
| `REQ-WP-01` | Waypoint index never decreases |
| `REQ-GEOCAGE-01` | Caged setpoints stay inside the fence |
| `REQ-GEOFENCE-01` | Airborne breach → FAILSAFE (or recovery) within 1.5 s |
| `REQ-ALT-01` | Altitude keep-in while geofence enabled |
| `REQ-TERM-01` | No return to MOVE after LANDING/FAILSAFE |
| `REQ-EXEC-01` | Executive ABORT followed by terminal state (SHOULD) |
| `REQ-AVOID-SENSOR-01` | Direct avoidance decisions have fresh LiDAR evidence |
| `REQ-CLEARANCE-01` | Vehicle never intersects a mapped obstacle volume |
| `REQ-GPS-ZONE-01` | `in_gps_denied_zone` matches the denied AABB (SHOULD; skip legacy) |
| `REQ-GPS-INJECT-01` | Injected deny never claims healthy `loc_source=GPS` (skip legacy) |
| `REQ-GPS-POLICY-01` | `LOC_FAILSAFE` → FAILSAFE/LANDING within 2 s (skip legacy) |
| `REQ-GPS-ACTUAL-01` | PX4 GNSS fusion drops after disabling GPS aiding |
| `REQ-VIO-FUSION-01` | External-vision position remains fused during GPS loss |

### GPS-aiding-loss estimator demonstration

The `gps-denied` scenario denies GNSS to the EKF inside the visible prism and
exercises PX4 estimator integration using simulated external odometry under GPS-aiding loss. The odometry is derived from Gazebo vehicle pose with modeled noise/drift; it is not camera localization, visual SLAM, or visual-inertial odometry. Legacy module names and parameter names containing `vio` are retained for compatibility.

**What it does**
- Visible cyan prism in `worlds/obstacle_world.sdf` (NED N\[15.5, 31.5\] E\[−8, 8\])
- On entry, `EKF2_GPS_CTRL=0` stops GNSS aiding (Gazebo's GPS plugin ignores `INJECT_FAILURE`); GNSS is restored only after 1.5 s continuously north of the prism so a south-face flicker or EKF snap toward home cannot re-enable it
- `vio_bridge` reads the x500 model pose from Gazebo `pose/info` (ENU→NED) and publishes PX4 external vision at 20 Hz. LiDAR `world_pose` is body-frame and is not used.
- PX4 EKF2 fuses external-vision position (`EKF2_EV_CTRL=3`)
- CSV/HUD evidence records GPS failure state, external-odometry stream health, and GNSS/EV fusion flags
- V&V independently checks GNSS fusion drop and continuous external-vision fusion

Simulator ground truth is used only as a simulated external-odometry input. Guidance
continues to consume PX4's estimated local position, not Gazebo truth directly.

```bash
# Visible recruiter demo
./scripts/run_demo.sh gps-denied
```

```bash
# After a sim flight:
ros2 run px4_offboard vv_replay -- flight_log_mission_YYYYMMDD_HHMMSS.csv

# Or without sourcing install:
PYTHONPATH=src/px4_offboard:$PYTHONPATH \
  python3 -m px4_offboard.vv_replay flight_log_mission_....csv
```

Exit code `0` = all MUST requirements passed; `1` = fail (interview-friendly evidence trail).

---

## Installation

### 1 — PX4 + Gazebo Harmonic

```bash
git clone https://github.com/PX4/PX4-Autopilot.git --recursive ~/PX4-Autopilot
cd ~/PX4-Autopilot
bash Tools/setup/ubuntu.sh

# Optional: copy world into PX4 tree (launch also sets GZ_SIM_RESOURCE_PATH)
cp worlds/obstacle_world.sdf ~/PX4-Autopilot/Tools/simulation/gz/worlds/
```

### 2 — Micro XRCE-DDS Agent

```bash
git clone https://github.com/eProsima/Micro-XRCE-DDS-Agent.git
cd Micro-XRCE-DDS-Agent && mkdir build && cd build
cmake .. && make -j$(nproc)
sudo make install
```

### 3 — ROS 2 workspace

`px4_msgs` and `px4_ros_com` are PX4's own message/bridge packages and aren't
vendored in this repo — clone them into `src/` before building, matching
whatever PX4 firmware version you're running (v1.15+ here):

```bash
sudo apt install ros-humble-desktop python3-colcon-common-extensions

cd ~/Desktop/px4-autonomous-mission
git clone --branch release/1.16 https://github.com/PX4/px4_msgs.git src/px4_msgs
git clone https://github.com/PX4/px4_ros_com.git src/px4_ros_com

source /opt/ros/humble/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### 4 — MAVROS2 (optional)

```bash
sudo apt install ros-humble-mavros ros-humble-mavros-extras
wget https://raw.githubusercontent.com/mavlink/mavros/master/mavros/scripts/install_geographiclib_datasets.sh
sudo bash install_geographiclib_datasets.sh
```

### 5 — Python dependencies (MAVSDK scripts)

```bash
pip install -r requirements.txt
# Install mavsdk_server from: https://github.com/mavlink/MAVSDK/releases
```

### 6 — QGroundControl

Download from [qgroundcontrol.com](https://qgroundcontrol.com/). Auto-connects via UDP 14550.

---

## Running

### One-shot full autonomy (recommended)

```bash
./scripts/run_full_stack.sh              # waypoints (reactive)
./scripts/run_full_stack.sh course       # pre-planned clearance
./scripts/run_full_stack.sh waypoints headless
```

Or:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch px4_offboard full_stack.launch.py
```

### Manual three-terminal flow

```bash
# Terminal 1 — PX4 SITL + Gazebo Harmonic
cd ~/PX4-Autopilot && rm -f build/px4_sitl_default/dataman
GZ_SIM_RESOURCE_PATH=~/Desktop/px4-autonomous-mission/worlds \
PX4_GZ_WORLD=obstacle_world make px4_sitl gz_x500

# Terminal 2 — Micro XRCE-DDS agent
MicroXRCEAgent udp4 -p 8888

# Terminal 3 — autonomy node
source /opt/ros/humble/setup.bash
source ~/Desktop/px4-autonomous-mission/install/setup.bash
ros2 run px4_offboard offboard_mission --ros-args \
  --params-file ~/Desktop/px4-autonomous-mission/config/offboard_mission.yaml
```

### MAVSDK missions

```bash
# Start MAVSDK server (install from MAVSDK releases — not bundled)
mavsdk_server udpin://0.0.0.0:14540

python3 examples/mavsdk/mission.py
python3 examples/mavsdk/obstacle_avoidance.py
python3 examples/mavsdk/offboard_avoidance.py
python3 examples/mavsdk/fly.py
```

### Simulation only (PX4 + Gazebo + MAVROS2)

```bash
ros2 launch launch/simulation.launch.py
ros2 launch launch/simulation.launch.py headless:=true
```

---

## Monitor

```bash
listener vehicle_status
ros2 topic echo /fmu/out/vehicle_local_position
ros2 topic echo /px4_offboard/obstacle_dir
```

---

## Port Reference

| Port | Protocol | Purpose |
|------|----------|---------|
| 8888 | UDP | Micro XRCE-DDS agent |
| 14540 | UDP | MAVLink offboard (MAVSDK / MAVROS) |
| 14550 | UDP | GCS — QGroundControl |
| 50051 | TCP | MAVSDK gRPC server |

---

## Telemetry & Visualization

MAVSDK scripts and `offboard_mission` write timestamped CSV logs (`flight_log_*.csv` / `flight_log_mission_*.csv`).

```bash
python3 examples/mavsdk/plot_flight.py   # → flight_plot.png in the repository root (auto-detects GPS vs NED schema)
```

Mission logs include state, NED position, setpoint, obstacle flag, and waypoint index.

---

## Hardware integration is unvalidated

These are connection starting points, not a deployment procedure. No hardware or HIL evidence is included. Airframe integration, real sensors and odometry, timing, and flight validation remain separate work.

1. Point PX4 XRCE agent at the vehicle Ethernet/Serial bridge (or use MAVROS `fcu_url`).
2. Publish real sectors on `/px4_offboard/obstacle_dir` (or replace `_detect_obstacle()`).
3. Tune `config/offboard_mission.yaml` altitudes and timeouts for the airframe.

```yaml
# config/mavros_params.yaml (if using MAVROS)
fcu_url: "serial:///dev/ttyTHS1:921600"   # UART (Jetson / RPi)
fcu_url: "serial:///dev/ttyUSB0:57600"    # USB serial
```

---

## Notes

- Run `rm -f ~/PX4-Autopilot/build/px4_sitl_default/dataman` before each SITL restart (full_stack launch does this)
- Simulated battery drains — full sim restart required between flights
- World SDF contains no plugin declarations — sensor plugins come from PX4's `server.config`
- Do not rename sensor names in `x500_base/model.sdf` — they match `GZBridge.cpp` topic paths
- On multi-GPU laptops, `full_stack.launch.py` forces gz-sim's EGL rendering onto the NVIDIA vendor ICD (when present) so headless device enumeration doesn't land on an unsupported integrated GPU, which silently breaks camera/LiDAR rendering with no fatal error — only Mesa/EGL warnings in the log
- `use_camera:=true` is wired and its topic is confirmed live against a real SITL run, but an actual rendered frame hasn't been visually confirmed end-to-end yet — check `/px4_offboard/camera/image_raw` with `rqt_image_view` if you rely on it

---

## Author

Abel — UAV autonomy stack development
GitHub: github.com/abelxmendoza
