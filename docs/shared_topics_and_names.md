# Autonomous Drone — Shared Topics, Frames & Naming Contract

**Contract version:** 1.0 (shared naming baseline)  
**Target stack:** ROS 2 Jazzy · Gazebo simulation first · Raspberry Pi 5 / Jetson Orin Nano deployment  
**Developers:** Parth and Aditya  
**Status:** Baseline naming contract for both developers. New modules should use these names; changes must be agreed by Parth and Aditya.  
**Out of scope for this version:** GCS transport, video streaming protocols, radios, data transmission, and dashboard integration.

> **Purpose:** This document defines the shared interfaces and naming conventions for project implementation. Names, types, and conventions are specified independently of development status.

## 1. Rules for names and data

- ROS topic names are lowercase `snake_case`, absolute (`/example/topic`); do not prefix with developer names.
- Frame IDs have **no leading slash**: `map`, `odom`, `base_link`, `laser_frame`, `camera_link`, `camera_optical_frame`.
- Units are SI: metres (m), seconds (s), metres/second (m/s), radians (rad). Message `header.stamp` uses ROS time; in Gazebo all participating nodes use `use_sim_time: true`.
- World-frame ROS data uses ENU; body-frame ROS data uses FLU. A dedicated MAVLink adapter converts to/from autopilot NED/FRD as appropriate.
- Timestamp, `header.frame_id`, covariance, and unit semantics are part of the contract, not optional decoration.
- One authoritative publisher per vehicle-motion command, odometry link, and mutable mission state; TF parent-child edges must have exactly one authority.
- Hardware nodes and Gazebo nodes must export the **same ROS interfaces**. Hardware ports and model paths must not appear in shared algorithm code.
- Any new custom message/action lives under `drone_interfaces`; changing its schema requires rebuilding dependent packages.

## 2. Frozen topic registry

### 2.1 Sensors and localization

| Topic | ROS 2 type | Primary publisher | Consumers / notes |
|---|---|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` | LiDAR driver **or** Gazebo LiDAR bridge (Aditya) | SLAM/avoidance; frame `laser_frame`; only one source active |
| `/camera/image_raw` | `sensor_msgs/msg/Image` | Camera driver **or** Gazebo camera bridge (Parth) | YOLO; camera optical frame in header |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Camera driver **or** Gazebo bridge (Parth) | Calibration/projection; synchronized with image |
| `/map` | `nav_msgs/msg/OccupancyGrid` | SLAM (Aditya) | Planning/coverage/survivor tagging; frame `map` |
| `/map_metadata` | `nav_msgs/msg/MapMetaData` | SLAM (Aditya) | Optional map metadata companion |
| `/odom` | `nav_msgs/msg/Odometry` | Single selected odometry estimator (Aditya) | SLAM, control, diagnostics; pose `odom`, child `base_link` |
| `/localization/pose` | `geometry_msgs/msg/PoseWithCovarianceStamped` | Localization system (Aditya) | Pose in `map`; no second competing map-frame pose authority |
| `/tf` | `tf2_msgs/msg/TFMessage` | TF authorities | Standard ROS TF stream; edge ownership in §3 |
| `/tf_static` | `tf2_msgs/msg/TFMessage` | Static TF / robot description | Sensor mounting transforms |
| `/clock` | `rosgraph_msgs/msg/Clock` | Gazebo bridge **simulation only** | For `use_sim_time: true` |

### 2.2 Perception

| Topic | ROS 2 type | Primary publisher | Consumers / notes |
|---|---|---|---|
| `/perception/detections` | `vision_msgs/msg/Detection2DArray` | Object detector (Parth) | Image-space detections with valid header/timestamps; pin `vision_msgs` API version |
| `/perception/survivors` | `drone_interfaces/msg/SurvivorArray` | Survivor localizer/tracker (Parth) | Confirmed unique survivor IDs and estimated map positions |
| `/perception/debug_image` | `sensor_msgs/msg/Image` | Perception pipeline (Parth) | **Optional diagnostic only**; not an input dependency |

### 2.3 Navigation and mission

| Topic | ROS 2 type | Primary publisher | Consumers / notes |
|---|---|---|---|
| `/navigation/goal` | `geometry_msgs/msg/PoseStamped` | Mission manager (Parth) | Desired pose in `map`; **high-level prototype interface**, see action below |
| `/navigation/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Navigation controller (Parth) | Setpoint intent: `header.frame_id = base_link` for body-relative FLU linear/angular commands; **not directly** a Pixhawk command |
| `/navigation/status` | `drone_interfaces/msg/NavigationStatus` | Navigation controller (Parth) | Navigation status and last accepted goal |
| `/mission/state` | `drone_interfaces/msg/MissionState` | Mission manager (Parth) | Mission phase, status, active goal |
| `/drone/state` | `drone_interfaces/msg/DroneState` | MAVLink bridge (Parth) | Telemetry snapshot including mode, armed and health flags |
| `/drone/attitude` | `geometry_msgs/msg/Vector3Stamped` | MAVLink bridge (Parth) | Roll x, pitch y, yaw z in **radians**; interim compatibility only; prefer quaternion in `DroneState` |
| `/drone/flight_mode` | `std_msgs/msg/String` | MAVLink bridge (Parth) | Compatibility/diagnostic; canonical mode also in `/drone/state` |

**Interface boundary:** Camera consumers use `/camera/image_raw`. Flight attitude publishers use the stamped type specified above. GPS data, if available, is diagnostic only and is not a navigation dependency.

## 3. Frozen TF tree and authorities

```text
map
└── odom                         [map -> odom: SLAM/localization — Aditya]
    └── base_link                [odom -> base_link: odometry estimator — Aditya]
        ├── laser_frame          [base_link -> laser_frame: description/static TF]
        └── camera_link          [base_link -> camera_link: description/static TF]
            └── camera_optical_frame [camera_link -> camera_optical_frame: description/static TF]
```

- `map`: global 2D maze reference, ENU; occupancy-grid origin/grid resolution follow ROS `OccupancyGrid` semantics.
- `odom`: locally continuous world frame; may drift, must not jump abruptly.
- `base_link`: drone reference frame, x forward, y left, z up (FLU).
- `laser_frame`: LiDAR origin/orientation, fixed relative to `base_link`.
- `camera_link`: mechanical mounting frame; `camera_optical_frame`: x right, y down, z forward (ROS optical convention).
- **One TF publisher for each edge.** Never publish `map -> base_link` independently while also using `map -> odom -> base_link`.
- Gazebo ground truth may be on `/simulation/ground_truth/odom` for tests, but should **never secretly substitute** for estimator output in autonomy acceptance tests.

## 4. Custom interface definitions (exact proposed fields)

Place `.msg` and `.action` files in the `drone_interfaces` ROS 2 package. These are **specified interfaces**; create and compile the matching `.msg` and `.action` files before using them.

### `msg/Survivor.msg`

```text
std_msgs/Header header              # stamp of estimated position; frame_id = map
string survivor_id                 # stable unique tracker ID
geometry_msgs/Point position      # estimated survivor location in map frame, metres
float32 confidence                # [0.0, 1.0]
int32 grid_row                    # zero-based from chosen maze-grid origin
int32 grid_col                    # zero-based from chosen maze-grid origin
bool confirmed                    # true after defined persistence/validation criteria
```

### `msg/SurvivorArray.msg`

```text
std_msgs/Header header              # frame_id = map
Survivor[] survivors
```

### `msg/MissionState.msg`

```text
std_msgs/Header header
string phase                      # IDLE, TAKEOFF, EXPLORE, RETURN, LAND, COMPLETE, ABORT
string status_text                # human-readable summary
bool mission_active
string active_goal_id
```

### `msg/NavigationStatus.msg`

```text
std_msgs/Header header
string goal_id
string state                      # IDLE, PLANNING, MOVING, REACHED, BLOCKED, FAILED, CANCELED
float32 distance_remaining_m
```

### `msg/DroneState.msg`

```text
std_msgs/Header header              # frame_id = base_link for orientation
string flight_mode
bool armed
bool connected
geometry_msgs/Quaternion orientation  # orientation convention documented by adapter
float32 battery_remaining_pct         # 0..100; NaN when unavailable
```

### Planned high-level navigation action

For long-running motion and cancellation, use **`action/NavigateToPose.action`** in place of relying on `/navigation/goal` alone when navigation is implemented:

```text
geometry_msgs/PoseStamped target_pose
string goal_id
---
bool success
string message
---
float32 distance_remaining_m
string state
```

**Action name:** `/navigation/navigate_to_pose`. Goal topic `/navigation/goal` is an early mock/test input and must not compete with live action goals. `action/NavigateToPose` is project-defined, **not** the Nav2 standard action.

**Grid-cell convention:** zero-based row/column from a single map-aligned maze grid specified in configuration (`grid_origin_x_m`, `grid_origin_y_m`, `grid_cell_size_m`). This is *distinct* from the finer occupancy-grid pixel indexing; never assume they are identical.

## 5. QoS baseline

| Data | Reliability | Durability | History |
|---|---|---|---|
| `/scan`, `/camera/image_raw`, `/camera/camera_info` | Best Effort | Volatile | Keep Last 5 (sensor-data profile) |
| `/map`, `/map_metadata` | Reliable | Transient Local **if publisher supports it** | Keep Last 1 |
| `/odom`, `/localization/pose`, `/perception/detections` | Reliable | Volatile | Keep Last 10 |
| `/mission/state`, `/navigation/status`, `/drone/state`, `/perception/survivors` | Reliable | Volatile | Keep Last 10 |
| `/navigation/cmd_vel`, `/navigation/goal` | Reliable | Volatile | Keep Last 1 |
| `/tf`, `/tf_static`, `/clock` | Use ROS TF / clock default conventions | As required by standard publishers | Standard |

QoS must be checked **against actual publisher/subscriber implementations**, especially for SLAM Toolbox and Gazebo bridges. A subscriber asking for Reliable data cannot receive from a Best Effort publisher. Document the tested effective QoS in integration results.

## 6. Node and executable names

Nodes may be implemented in multiple files, but exposed runtime names should be stable.

| ROS node name | Responsibility | Owner |
|---|---|---|
| `lidar_driver` | Physical LiDAR `/scan` | Aditya |
| `slam_toolbox` | 2D SLAM `/map` and `map -> odom` | Aditya |
| `odometry_estimator` | `/odom` and `odom -> base_link` | Aditya |
| `localization_node` | `/localization/pose` | Aditya |
| `camera_driver` | Raw camera and camera info | Parth |
| `object_detector` | YOLO detection | Parth |
| `survivor_localizer` | 2D detection to 3D/map survivor tagging | Parth |
| `navigation_controller` | Waypoint movement commands | Parth |
| `mission_manager` | Mission-level state and goals | Parth |
| `mavlink_bridge` | Sole physical UART/MAVLink owner | Parth |

Node names are the shared runtime naming convention. Internal source filenames need not match node names. No two nodes should open the same MAVLink serial port.

## 7. Package and configuration names (no filesystem absolute paths)

### Repository and ROS 2 workspace layout

**Repository name:** `nidar-drone` (can be renamed later). **Workspace root:** the repository root itself; do **not** nest another `autonomous_drone_ws/` directory inside it.

```text
nidar-drone/                         # Git repository root AND colcon workspace
├── .gitignore
├── README.md
├── src/
│   ├── drone_interfaces/           # Shared .msg, .srv, .action definitions
│   │   ├── msg/
│   │   ├── srv/
│   │   └── action/
│   ├── drone_description/
│   │   ├── urdf/
│   │   └── meshes/
│   ├── drone_simulation/
│   │   ├── worlds/
│   │   ├── models/
│   │   └── launch/
│   ├── drone_sensors/
│   ├── drone_localization/
│   ├── drone_perception/
│   ├── drone_navigation/
│   ├── drone_mavlink/
│   ├── drone_mission/
│   └── drone_bringup/
│       ├── config/
│       │   ├── common.yaml
│       │   ├── simulation.yaml
│       │   ├── rpi5.yaml
│       │   └── jetson_orin.yaml
│       └── launch/
│           ├── simulation.launch.py
│           ├── rpi5.launch.py
│           └── jetson.launch.py
├── docs/
│   └── AUTONOMOUS_DRONE_SHARED_TOPICS_AND_NAMES.md
├── scripts/
└── tests/
```

Each directory inside `src/` representing a ROS 2 package must contain its own `package.xml` and appropriate build files. `colcon build --symlink-install` is run from the `nidar-drone/` root, after sourcing ROS 2.

`build/`, `install/`, and `log/` are generated locally by `colcon`; they are **not committed**. Virtual environments, downloaded model weights, ROS bags, and device-specific secrets should also be excluded using `.gitignore`.

The GitHub repository name and local checkout directory name are **not ROS 2 API names**. Renaming either does not require renaming packages, topics, or frames. Use package discovery rather than hardcoded paths such as `/home/parth/nidar-drone/...`.

### Package and resource names

Canonical ROS package names:

```text
drone_interfaces
drone_description
drone_simulation
drone_sensors
drone_localization
drone_perception
drone_navigation
drone_mavlink
drone_mission
drone_bringup
```

Canonical configuration files in `drone_bringup/config/`:

```text
common.yaml
simulation.yaml
rpi5.yaml
jetson_orin.yaml
```

Canonical entry launches in `drone_bringup/launch/`:

```text
simulation.launch.py
rpi5.launch.py
jetson.launch.py
```

Canonical Gazebo test worlds in `drone_simulation/worlds/`:

```text
basic_room.sdf
maze.sdf
mission_world.sdf
```

Canonical robot description entry: `drone_description/urdf/drone.urdf.xacro`.

**Path rule:** Always resolve resources via ROS package share directory (e.g., `ament_index_python.packages.get_package_share_directory`) or launch substitutions. Device paths (`/dev/ttyAMA0` etc.), model weights, and hardware-dependent sensor calibration belong in *platform configuration*, not in algorithms.

## 8. Minimum configurable parameters (names and meanings)

| Key | Meaning |
|---|---|
| `use_sim_time` | `true` in Gazebo; `false` on physical hardware |
| `base_frame_id` | `base_link` |
| `odom_frame_id` | `odom` |
| `map_frame_id` | `map` |
| `laser_frame_id` | `laser_frame` |
| `camera_frame_id` | `camera_link` |
| `scan_topic` | `/scan` |
| `image_topic` | `/camera/image_raw` |
| `camera_info_topic` | `/camera/camera_info` |
| `map_topic` | `/map` |
| `odom_topic` | `/odom` |
| `grid_origin_x_m`, `grid_origin_y_m` | Origin of competition tagging grid in map coordinates |
| `grid_cell_size_m` | Size of one reporting cell; configure after grid definition is settled |
| `mavlink_device` | Hardware-dependent serial device; **not** a frozen absolute port |
| `mavlink_baud` | Serial speed, defined in platform-specific configuration |
| `camera_device` | Hardware-dependent camera device/index |
| `model_path` | Package-relative model location |

**No shared runtime variable should be implemented by importing a constant from another developer's node file.** Publish/subscribe or configure through supported parameters instead. ROS parameter YAML files must use the ROS 2 `ros__parameters` structure; this registry table is the naming standard, not a ready-to-load parameter file.

## 9. Ownership and test checkpoints

| Scope | Owner | Interface acceptance test |
|---|---|---|
| LiDAR and mapping | Aditya | `/scan` produces consistent frames; `/map` updates when simulated vehicle moves |
| TF and odometry | Aditya | `map -> odom -> base_link` is connected; timestamps valid; no duplicate edge authority |
| Camera and detection | Parth | Camera publishes image + info; detector publishes timestamped detection array |
| Survivor tracking | Parth | Fixed test detections yield stable map coordinates and grid indices |
| Mission and navigation | Parth | Goals cause navigation status, bounded commands and clear cancellation behavior |
| MAVLink integration | Parth | SITL command path validated; serial access exclusive; safety controls remain upstream |
| Shared Gazebo integration | Both | Same topic/TF contract in all simulation worlds |
| Hardware acceptance | Both | Switching drivers changes only launch/config, not algorithm topic contracts |

## 10. Deferred / not frozen

The following must **not** be mistaken for decisions already made:

- GCS link hardware, communication protocol, video encoding, streaming, map uplink, monitoring interface.
- Final LiDAR model, exact camera, physical mounts, and intrinsic/extrinsic calibration values.
- Final autopilot control mode/setpoint message mapping, navigation tuning, and EKF external-navigation setup; validate in ArduPilot SITL.
- Exact survivor confirmation thresholds, grid origin/cell size, and mission success thresholds.
- Specific QoS and SLAM configuration overrides needed by whichever concrete simulator, driver, or package versions are selected.

These remain configurable implementation decisions; **they do not change the frozen ROS naming baseline without a coordinated version update**.

---

**Baseline:** v1.0 · Responsibilities: **Parth / Aditya / Both** · GCS communication: not specified
