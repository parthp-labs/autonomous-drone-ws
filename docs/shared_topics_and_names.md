# Autonomous Drone — Shared Topics, Frames & Naming Contract

**Contract version:** 1.1 (shared interface and TF baseline)  
**Supersedes:** Version 1.0  
**Target stack:** ROS 2 Jazzy · Gazebo simulation first · Raspberry Pi 5 / Jetson Orin Nano deployment  
**Developers:** Parth and Aditya  
**Status:** Shared baseline for both developers. New modules should use these names; changes must be agreed by Parth and Aditya and recorded in a contract revision.  
**Out of scope for this version:** GCS transport, video streaming protocols, radios, data transmission, and dashboard integration.

> **Purpose:** This document defines the shared ROS interfaces, coordinate frames, ownership rules, and naming conventions for project implementation. Names and interface semantics are specified independently of development status. A listed interface is a contract, not evidence that its implementation is already complete.

## Change log

### Version 1.1

- Made `base_link` the root of the physical drone URDF; removed `base_footprint` from the agreed drone TF tree.
- Added `lidar_link` as the physical LiDAR housing/mount frame and `laser_frame` as the LiDAR measurement frame beneath it.
- Added `payload_link` as the physical camera mounting bracket between `base_link` and `camera_link`.
- Retained `camera_optical_frame` beneath `camera_link` using the ROS optical-frame convention.
- Expanded the TF tree to show the actual CAD-derived component hierarchy and clarified TF publisher responsibilities.
- Clarified that the simulated spawn pose/height is a world/model placement setting, not a permanent `base_footprint` transform.
- Preserved the v1.0 topic names, message definitions, QoS baseline, node ownership, package names, and deferred decisions unless explicitly clarified below.

## 1. Rules for names and data

- ROS topic names are lowercase `snake_case`, absolute (for example, `/example/topic`); do not prefix with developer names.
- Frame IDs have **no leading slash**. The canonical navigation and sensor frames are `map`, `odom`, `base_link`, `lidar_link`, `laser_frame`, `payload_link`, `camera_link`, and `camera_optical_frame`. The robot description also contains physical component frames such as `battery_link`, `landing_gear_link`, `motor_1_motor_link`, `motor_1_propeller_link`, and the corresponding motor 2–4 links.
- Units are SI: metres (m), seconds (s), metres/second (m/s), and radians (rad). Message `header.stamp` uses ROS time; in Gazebo all participating nodes use `use_sim_time: true`.
- World-frame ROS data uses ENU; the drone body frame uses FLU: +X forward, +Y left, +Z up. A dedicated MAVLink adapter converts to/from autopilot NED/FRD as appropriate.
- Camera optical frames follow the ROS optical convention: +X right, +Y down, +Z forward.
- Timestamp, `header.frame_id`, covariance, and unit semantics are part of the contract, not optional decoration.
- One authoritative publisher per vehicle-motion command, odometry link, mutable mission state, and TF parent-child edge.
- The physical drone description is rooted at `base_link`. `map` and `odom` are runtime frames supplied by localization/odometry; they are not links in the physical URDF.
- Fixed physical mounting relationships belong in the robot description and are published by `robot_state_publisher`. Runtime localization/odometry owns the dynamic `map -> odom` and `odom -> base_link` edges as defined in §3.
- Hardware nodes and Gazebo nodes must export the **same ROS interfaces**. Hardware ports and model paths must not appear in shared algorithm code.
- Any new custom message/action lives under `drone_interfaces`; changing its schema requires rebuilding dependent packages.

## 2. Frozen topic registry

### 2.1 Sensors and localization

| Topic                 | ROS 2 type                                    | Primary publisher                                                     | Consumers / notes                                                                                                                                                                              |
| --------------------- | --------------------------------------------- | --------------------------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `/scan`               | `sensor_msgs/msg/LaserScan`                   | Physical LiDAR driver **or** Gazebo LiDAR bridge (Aditya)             | SLAM/avoidance; `header.frame_id = laser_frame`; only one source active                                                                                                                        |
| `/camera/image_raw`   | `sensor_msgs/msg/Image`                       | Camera driver **or** Gazebo camera bridge (Parth)                     | YOLO; `header.frame_id = camera_optical_frame`                                                                                                                                                 |
| `/camera/camera_info` | `sensor_msgs/msg/CameraInfo`                  | Camera driver **or** Gazebo camera bridge (Parth)                     | Calibration/projection; synchronized with image and using the optical frame convention                                                                                                         |
| `/map`                | `nav_msgs/msg/OccupancyGrid`                  | SLAM (Aditya)                                                         | Planning/coverage/survivor tagging; frame `map`                                                                                                                                                |
| `/map_metadata`       | `nav_msgs/msg/MapMetaData`                    | SLAM (Aditya)                                                         | Optional map metadata companion                                                                                                                                                                |
| `/odom`               | `nav_msgs/msg/Odometry`                       | Single selected odometry estimator (Aditya)                           | Pose expressed in `odom`; `header.frame_id = odom`, `child_frame_id = base_link`; consistent with `odom -> base_link` TF                                                                       |
| `/localization/pose`  | `geometry_msgs/msg/PoseWithCovarianceStamped` | Localization system (Aditya)                                          | Pose in `map`; `header.frame_id = map`; no second competing map-frame pose authority                                                                                                           |
| `/tf`                 | `tf2_msgs/msg/TFMessage`                      | Dynamic TF authorities and `robot_state_publisher` for movable joints | Standard ROS TF stream; edge ownership in §3                                                                                                                                                   |
| `/tf_static`          | `tf2_msgs/msg/TFMessage`                      | `robot_state_publisher` / static TF authorities                       | Fixed robot-description and sensor-mounting transforms                                                                                                                                         |
| `/joint_states`       | `sensor_msgs/msg/JointState`                  | One selected joint-state source                                       | Supplies positions for movable URDF joints (including propeller joints when they are represented/animated); GUI publisher is for development visualization only, not the flight-control source |
| `/clock`              | `rosgraph_msgs/msg/Clock`                     | Gazebo bridge **simulation only**                                     | For `use_sim_time: true`                                                                                                                                                                       |

### 2.2 Perception

| Topic                     | ROS 2 type                           | Primary publisher                  | Consumers / notes                                                                                                            |
| ------------------------- | ------------------------------------ | ---------------------------------- | ---------------------------------------------------------------------------------------------------------------------------- |
| `/perception/detections`  | `vision_msgs/msg/Detection2DArray`   | Object detector (Parth)            | Image-space detections with valid header/timestamps; pin `vision_msgs` API version; source image uses `camera_optical_frame` |
| `/perception/survivors`   | `drone_interfaces/msg/SurvivorArray` | Survivor localizer/tracker (Parth) | Confirmed unique survivor IDs and estimated map positions                                                                    |
| `/perception/debug_image` | `sensor_msgs/msg/Image`              | Perception pipeline (Parth)        | **Optional diagnostic only**; not an input dependency                                                                        |

### 2.3 Navigation and mission

| Topic                 | ROS 2 type                              | Primary publisher             | Consumers / notes                                                                                                                |
| --------------------- | --------------------------------------- | ----------------------------- | -------------------------------------------------------------------------------------------------------------------------------- |
| `/navigation/goal`    | `geometry_msgs/msg/PoseStamped`         | Mission manager (Parth)       | Desired pose in `map`; **high-level prototype interface**, see action below                                                      |
| `/navigation/cmd_vel` | `geometry_msgs/msg/TwistStamped`        | Navigation controller (Parth) | Setpoint intent: `header.frame_id = base_link` for body-relative FLU linear/angular commands; **not directly** a Pixhawk command |
| `/navigation/status`  | `drone_interfaces/msg/NavigationStatus` | Navigation controller (Parth) | Navigation status and last accepted goal                                                                                         |
| `/mission/state`      | `drone_interfaces/msg/MissionState`     | Mission manager (Parth)       | Mission phase, status, active goal                                                                                               |
| `/drone/state`        | `drone_interfaces/msg/DroneState`       | MAVLink bridge (Parth)        | Telemetry snapshot including mode, armed and health flags                                                                        |
| `/drone/attitude`     | `geometry_msgs/msg/Vector3Stamped`      | MAVLink bridge (Parth)        | Roll x, pitch y, yaw z in **radians**; interim compatibility only; prefer quaternion in `DroneState`                             |
| `/drone/flight_mode`  | `std_msgs/msg/String`                   | MAVLink bridge (Parth)        | Compatibility/diagnostic; canonical mode also in `/drone/state`                                                                  |

**Interface boundary:** Camera consumers use `/camera/image_raw`; image and camera-info headers use `camera_optical_frame`. Flight attitude publishers use the stamped type specified above. GPS data, if available, is diagnostic only and is not a navigation dependency.

## 3. Frozen TF tree and authorities

The runtime navigation chain and the physical robot-description subtree are:

```text
map
└── odom                                      [map -> odom: SLAM/localization — Aditya]
    └── base_link                             [odom -> base_link: odometry estimator — Aditya]
        ├── battery_link                      [fixed joint in drone URDF]
        ├── landing_gear_link                 [fixed joint in drone URDF]
        ├── lidar_link                        [fixed lidar_joint in drone URDF]
        │   └── laser_frame                   [fixed laser_frame_joint; measurement frame]
        ├── payload_link                      [fixed payload_joint in drone URDF]
        │   └── camera_link                   [fixed camera_joint in drone URDF]
        │       └── camera_optical_frame       [fixed camera_optical_joint in drone URDF]
        ├── motor_1_motor_link
        │   └── motor_1_propeller_link         [movable propeller joint]
        ├── motor_2_motor_link
        │   └── motor_2_propeller_link         [movable propeller joint]
        ├── motor_3_motor_link
        │   └── motor_3_propeller_link         [movable propeller joint]
        └── motor_4_motor_link
            └── motor_4_propeller_link         [movable propeller joint]
```

The motor, battery, landing-gear, and payload links are physical component links from the CAD-derived robot description. The listed fixed/movable joint behavior must remain consistent with the actual URDF/Xacro. Any additional physical links added to the robot description must be documented and must have exactly one parent.

### 3.1 Frame meanings and coordinate conventions

- `map`: global 2D maze reference, ENU; occupancy-grid origin/grid resolution follow ROS `OccupancyGrid` semantics.
- `odom`: locally continuous world frame; may drift, must not jump abruptly.
- `base_link`: drone body reference frame and root link of the physical URDF; x forward, y left, z up (FLU).
- `lidar_link`: physical LiDAR housing/mount frame, fixed relative to `base_link` through the CAD-derived `lidar_joint`.
- `laser_frame`: LiDAR measurement origin and orientation used by `/scan`. It is fixed relative to `lidar_link`. In the current CAD description its transform is identity (`xyz = 0 0 0`, `rpy = 0 0 0`); this is an initial CAD-derived assumption and must be checked against the actual sensor measurement origin/orientation and driver convention before hardware acceptance.
- `payload_link`: physical forward camera/sensor mounting bracket, fixed relative to `base_link` through `payload_joint`.
- `camera_link`: mechanical camera frame, fixed relative to `payload_link` through `camera_joint`.
- `camera_optical_frame`: camera measurement frame; x right, y down, z forward (ROS optical convention). It is fixed relative to `camera_link` through `camera_optical_joint`.
- `battery_link`, `landing_gear_link`, and `motor_*` links: physical component frames from the robot description. They are not substitutes for `base_link` or sensor measurement frames.

### 3.2 CAD-derived sensor mounting transforms

These values describe the current drone Xacro and must be kept consistent with it. They are not a substitute for physical calibration.

| Parent -> child                       |        Translation (m) | Rotation (RPY, rad) | Notes                                                                              |
| ------------------------------------- | ---------------------: | ------------------: | ---------------------------------------------------------------------------------- |
| `base_link -> lidar_link`             |  `(-0.040, 0, 0.1515)` |         `(0, 0, 0)` | CAD-derived LiDAR housing/turret reference                                         |
| `lidar_link -> laser_frame`           |            `(0, 0, 0)` |         `(0, 0, 0)` | Current assumed measurement frame; verify actual sensor origin and scan convention |
| `base_link -> payload_link`           | `(0.105, 0, -0.01975)` |         `(0, 0, 0)` | CAD-derived mounting bracket                                                       |
| `payload_link -> camera_link`         |      `(0, 0, 0.00975)` |         `(0, 0, 0)` | CAD-derived camera housing reference                                               |
| `camera_link -> camera_optical_frame` |       `(0.0205, 0, 0)` | `(-pi/2, 0, -pi/2)` | Lens-face origin and FLU-to-optical orientation                                    |

The resulting camera optical-frame origin relative to `base_link` is `(0.1255, 0, -0.010)` m with the orientation defined by the composition of the two fixed transforms. The optical rotation must not be changed merely to make the visual mesh look aligned; validate it using TF axes and a known forward-facing camera test.

### 3.3 Transform authority rules

- `map -> odom`: exactly one SLAM/localization authority (Aditya). If the selected SLAM package already publishes this edge, do not publish a competing copy from another localization node.
- `odom -> base_link`: exactly one odometry estimator authority (Aditya). The `/odom` message and this transform must describe the same estimate and timestamps.
- All fixed physical robot links and fixed sensor-mounting edges in the URDF: `robot_state_publisher`, using the shared `drone_description` robot description. Do not separately publish these same edges with `static_transform_publisher`.
- Movable URDF joint edges, including propeller joints: `robot_state_publisher` from `/joint_states`; one selected joint-state source per running robot. `joint_state_publisher_gui` is a visualization/development tool only. It must not compete with Gazebo joint-state output or be treated as the physical flight-control feedback source.
- Never publish `map -> base_link` independently while also using `map -> odom -> base_link`.
- Never publish a second parent for any link. TF must remain a connected, acyclic tree with one authority per edge.
- `map` and `odom` are runtime frames; they are not fixed links in the physical URDF. The physical URDF root is `base_link`.
- Gazebo ground truth may be published on `/simulation/ground_truth/odom` for tests, but must **never secretly substitute** for estimator output in autonomy acceptance tests.
- A simulated model's world spawn pose/height belongs to the Gazebo world, spawn configuration, or simulator model placement. It must not be represented by reintroducing a permanent `base_footprint -> base_link` edge. Confirm ground clearance against the collision geometry before selecting the spawn height.

## 4. Custom interface definitions (exact proposed fields)

Place `.msg` and `.action` files in the `drone_interfaces` ROS 2 package. These are **specified interfaces**; create and compile the matching `.msg` and `.action` files before using them.

### `msg/Survivor.msg`

```text
std_msgs/Header header              # stamp of estimated position; frame_id = map
string survivor_id                  # stable unique tracker ID
geometry_msgs/Point position        # estimated survivor location in map frame, metres
float32 confidence                  # [0.0, 1.0]
int32 grid_row                      # zero-based from chosen maze-grid origin
int32 grid_col                      # zero-based from chosen maze-grid origin
bool confirmed                      # true after defined persistence/validation criteria
```

### `msg/SurvivorArray.msg`

```text
std_msgs/Header header              # frame_id = map
Survivor[] survivors
```

### `msg/MissionState.msg`

```text
std_msgs/Header header
string phase                        # IDLE, TAKEOFF, EXPLORE, RETURN, LAND, COMPLETE, ABORT
string status_text                  # human-readable summary
bool mission_active
string active_goal_id
```

### `msg/NavigationStatus.msg`

```text
std_msgs/Header header
string goal_id
string state                        # IDLE, PLANNING, MOVING, REACHED, BLOCKED, FAILED, CANCELED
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

**Grid-cell convention:** zero-based row/column from a single map-aligned maze grid specified in configuration (`grid_origin_x_m`, `grid_origin_y_m`, `grid_cell_size_m`). This is _distinct_ from the finer occupancy-grid pixel indexing; never assume they are identical.

## 5. QoS baseline

| Data                                                                            | Reliability                                                        | Durability                                        | History                           |
| ------------------------------------------------------------------------------- | ------------------------------------------------------------------ | ------------------------------------------------- | --------------------------------- |
| `/scan`, `/camera/image_raw`, `/camera/camera_info`                             | Best Effort                                                        | Volatile                                          | Keep Last 5 (sensor-data profile) |
| `/map`, `/map_metadata`                                                         | Reliable                                                           | Transient Local **if publisher supports it**      | Keep Last 1                       |
| `/odom`, `/localization/pose`, `/perception/detections`                         | Reliable                                                           | Volatile                                          | Keep Last 10                      |
| `/mission/state`, `/navigation/status`, `/drone/state`, `/perception/survivors` | Reliable                                                           | Volatile                                          | Keep Last 10                      |
| `/navigation/cmd_vel`, `/navigation/goal`                                       | Reliable                                                           | Volatile                                          | Keep Last 1                       |
| `/tf`, `/tf_static`, `/clock`                                                   | Use ROS TF / clock default conventions                             | As required by standard publishers                | Standard                          |
| `/joint_states`                                                                 | Match the selected joint-state publisher/subscriber implementation | Volatile unless implementation requires otherwise | Keep Last; document tested depth  |

QoS must be checked **against actual publisher/subscriber implementations**, especially for SLAM Toolbox, Gazebo bridges, and joint-state sources. A subscriber asking for Reliable data cannot receive from a Best Effort publisher. Document the tested effective QoS in integration results.

## 6. Node and executable names

Nodes may be implemented in multiple files, but exposed runtime names should be stable.

| ROS node name           | Responsibility                                                                                                                   | Owner                      |
| ----------------------- | -------------------------------------------------------------------------------------------------------------------------------- | -------------------------- |
| `robot_state_publisher` | Publishes robot-description transforms; fixed joints to `/tf_static` and movable joint transforms to `/tf` using `/joint_states` | Both / bringup integration |
| `lidar_driver`          | Physical LiDAR `/scan` using `laser_frame`                                                                                       | Aditya                     |
| `slam_toolbox`          | 2D SLAM `/map` and `map -> odom`                                                                                                 | Aditya                     |
| `odometry_estimator`    | `/odom` and `odom -> base_link`                                                                                                  | Aditya                     |
| `localization_node`     | `/localization/pose`                                                                                                             | Aditya                     |
| `camera_driver`         | Raw camera and camera info using `camera_optical_frame`                                                                          | Parth                      |
| `object_detector`       | YOLO detection                                                                                                                   | Parth                      |
| `survivor_localizer`    | 2D detection to 3D/map survivor tagging                                                                                          | Parth                      |
| `navigation_controller` | Waypoint movement commands                                                                                                       | Parth                      |
| `mission_manager`       | Mission-level state and goals                                                                                                    | Parth                      |
| `mavlink_bridge`        | Sole physical UART/MAVLink owner                                                                                                 | Parth                      |

Node names are the shared runtime naming convention. Internal source filenames need not match node names. No two nodes should open the same MAVLink serial port. There must be one `robot_state_publisher` authority for the active robot description in a given ROS namespace.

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
│   │   ├── meshes/
│   │   ├── launch/
│   │   ├── rviz/
│   │   └── scripts/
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
│   └── shared_topics_and_names.md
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

**Path rule:** Always resolve resources via ROS package share directory (e.g., `ament_index_python.packages.get_package_share_directory`) or launch substitutions. Device paths (`/dev/ttyAMA0` etc.), model weights, and hardware-dependent sensor calibration belong in _platform configuration_, not in algorithms.

## 8. Minimum configurable parameters (names and meanings)

| Key                                  | Meaning                                                                |
| ------------------------------------ | ---------------------------------------------------------------------- |
| `use_sim_time`                       | `true` in Gazebo; `false` on physical hardware                         |
| `base_frame_id`                      | `base_link`                                                            |
| `odom_frame_id`                      | `odom`                                                                 |
| `map_frame_id`                       | `map`                                                                  |
| `lidar_mount_frame_id`               | `lidar_link`                                                           |
| `laser_frame_id`                     | `laser_frame`                                                          |
| `payload_frame_id`                   | `payload_link`                                                         |
| `camera_frame_id`                    | `camera_link`                                                          |
| `camera_optical_frame_id`            | `camera_optical_frame`                                                 |
| `scan_topic`                         | `/scan`                                                                |
| `image_topic`                        | `/camera/image_raw`                                                    |
| `camera_info_topic`                  | `/camera/camera_info`                                                  |
| `map_topic`                          | `/map`                                                                 |
| `odom_topic`                         | `/odom`                                                                |
| `grid_origin_x_m`, `grid_origin_y_m` | Origin of competition tagging grid in map coordinates                  |
| `grid_cell_size_m`                   | Size of one reporting cell; configure after grid definition is settled |
| `mavlink_device`                     | Hardware-dependent serial device; **not** a frozen absolute port       |
| `mavlink_baud`                       | Serial speed, defined in platform-specific configuration               |
| `camera_device`                      | Hardware-dependent camera device/index                                 |
| `model_path`                         | Package-relative model location                                        |

**No shared runtime variable should be implemented by importing a constant from another developer's node file.** Publish/subscribe or configure through supported parameters instead. ROS parameter YAML files must use the ROS 2 `ros__parameters` structure; this registry table is the naming standard, not a ready-to-load parameter file.

## 9. Ownership and test checkpoints

| Scope                                     | Owner  | Interface acceptance test                                                                                                                                           |
| ----------------------------------------- | ------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| LiDAR and mapping                         | Aditya | `/scan` has `header.frame_id = laser_frame`; measured scan geometry is consistent; `/map` updates when simulated vehicle moves                                      |
| TF and odometry                           | Aditya | `map -> odom -> base_link` is connected; robot-description subtree is connected to `base_link`; timestamps valid; no duplicate edge authority                       |
| Robot description and fixed sensor mounts | Both   | `drone_description` publishes one connected tree rooted at `base_link`; sensor frames match the CAD mounting transforms and are verified against sensor conventions |
| Camera and detection                      | Parth  | Camera publishes image + info with `camera_optical_frame`; detector publishes timestamped detection array                                                           |
| Survivor tracking                         | Parth  | Fixed test detections yield stable map coordinates and grid indices                                                                                                 |
| Mission and navigation                    | Parth  | Goals cause navigation status, bounded commands and clear cancellation behavior                                                                                     |
| MAVLink integration                       | Parth  | SITL command path validated; serial access exclusive; safety controls remain upstream                                                                               |
| Shared Gazebo integration                 | Both   | Same topic/TF contract in all simulation worlds                                                                                                                     |
| Hardware acceptance                       | Both   | Switching drivers changes only launch/config, not algorithm topic contracts; sensor mounting transforms are calibrated/verified                                     |

## 10. Deferred / not frozen

The following must **not** be mistaken for decisions already made:

- GCS link hardware, communication protocol, video encoding, streaming, map uplink, monitoring interface.
- Final LiDAR model, exact camera, physical mounts, and intrinsic/extrinsic calibration values. The current Xacro mounting values are CAD-derived starting values and must be checked against the physical sensors.
- Final autopilot control mode/setpoint message mapping, navigation tuning, and EKF external-navigation setup; validate in ArduPilot SITL.
- Exact survivor confirmation thresholds, grid origin/cell size, and mission success thresholds.
- Specific QoS and SLAM configuration overrides needed by whichever concrete simulator, driver, or package versions are selected.
- Exact propeller joint-state source and update rate for simulation/hardware; use a single source for the active robot instance and do not use the GUI joint publisher as a flight-control feedback source.
- The final Gazebo spawn height and placement; verify the collision geometry and landing-gear ground clearance before freezing these values.

These remain configurable implementation decisions; **they do not change the frozen ROS naming baseline without a coordinated version update**.

---

**Baseline:** v1.1 · Responsibilities: **Parth / Aditya / Both** · GCS communication: not specified
