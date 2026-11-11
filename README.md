# NIDAR Autonomous Drone

ROS 2 Jazzy workspace for developing the NIDAR autonomous indoor drone. The project is developed simulation-first, with deployment targets of Raspberry Pi 5 and Jetson Orin Nano.

The system is intended to support GPS-denied indoor navigation, mapping, human/survivor detection, mission planning, and flight-controller integration. A package being present in the workspace does not mean its implementation or hardware integration is complete; current status is shown below.

## Project documentation

- [Shared Topics, Frames & Naming Contract](docs/shared_topics_and_names.md) — v1.1 shared ROS interface and TF baseline.
- [Assigned Engineering Milestones](docs/project_milestones.pdf) — M1–M13 responsibilities, deliverables, and acceptance criteria.

## ROS 2 packages

| Package | Current responsibility / status |
|---|---|
| `drone_interfaces` | Defines project-specific ROS interfaces, including `DroneState.msg`. |
| `drone_description` | CAD-derived URDF/Xacro robot description, visual and collision meshes, sensor frames, and RViz visualization. Gazebo sensor simulation and flight dynamics are not yet part of this package. |
| `drone_teleop` | Keyboard teleoperation; publishes `geometry_msgs/msg/TwistStamped` to `/navigation/cmd_vel` using `base_link` as the command frame. |
| `drone_mavlink` | MAVLink bridge using `pymavlink`; receives vehicle telemetry and publishes ROS 2 vehicle-state topics. Velocity-command transmission is disabled by default. |
| `drone_bringup` | Gazebo Sim bringup and bridge for the simulation `/clock` topic. |
| `drone_sensors` | Package created; sensor-driver and simulation integration are under development. |
| `drone_perception` | Package created; human/survivor perception and localization work are under development. |

See the shared contract for canonical topic names, frame IDs, message definitions, QoS baselines, node names, and ownership.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- `colcon` and `rosdep`
- Gazebo Sim / ROS-Gazebo integration for simulation workflows

Install the common workspace tools and current Gazebo bridge dependencies:

```bash
sudo apt update
sudo apt install -y \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-pymavlink \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-ros-gz-bridge
```

Install dependencies declared by the packages in the workspace:

```bash
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## Build the workspace

Run these commands from the repository/workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

For each new terminal, source both the ROS 2 installation and workspace overlay. Replace `<workspace-root>` with the directory where you cloned this repository:

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/your/workspace/install/setup.bash
```

## Package usage

### 1. `drone_description`

Launch the CAD-derived drone model in RViz with the joint-state GUI:

```bash
ros2 launch drone_description display.launch.py
```

Use the non-GUI joint-state publisher while keeping RViz open:

```bash
ros2 launch drone_description display.launch.py gui:=false
```

The launch file also accepts `model`, `rviz_config`, and `use_mesh_collision` arguments. For example:

```bash
ros2 launch drone_description display.launch.py use_mesh_collision:=true
```

The package README contains the detailed description-package instructions and limitations.

### 2. `drone_interfaces`

This package contains message definitions and does not have a runtime node to launch. After building and sourcing the workspace, inspect the custom message with:

```bash
ros2 interface show drone_interfaces/msg/DroneState
```

### 3. `drone_teleop`

Run from an interactive terminal:

```bash
ros2 run drone_teleop teleop
```

The node publishes velocity commands to `/navigation/cmd_vel` at 10 Hz.

| Key | Command |
|---|---|
| `w` / `s` | Forward / backward |
| `a` / `d` | Left / right |
| `r` / `f` | Up / down |
| `q` / `e` | Yaw left / yaw right |
| `Space` | Stop |

To inspect the published messages, use another terminal:

```bash
ros2 topic echo /navigation/cmd_vel
```

### 4. `drone_mavlink`

The bridge expects an ArduPilot MAVLink UDP endpoint. Its default connection string is `udpin:127.0.0.1:14551` and it waits for a vehicle heartbeat during startup.

Once ArduPilot or SITL is configured to send MAVLink to that endpoint, run:

```bash
ros2 run drone_mavlink mavlink_bridge
```

To specify the connection explicitly:

```bash
ros2 run drone_mavlink mavlink_bridge --ros-args \
  -p connection_string:=udpin:127.0.0.1:14551
```

The bridge publishes:

| Topic | Message type | Content |
|---|---|---|
| `/drone/state` | `drone_interfaces/msg/DroneState` | Connection/armed state, flight mode, orientation quaternion, and battery percentage. |
| `/drone/attitude` | `geometry_msgs/msg/Vector3Stamped` | Roll, pitch, and yaw in radians. |
| `/drone/flight_mode` | `std_msgs/msg/String` | Current flight mode. |

It subscribes to `/navigation/cmd_vel` (`geometry_msgs/msg/TwistStamped`). The message must use `base_link` as its frame.

**Safety default:** Velocity-command transmission is disabled by default. Keep it disabled unless performing a controlled SITL test with the command path and failsafe behavior understood. This README is not a real-flight enablement procedure.

To inspect telemetry:

```bash
ros2 topic echo /drone/state
```

### 5. `drone_bringup`

Run the current Gazebo bringup:

```bash
ros2 launch drone_bringup simulation.launch.py
```

The launch file starts Gazebo Sim with its default `-r empty.sdf` argument and starts a Gazebo-to-ROS bridge for `/clock`.

To pass a different SDF world:

```bash
ros2 launch drone_bringup simulation.launch.py \
  gz_args:="-r -v 4 /absolute/path/to/world.sdf"
```

Replace the example path with the path to an existing SDF world file.

## Current development status

- ROS 2 workspace and the packages listed above have been created.
- Added the custom `DroneState.msg` interface.
- Implemented keyboard teleoperation and publishing on `/navigation/cmd_vel`.
- Implemented the MAVLink backend and ROS 2 bridge for vehicle heartbeat, attitude, flight mode, armed/connection state, and battery telemetry.
- Added FLU-to-FRD velocity conversion, command validation, a command watchdog, and a `BRAKE` mode request in the MAVLink bridge. Velocity-command transmission remains disabled by default.
- Added the Gazebo Sim bringup launch file and `/clock` bridge.
- Added the CAD-derived `drone_description` package and verified its URDF/Xacro structure and RViz visualization. Gazebo sensor plugins and flight dynamics remain future integration work.
- Human/survivor perception and sensor integration are under development.
- Shared ROS topics, frames, and naming conventions are documented in contract v1.1.

## Safety and simulation scope

Successful RViz visualization validates robot-description rendering and TF publication; it does not validate flight dynamics, collision behavior in Gazebo, sensor simulation, or real-flight readiness. Flight-control and physical-flight testing require their own staged validation and safety procedures.
