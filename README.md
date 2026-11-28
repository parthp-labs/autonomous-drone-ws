# NIDAR Autonomous Drone

ROS 2 Jazzy workspace for developing the NIDAR autonomous indoor drone. The project follows a simulation-first development approach, with deployment targets of Raspberry Pi 5 and NVIDIA Jetson Orin Nano.

The system is intended to support GPS-denied indoor navigation, mapping, human/survivor detection, autonomous exploration, mission planning, and flight-controller integration.

A package being present in the workspace does not mean its implementation or hardware integration is complete. Current development status and known limitations are documented below.

## Project Documentation

- [Shared Topics, Frames & Naming Contract](docs/shared_topics_and_names.md) — v1.1 shared ROS interface, coordinate conventions, TF structure, and naming baseline.
- [Assigned Engineering Milestones](docs/project_milestones.pdf) — M1–M13 responsibilities, deliverables, and acceptance criteria.

## ROS 2 Packages

| Package | Current responsibility / status |
|---|---|
| `drone_interfaces` | Defines project-specific ROS interfaces, including the extended `DroneState.msg`. |
| `drone_description` | CAD-derived URDF/Xacro robot description, visual and collision meshes, sensor frames, and RViz visualization. Gazebo sensor simulation and flight dynamics are not yet integrated into this package. |
| `drone_sim` | Gazebo Sim model and asset bringup. The drone loads with its assets, but has not passed the hover test. |
| `drone_teleop` | Keyboard teleoperation. Publishes `geometry_msgs/msg/TwistStamped` to `/navigation/cmd_vel` using `base_link` as the command frame. |
| `drone_mavlink` | MAVLink bridge using `pymavlink`. Connects to ArduPilot SITL or a configured MAVLink endpoint, receives vehicle telemetry, publishes ROS 2 vehicle-state topics, and supports guarded velocity-command transmission. |
| `drone_gcs` | Companion-computer GCS transport package. Subscribes to drone telemetry and broadcasts JSON over UDP. Also provides an HTTP MJPEG camera-streaming service. Bidirectional GCS command communication is not yet implemented. |
| `drone_bringup` | Gazebo Sim bringup and bridge for the simulation `/clock` topic. |
| `drone_sensors` | Package created; sensor-driver and simulation integration are under development. |
| `drone_perception` | Package created; human/survivor perception and localization work are under development. |

See the shared contract for canonical topic names, frame IDs, message definitions, QoS baselines, node names, and ownership.

## Architecture Overview

The current system has three major layers:

1. **Autonomous drone and companion computer:** Runs ROS 2 packages, perception, navigation, and the MAVLink bridge.
2. **Flight controller:** ArduPilot receives MAVLink commands and provides vehicle telemetry.
3. **Ground Control Station:** Receives telemetry and video over the network. The React-based GCS and its bidirectional command interface are being developed separately.

Current network communication:

| Service | Protocol | Default port | Purpose |
|---|---|---:|---|
| Telemetry | UDP | `5005` | JSON telemetry broadcast from the companion computer |
| Camera | HTTP / MJPEG | `8080` | Live camera stream |
| Future GCS frontend bridge | WebSocket | `9090` | Planned Node.js-to-React communication |

The UDP and HTTP services are separate from the ROS 2 communication layer.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- `colcon` and `rosdep`
- Gazebo Sim / ROS-Gazebo integration for simulation workflows
- Python 3 and `pymavlink`
- OpenCV and `cv_bridge` for camera processing

Install the common workspace tools and current Gazebo bridge dependencies:

```bash
sudo apt update
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-rosdep \
    python3-pymavlink \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge \
    ros-jazzy-cv-bridge
```

Install dependencies declared by the packages in the workspace:

```bash
source /opt/ros/jazzy/setup.bash

rosdep update
rosdep install --from-paths src --ignore-src -r -y
```

## Build the Workspace

Run these commands from the repository/workspace root:

```bash
source /opt/ros/jazzy/setup.bash

rosdep install --from-paths src --ignore-src -r -y

colcon build --symlink-install

source install/setup.bash
```

This repository contains source packages and required model assets; generated `build/`, `install/`, and `log/` artifacts are not tracked. Build the workspace from source using the commands above.

For each new terminal, source both the ROS 2 installation and workspace overlay:

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/your/workspace/install/setup.bash
```

Replace `/path/to/your/workspace` with the directory where you cloned this repository.

## Package Usage

### 1. `drone_description`

Launch the CAD-derived drone model in RViz with the joint-state GUI:

```bash
ros2 launch drone_description display.launch.py
```

Use the non-GUI joint-state publisher while keeping RViz open:

```bash
ros2 launch drone_description display.launch.py gui:=false
```

The launch file also accepts `model`, `rviz_config`, and `use_mesh_collision` arguments.

For example:

```bash
ros2 launch drone_description display.launch.py use_mesh_collision:=true
```

The package README contains the detailed description-package instructions and limitations.

### 2. `drone_interfaces`

This package contains ROS message definitions and does not have a runtime node to launch.

Inspect the custom message after building and sourcing the workspace:

```bash
ros2 interface show drone_interfaces/msg/DroneState
```

#### `DroneState.msg`

The extended message contains:

| Category | Fields |
|---|---|
| Flight status | `flight_mode`, `armed`, `connected` |
| Attitude | `orientation` (`geometry_msgs/Quaternion`) |
| Battery | `battery_remaining_pct`, `battery_voltage_v`, `battery_current_a` |
| Local kinematics | `local_altitude_m`, `horizontal_speed_mps`, `vertical_speed_mps` |
| Arming checks | `arming_checks_status`, `prearm_message` |

Arming-check status constants:

| Constant | Value | Meaning |
|---|---:|---|
| `ARMING_CHECKS_UNKNOWN` | `0` | Checks unavailable or unknown |
| `ARMING_CHECKS_OK` | `1` | Checks passed |
| `ARMING_CHECKS_FAILED` | `2` | Checks failed |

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

The bridge connects to an ArduPilot MAVLink endpoint. Its default connection string is:

```text
udpin:127.0.0.1:14551
```

It waits for a vehicle heartbeat during startup.

Once ArduPilot or SITL is configured to send MAVLink to that endpoint, run:

```bash
ros2 run drone_mavlink mavlink_bridge
```

To specify the connection explicitly:

```bash
ros2 run drone_mavlink mavlink_bridge --ros-args \
    -p connection_string:=udpin:127.0.0.1:14551
```

#### Published Topics

| Topic | Message type | Content |
|---|---|---|
| `/drone/state` | `drone_interfaces/msg/DroneState` | Flight mode, armed and connected state, orientation, battery telemetry, local altitude, horizontal and vertical speeds, and arming-check information. |
| `/drone/attitude` | `geometry_msgs/msg/Vector3Stamped` | Roll, pitch, and yaw in radians. |
| `/drone/flight_mode` | `std_msgs/msg/String` | Current flight mode. |

The bridge subscribes to:

| Topic | Message type | Purpose |
|---|---|---|
| `/navigation/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Velocity setpoints from the navigation or teleoperation layer. |

The command message must use `base_link` as its frame.

The bridge handles FLU-to-FRD velocity conversion, command validation, heartbeat monitoring, and command watchdog functionality.

**Safety default:** Velocity-command transmission is disabled by default. Keep it disabled unless performing a controlled SITL test with the command path and failsafe behaviour understood. This README is not a real-flight enablement procedure.

Inspect vehicle telemetry:

```bash
ros2 topic echo /drone/state
```

Inspect attitude:

```bash
ros2 topic echo /drone/attitude
```

### 5. `drone_gcs`

The `drone_gcs` package provides network transport for telemetry and camera data.

It currently contains two executables:

- `gcs_backend`
- `camera_streamer`

Both run on the companion computer and communicate with ROS 2 topics locally.

#### 5.1 UDP Telemetry Backend

The GCS backend subscribes to:

```text
/drone/state
```

It converts the ROS 2 message into a JSON telemetry packet and broadcasts it over UDP.

Start the backend:

```bash
ros2 run drone_gcs gcs_backend
```

Default destination:

```text
255.255.255.255:5005
```

The destination can be configured using ROS parameters:

```bash
ros2 run drone_gcs gcs_backend --ros-args \
    -p udp_destination_ip:=255.255.255.255 \
    -p udp_destination_port:=5005
```

For unicast transmission, replace the broadcast address with the IP address of the receiving GCS laptop.

#### UDP Telemetry Structure

The packet uses JSON with the following fields:

| JSON key | Description |
|---|---|
| `type` | Message type (`telemetry`) |
| `protocol_version` | Telemetry protocol version |
| `seq` | Incrementing packet sequence number |
| `source_stamp` | Original ROS message timestamp |
| `mode` | Current flight mode |
| `armed` | Armed state |
| `connected` | MAVLink connection state |
| `heading` | Yaw converted to degrees |
| `pitch` | Pitch in degrees |
| `roll` | Roll in degrees |
| `battPct` | Battery remaining percentage |
| `battery_voltage_v` | Battery voltage in volts |
| `battery_current_a` | Battery current in amperes |
| `local_altitude_m` | Local altitude in metres |
| `horizontal_speed_mps` | Horizontal speed in metres per second |
| `vertical_speed_mps` | Vertical speed in metres per second |
| `arming_checks_status` | Arming-check status enum |
| `prearm_message` | Pre-arm status or warning message |

Non-finite numeric values, such as unavailable `NaN` telemetry, are represented as JSON `null` rather than invalid JSON numbers.

#### 5.2 Camera Streamer

The camera streamer subscribes to:

```text
/camera/image_raw
```

It converts ROS image messages to JPEG frames and exposes them through an HTTP MJPEG stream.

Start the camera streamer:

```bash
ros2 run drone_gcs camera_streamer
```

Default settings:

| Parameter | Default | Description |
|---|---|---|
| `http_host` | `0.0.0.0` | HTTP server bind address |
| `http_port` | `8080` | HTTP listening port |
| `jpeg_quality` | `80` | JPEG encoding quality |

The available endpoints are:

| Endpoint | Purpose |
|---|---|
| `/` | Stream information / preview page |
| `/stream` | MJPEG video stream |

On the companion computer:

```text
http://localhost:8080/stream
```

From another device on the same network, use the companion computer's Wi-Fi or Ethernet IP address:

```text
http://<DRONE_COMPUTER_IP>:8080/stream
```

For example:

```text
http://192.168.1.100:8080/stream
```

The example IP is illustrative. Use the actual IP address of the companion computer.

**Network note:** The receiving computer must be able to reach the companion computer over the network. Ensure the relevant firewall and network rules permit UDP port `5005` and TCP port `8080`.

#### 5.3 Current GCS Scope

Implemented:

- ROS 2 telemetry subscription.
- JSON telemetry serialization.
- UDP telemetry broadcast.
- Configurable UDP destination.
- Camera image subscription.
- JPEG encoding and MJPEG HTTP streaming.

Not yet implemented:

- Bidirectional GCS command communication.
- Remote mission start, pause, resume, and abort.
- Remote flight-mode and arm/disarm controls.
- Command acknowledgements and command-state tracking.
- GCS-to-companion heartbeat and remote-link failsafe integration.

The current GCS transport is telemetry/video downlink only. The future command channel will require its own validation, authentication, acknowledgement, and lost-link handling.

### 6. `drone_bringup`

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

### 7. `drone_sim`

Launch the drone in Gazebo Sim with its visual and collision assets:

```bash
ros2 launch drone_sim sim.launch.py
```

RViz can optionally be started alongside Gazebo:

```bash
ros2 launch drone_sim sim.launch.py rviz:=true
```

The default world is `empty_world.sdf`. Use `gui:=false` to run Gazebo headlessly.

## Current Development Status

The following work has been implemented or established in the workspace:

- Established the ROS 2 Jazzy workspace and created the current ROS 2 packages.
- Added the project-specific `DroneState.msg` interface and extended it with battery voltage, current, local altitude, horizontal speed, vertical speed, arming-check status, and pre-arm message.
- Implemented keyboard teleoperation and publishing on `/navigation/cmd_vel`.
- Implemented the MAVLink backend and ROS 2 bridge for vehicle heartbeat, attitude, flight mode, armed/connection state, battery telemetry, and local kinematics.
- Added FLU-to-FRD velocity conversion, command validation, a command watchdog, and a `BRAKE` mode request in the MAVLink bridge. Velocity-command transmission remains disabled by default.
- Added the Gazebo Sim bringup launch file and `/clock` bridge.
- Added the CAD-derived `drone_description` package and verified its URDF/Xacro structure and RViz visualization.
- Added the `drone_sim` package. The drone loads in Gazebo with its assets, but it has not passed the hover test; stable hover and flight dynamics are not validated.
- Implemented the `drone_gcs` package with UDP JSON telemetry broadcasting and HTTP MJPEG camera streaming.
- Added extended telemetry fields to the GCS UDP payload.
- Human/survivor perception, mapping, localization, and autonomous navigation are still under development.
- Shared ROS topics, frames, and naming conventions are documented in contract v1.1.

## Safety and Simulation Scope

Successful RViz visualization validates robot-description rendering and TF publication; it does not validate flight dynamics, collision behaviour in Gazebo, sensor simulation, or real-flight readiness.

Likewise, a successful SITL connection does not by itself establish that the drone is ready for physical flight.

Flight-control and physical-flight testing require separate staged validation, verified failsafe behaviour, appropriate containment, and controlled safety procedures.

The current network telemetry and video services are intended for development and testing on a trusted network. They do not yet provide an authenticated, encrypted, bidirectional flight-control link.
