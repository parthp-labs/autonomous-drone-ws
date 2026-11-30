# NIDAR Autonomous Drone

ROS 2 Jazzy workspace for developing the NIDAR autonomous indoor drone. The project follows a simulation-first development approach, with deployment targets of Raspberry Pi 5 and NVIDIA Jetson Orin Nano.

The system is intended to support GPS-denied indoor navigation, mapping, human/survivor detection, autonomous exploration, mission planning, and flight-controller integration.

A package being present in the workspace does not mean its implementation or hardware integration is complete. Current development status and known limitations are documented below.

## Project Documentation

- [Shared Topics, Frames & Naming Contract](docs/shared_topics_and_names.md) — v1.1 shared ROS interface, coordinate conventions, TF structure, and naming baseline.
- [Assigned Engineering Milestones](docs/project_milestones.pdf) — M1–M13 responsibilities, deliverables, and acceptance criteria.

## ROS 2 Packages

| Package             | Current responsibility / status                                                                                                                                                                               |
| ------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `drone_interfaces`  | Defines project messages (`DroneState`, `SubsystemStatus`, `MissionState`) and services (`SetMissionConfig`, `Takeoff`).                                                                                      |
| `drone_description` | CAD-derived URDF/Xacro robot description, visual and collision meshes, sensor frames, and RViz visualization. Gazebo sensor simulation and flight dynamics are not yet integrated into this package.          |
| `drone_teleop`      | Keyboard teleoperation. Publishes `geometry_msgs/msg/TwistStamped` to `/navigation/cmd_vel` using `base_link` as the command frame.                                                                           |
| `drone_mavlink`     | MAVLink bridge using `pymavlink`. Connects to ArduPilot SITL or a configured MAVLink endpoint, publishes vehicle telemetry, and exposes guarded ARM and TAKEOFF services alongside velocity-command handling. |
| `drone_gcs`         | Companion-computer GCS transport package. Broadcasts telemetry and mission/health events over UDP, receives GCS commands over the same UDP socket, and provides an HTTP MJPEG camera stream.                  |
| `drone_bringup`     | Gazebo Sim bringup and `/clock` bridge; also provides `nodes.launch.py` for launching the onboard ROS 2 nodes together.                                                                                       |
| `drone_sensors`     | Sensor drivers, including the camera driver used by the onboard node launch. Additional sensor and simulation integration remains under development.                                                          |
| `drone_perception`  | Human/survivor perception and localization work are under development.                                                                                                                                        |
| `drone_mission`     | Mission state machine, subsystem-readiness evaluation, mission-configuration handling, operator-authorized takeoff workflow, and mission-state publication.                                                   |

See the shared contract for canonical topic names, frame IDs, message definitions, QoS baselines, node names, and ownership.

## Architecture Overview

The current system has four cooperating layers:

1. **Autonomous drone and companion computer:** Runs ROS 2 nodes for sensors, perception, mission management, GCS transport, and the MAVLink bridge.
2. **Flight controller:** ArduPilot receives MAVLink commands and provides vehicle telemetry.
3. **Ground Control Station backend:** A Node.js server receives UDP telemetry/events and forwards operator commands to the drone-side GCS backend.
4. **Ground Control Station frontend:** A React dashboard communicates with the Node.js server over WebSocket and presents telemetry, mission state, health events, and operator controls.

Current network communication:

| Service                             | Protocol     | Default port | Purpose                                                                                        |
| ----------------------------------- | ------------ | -----------: | ---------------------------------------------------------------------------------------------- |
| GCS telemetry and command transport | UDP          |       `5005` | Drone telemetry/event uplink and command downlink through the drone backend's bound UDP socket |
| Camera                              | HTTP / MJPEG |       `8080` | Live camera stream                                                                             |
| GCS frontend bridge                 | WebSocket    |       `9090` | Node.js-to-React communication                                                                 |

The UDP and HTTP services are separate from the ROS 2 communication layer. The drone-side GCS backend binds one UDP socket to an OS-assigned local port, uses it to transmit telemetry, and listens on that same socket for commands. The Node.js server learns the drone's return endpoint from incoming telemetry; commands must be sent to that learned source address and source port, not to the telemetry destination port `5005` on the drone.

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

Build the packages discovered in the current workspace with `colcon build --symlink-install`. The repository currently contains the packages listed in the table above; build output is the source of truth for packages discovered in a particular checkout.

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

| Category         | Fields                                                            |
| ---------------- | ----------------------------------------------------------------- |
| Flight status    | `flight_mode`, `armed`, `connected`                               |
| Attitude         | `orientation` (`geometry_msgs/Quaternion`)                        |
| Battery          | `battery_remaining_pct`, `battery_voltage_v`, `battery_current_a` |
| Local kinematics | `local_altitude_m`, `horizontal_speed_mps`, `vertical_speed_mps`  |
| Arming checks    | `arming_checks_status`, `prearm_message`                          |

Arming-check status constants:

| Constant                | Value | Meaning                       |
| ----------------------- | ----: | ----------------------------- |
| `ARMING_CHECKS_UNKNOWN` |   `0` | Checks unavailable or unknown |
| `ARMING_CHECKS_OK`      |   `1` | Checks passed                 |
| `ARMING_CHECKS_FAILED`  |   `2` | Checks failed                 |

#### Mission and subsystem interfaces

`MissionState.msg` is published on `/mission/state`. It carries the current mission phase, a monotonically increasing state revision, mission ID, active flag, status text, and transition reason. The publisher uses reliable, transient-local QoS so a late-joining GCS backend can receive the latest state snapshot.

The mission phase constants currently defined by `MissionState.msg` are:

|    Value | Phase                                                                                            | Implementation status                                                                                                             |
| -------: | ------------------------------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------- |
|      `0` | `INITIALIZATION`                                                                                 | Implemented                                                                                                                       |
|      `1` | `SYSTEM_CHECK`                                                                                   | Implemented                                                                                                                       |
|      `2` | `READY`                                                                                          | Implemented                                                                                                                       |
|      `3` | `ARMING`                                                                                         | Implemented                                                                                                                       |
|      `4` | `TAKEOFF`                                                                                        | Implemented as an operator-authorized request stage; altitude-confirmed transition to mission operation remains under development |
|      `5` | `MISSION_ACTIVE`                                                                                 | Not yet implemented                                                                                                               |
| `6`–`11` | `MISSION_TERMINATION`, `RECOVERY_DECISION`, `RETURN`, `ALTERNATE_LANDING`, `LANDING`, `COMPLETE` | Defined in the message; workflow implementation remains under development                                                         |

`SubsystemStatus.msg` is used by onboard nodes to report lifecycle state on `/system/subsystem_status`. The health monitor forwards these reports on `/system/health_events`. The mission manager evaluates its required subsystem set before entering READY.

#### Mission services

| Service               | Type                                    | Purpose                                                                                                                                                       |
| --------------------- | --------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `/mission/set_config` | `drone_interfaces/srv/SetMissionConfig` | Validate and store the mission request ID, exploration altitude, and mission duration. Accepted configuration triggers the attempt to begin the ARMING stage. |
| `/mission/takeoff`    | `std_srvs/srv/Trigger`                  | Accept explicit operator authorization while the mission is in TAKEOFF. The mission manager uses the stored exploration altitude for the MAVLink request.     |
| `/mavlink/arm`        | `std_srvs/srv/Trigger`                  | Request GUIDED mode as needed and vehicle arming through the existing MAVLink connection.                                                                     |
| `/mavlink/takeoff`    | `drone_interfaces/srv/Takeoff`          | Transmit a takeoff request with a target altitude over the existing MAVLink connection.                                                                       |

Inspect the custom interfaces after building and sourcing the workspace:

```bash
ros2 interface show drone_interfaces/msg/MissionState
ros2 interface show drone_interfaces/msg/SubsystemStatus
ros2 interface show drone_interfaces/srv/SetMissionConfig
ros2 interface show drone_interfaces/srv/Takeoff
```

### 3. `drone_teleop`

Run from an interactive terminal:

```bash
ros2 run drone_teleop teleop
```

The node publishes velocity commands to `/navigation/cmd_vel` at 10 Hz.

| Key       | Command              |
| --------- | -------------------- |
| `w` / `s` | Forward / backward   |
| `a` / `d` | Left / right         |
| `r` / `f` | Up / down            |
| `q` / `e` | Yaw left / yaw right |
| `Space`   | Stop                 |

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

| Topic                | Message type                       | Content                                                                                                                                               |
| -------------------- | ---------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------- |
| `/drone/state`       | `drone_interfaces/msg/DroneState`  | Flight mode, armed and connected state, orientation, battery telemetry, local altitude, horizontal and vertical speeds, and arming-check information. |
| `/drone/attitude`    | `geometry_msgs/msg/Vector3Stamped` | Roll, pitch, and yaw in radians.                                                                                                                      |
| `/drone/flight_mode` | `std_msgs/msg/String`              | Current flight mode.                                                                                                                                  |

The bridge subscribes to:

| Topic                 | Message type                     | Purpose                                                        |
| --------------------- | -------------------------------- | -------------------------------------------------------------- |
| `/navigation/cmd_vel` | `geometry_msgs/msg/TwistStamped` | Velocity setpoints from the navigation or teleoperation layer. |

The command message must use `base_link` as its frame.

The bridge handles FLU-to-FRD velocity conversion, command validation, heartbeat monitoring, and command watchdog functionality.

#### Flight-control services

The bridge exposes the following ROS 2 services:

| Service            | Type                           | Purpose                                                                                                                                                    |
| ------------------ | ------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `/mavlink/arm`     | `std_srvs/srv/Trigger`         | Request GUIDED mode when required and send the normal arm command. The bridge does not force-arm or bypass ArduPilot pre-arm checks.                       |
| `/mavlink/takeoff` | `drone_interfaces/srv/Takeoff` | Send `MAV_CMD_NAV_TAKEOFF` with the requested target altitude after checking connection, armed state, GUIDED mode, and local-position telemetry freshness. |

A successful service response indicates that the command was transmitted/accepted by the bridge; it does not prove that the aircraft completed the maneuver. Mission-state progression must be based on flight-controller telemetry, not solely on the service response.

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

Both run on the companion computer and communicate with ROS 2 topics locally. The backend also participates in the bidirectional UDP command path with the separate Node.js/React GCS.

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

| JSON key               | Description                           |
| ---------------------- | ------------------------------------- |
| `type`                 | Message type (`telemetry`)            |
| `protocol_version`     | Telemetry protocol version            |
| `seq`                  | Incrementing packet sequence number   |
| `source_stamp`         | Original ROS message timestamp        |
| `mode`                 | Current flight mode                   |
| `armed`                | Armed state                           |
| `connected`            | MAVLink connection state              |
| `heading`              | Yaw converted to degrees              |
| `pitch`                | Pitch in degrees                      |
| `roll`                 | Roll in degrees                       |
| `battPct`              | Battery remaining percentage          |
| `battery_voltage_v`    | Battery voltage in volts              |
| `battery_current_a`    | Battery current in amperes            |
| `local_altitude_m`     | Local altitude in metres              |
| `horizontal_speed_mps` | Horizontal speed in metres per second |
| `vertical_speed_mps`   | Vertical speed in metres per second   |
| `arming_checks_status` | Arming-check status enum              |
| `prearm_message`       | Pre-arm status or warning message     |

Non-finite numeric values, such as unavailable `NaN` telemetry, are represented as JSON `null` rather than invalid JSON numbers.

#### 5.2 Mission state, health events, and operator commands

The backend also forwards mission-state snapshots from `/mission/state` and subsystem health events from `/system/health_events` to the GCS as UDP JSON packets. Mission-state packets include the phase name/code, state revision, mission ID, active flag, status text, and transition reason. Health-event packets identify the subsystem and its reported lifecycle state.

Command reception is phase-gated by the mission manager's current phase:

| GCS command          | Accepted phase | Purpose                                                                                                                                                                  |
| -------------------- | -------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `set_mission_config` | `READY`        | Submit `request_id`, `exploration_altitude_m`, and `mission_duration_sec`. A valid configuration triggers the ARMING attempt; no separate start-mission command is used. |
| `start_takeoff`      | `TAKEOFF`      | Explicitly authorize the takeoff request using the altitude already stored in the mission configuration.                                                                 |

Example mission configuration command sent by the React dashboard to the Node.js server:

```json
{
  "type": "command",
  "cmd": "set_mission_config",
  "request_id": "mission-001",
  "exploration_altitude_m": 3.0,
  "mission_duration_sec": 600
}
```

Example operator takeoff command sent by the React dashboard to the Node.js server:

```json
{
  "type": "command",
  "cmd": "start_takeoff",
  "request_id": "takeoff-001"
}
```

The Node.js UDP server forwards the command to the drone-side GCS backend. The backend calls `/mission/takeoff` and returns a `command_response` packet containing the command name, request ID, acceptance flag, and response message. An accepted response indicates that the authorization/request was accepted for processing; it does not mean that the vehicle reached the target altitude.

The drone-side backend polls for commands during `READY` and `TAKEOFF`. Mission configuration commands are rejected outside READY, and takeoff authorization is rejected outside TAKEOFF. The UDP socket used for telemetry transmission is also used for command reception; its local port is assigned dynamically by the operating system.

The Node.js server provides the WebSocket connection to the React dashboard. The GCS frontend sends commands to the Node.js server, while the drone-side ROS 2 backend remains the authority for mission phase and service acceptance.

#### 5.3 Camera Streamer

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

| Parameter      | Default   | Description              |
| -------------- | --------- | ------------------------ |
| `http_host`    | `0.0.0.0` | HTTP server bind address |
| `http_port`    | `8080`    | HTTP listening port      |
| `jpeg_quality` | `80`      | JPEG encoding quality    |

The available endpoints are:

| Endpoint  | Purpose                           |
| --------- | --------------------------------- |
| `/`       | Stream information / preview page |
| `/stream` | MJPEG video stream                |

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

#### 5.4 Current GCS Scope

Implemented:

- ROS 2 telemetry subscription and JSON serialization.
- UDP telemetry broadcast with a configurable destination.
- UDP reception of commands on the same drone-side socket used for telemetry transmission.
- Phase-gated `set_mission_config` and `start_takeoff` command handling.
- Asynchronous ROS service calls and UDP command responses.
- Mission-state and subsystem health-event forwarding.
- Camera image subscription, JPEG encoding, and MJPEG HTTP streaming.

Still under development:

- Remote mission pause, resume, abort, and other later-stage mission controls.
- Authenticated and encrypted command transport.
- GCS-to-companion heartbeat and remote-link failsafe integration.
- Broader command acknowledgement, retry, deduplication, and lost-link policies.

The current command interface is intended for development and SITL testing on a trusted network. It is not an authenticated or encrypted flight-control link.

### 6. `drone_mission`

The `drone_mission` package contains the mission manager and health monitor.

Executables:

- `mission_manager`
- `health_monitor`

The mission manager owns the authoritative mission phase and publishes snapshots on `/mission/state`. At startup it initializes its ROS interfaces, enters SYSTEM_CHECK, and evaluates the required subsystem reports. The default required subsystem set is:

- `mavlink`
- `camera`
- `perception`
- `gcs_backend`
- `camera_streamer`

The manager enters READY when all required subsystems have reported `INITIALIZED`. During READY, the GCS can submit a mission configuration. A valid configuration stores the request ID, exploration altitude, and mission duration and triggers the attempt to enter ARMING.

The current implemented mission flow is:

```text
INITIALIZATION -> SYSTEM_CHECK -> READY -> ARMING -> TAKEOFF
```

- **INITIALIZATION:** Create publishers, subscribers, service clients, and mission interfaces.
- **SYSTEM_CHECK:** Collect subsystem status and wait for the required subsystems to initialize.
- **READY:** Wait for operator mission configuration from the GCS.
- **ARMING:** Request GUIDED mode/arming through `/mavlink/arm` and wait for telemetry to confirm both `armed=true` and `flight_mode=GUIDED`.
- **TAKEOFF:** Wait for explicit operator authorization through `/mission/takeoff`, then request the configured altitude through `/mavlink/takeoff`.

The subsequent phases (`MISSION_ACTIVE`, mission termination, recovery decision, return, alternate landing, landing, and complete) are defined in the mission-state interface but are not yet implemented as a complete workflow. In particular, altitude-confirmed transition from TAKEOFF to MISSION_ACTIVE remains future work.

Run the nodes individually when debugging:

```bash
ros2 run drone_mission health_monitor
ros2 run drone_mission mission_manager
```

### 7. `drone_bringup`

The package also provides `nodes.launch.py` to start the onboard ROS 2 processes together (MAVLink bridge, camera driver, object detector, health monitor, mission manager, GCS backend, and camera streamer). This launch file does not start Gazebo.

Launch the onboard nodes:

```bash
ros2 launch drone_bringup nodes.launch.py
```

Run the current Gazebo bringup separately:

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

## Current Development Status

The following work has been implemented or established in the workspace:

- Established the ROS 2 Jazzy workspace and created the current ROS 2 packages.
- Added the mission-management package and interfaces to the ROS 2 workspace; use `colcon list` to inspect the packages discovered in a checkout and `colcon build --symlink-install` to build them.
- Added the project-specific `DroneState.msg` interface and extended it with battery voltage, current, local altitude, horizontal speed, vertical speed, arming-check status, and pre-arm message.
- Implemented keyboard teleoperation and publishing on `/navigation/cmd_vel`.
- Implemented the MAVLink backend and ROS 2 bridge for vehicle heartbeat, attitude, flight mode, armed/connection state, battery telemetry, and local kinematics.
- Added FLU-to-FRD velocity conversion, command validation, a command watchdog, and a `BRAKE` mode request in the MAVLink bridge. Velocity-command transmission remains disabled by default.
- Added the Gazebo Sim bringup launch file and `/clock` bridge.
- Added the CAD-derived `drone_description` package and verified its URDF/Xacro structure and RViz visualization. Gazebo sensor plugins and flight dynamics remain future integration work.
- Implemented the `drone_gcs` package with UDP JSON telemetry broadcasting, mission-state and health-event forwarding, phase-gated command reception, asynchronous command responses, and HTTP MJPEG camera streaming.
- Added extended telemetry fields to the GCS UDP payload.
- Implemented mission phases INITIALIZATION, SYSTEM_CHECK, READY, ARMING, and the operator-authorized TAKEOFF request stage. Readiness depends on the required subsystem status reports; mission configuration is accepted during READY; arming progression is confirmed using flight-controller telemetry.
- Added `/mission/state`, `/mission/set_config`, `/mission/takeoff`, `/mavlink/arm`, and `/mavlink/takeoff` interfaces for mission and flight-control integration.
- Added `drone_bringup/nodes.launch.py` to launch the onboard ROS 2 node set together; Gazebo simulation remains a separate launch.
- The TAKEOFF request path can transmit the configured altitude request, but altitude-confirmed transition to MISSION_ACTIVE has not yet been implemented. Later mission execution, termination, recovery, return, and landing phases remain future work.
- Human/survivor perception, mapping, localization, and autonomous navigation are still under development.
- Shared ROS topics, frames, and naming conventions are documented in contract v1.1.

## Safety and Simulation Scope

Successful RViz visualization validates robot-description rendering and TF publication; it does not validate flight dynamics, collision behaviour in Gazebo, sensor simulation, or real-flight readiness.

Likewise, a successful SITL connection or a successful MAVLink service response does not by itself establish that the drone is ready for physical flight or that a maneuver has completed. In particular, a TAKEOFF service response confirms command transmission/acceptance by the bridge, not that the target altitude has been reached.

Flight-control and physical-flight testing require separate staged validation, verified failsafe behaviour, appropriate containment, and controlled safety procedures. Test the command and mission-state workflow in SITL before considering any physical-flight test.

The network telemetry, video, and command services are intended for development and testing on a trusted network. The command path is bidirectional, but it is not yet authenticated or encrypted and does not include a complete remote-link failsafe.
