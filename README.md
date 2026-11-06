## Documentation

- [Shared ROS 2 Topics and Naming Contract](docs/shared_topics_and_names.md)
- [Development Milestones and Responsibilities](docs/project_milestones.pdf)

## Implemented packages

| Package            | Implemented functionality                                                                                                                                                                 |
| ------------------ | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `drone_interfaces` | Defines the custom `DroneState.msg` message used to represent vehicle telemetry.                                                                                                          |
| `drone_teleop`     | Keyboard teleoperation node. Publishes `geometry_msgs/msg/TwistStamped` messages to `/navigation/cmd_vel` using `base_link` as the command frame.                                         |
| `drone_mavlink`    | MAVLink bridge using `pymavlink`. Receives vehicle telemetry and publishes ROS 2 vehicle-state topics. Subscribes to `/navigation/cmd_vel`; velocity transmission is disabled by default. |
| `drone_bringup`    | Gazebo Sim bringup launch file. Starts Gazebo and a bridge for the simulation `/clock` topic.                                                                                             |

Install the workspace tools and Gazebo packages:

```bash
sudo apt update
sudo apt install -y \
    python3-colcon-common-extensions \
    python3-pymavlink \
    ros-jazzy-ros-gz-sim \
    ros-jazzy-ros-gz-bridge
```

## Build the workspace

```bash
cd ~/autonomous-drone-ws
source /opt/ros/jazzy/setup.bash

rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

For every new terminal, source the ROS 2 installation and workspace overlay:

```bash
source /opt/ros/jazzy/setup.bash
source ~/autonomous-drone-ws/install/setup.bash
```

## Launch the implemented packages

### 1. `drone_interfaces`

This package contains message definitions and does not have a runtime node to launch. After building and sourcing the workspace, inspect the custom message with:

```bash
ros2 interface show drone_interfaces/msg/DroneState
```

### 2. `drone_teleop`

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

### 3. `drone_mavlink`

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

| Topic                | Message type                       | Content                                                                              |
| -------------------- | ---------------------------------- | ------------------------------------------------------------------------------------ |
| `/drone/state`       | `drone_interfaces/msg/DroneState`  | Connection/armed state, flight mode, orientation quaternion, and battery percentage. |
| `/drone/attitude`    | `geometry_msgs/msg/Vector3Stamped` | Roll, pitch, and yaw in radians.                                                     |
| `/drone/flight_mode` | `std_msgs/msg/String`              | Current flight mode.                                                                 |

It subscribes to `/navigation/cmd_vel` (`geometry_msgs/msg/TwistStamped`). The message must use `base_link` as its frame.

**Safety default:** `enable_velocity_commands` is intended to keep `false`. The bridge will not transmit velocity setpoints unless this parameter is explicitly enabled. Keep it disabled unless performing a controlled SITL test with the command path and failsafe behavior understood. This README does not provide a real-flight enablement procedure.

To inspect telemetry:

```bash
ros2 topic echo /drone/state
```

### 4. `drone_bringup`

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

## Current progress

- Created the ROS 2 workspace and the four packages listed above.
- Added the custom `DroneState.msg` interface.
- Implemented keyboard teleoperation and publishing on `/navigation/cmd_vel`.
- Implemented the MAVLink backend and ROS 2 bridge for vehicle heartbeat, attitude, flight mode, armed/connection state, and battery telemetry.
- Added FLU-to-FRD velocity conversion, command validation, a command watchdog, and a `BRAKE` mode request in the MAVLink bridge. Velocity-command transmission remains disabled by default.
- Added the Gazebo Sim bringup launch file and `/clock` bridge.
- Documented shared ROS 2 topic names, coordinate frames, and naming conventions in `docs/shared_topics_and_names.md`.
