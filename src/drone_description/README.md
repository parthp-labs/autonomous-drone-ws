# NIDAR Drone Robot Description (`drone_description`)

ROS 2 Jazzy robot-description package for the NIDAR CAD-derived ducted quadcopter. It contains the URDF/Xacro model, visual and collision meshes, physical component links, sensor mounting frames, and an RViz visualization launch file.

The current description contains **16 links and 15 joints**. The physical URDF is rooted at `base_link`, in accordance with [Shared Topics, Frames & Naming Contract v1.1](../../docs/shared_topics_and_names.md).

## Package contents

- Modular Xacro: `urdf/drone.urdf.xacro`, `components.xacro`, `inertials.xacro`, and `materials.xacro`.
- Standalone generated URDF: `urdf/drone.urdf`.
- CAD-derived visual meshes and simplified collision meshes under `meshes/visual/` and `meshes/collision/`.
- Camera assembly and frames: `payload_link`, `camera_link`, and `camera_optical_frame`.
- LiDAR assembly and frames: `lidar_link` and `laser_frame`.
- Four motor and propeller assemblies with movable propeller joints.
- RViz configuration and `display.launch.py` for model visualization.

The model includes 14 visual STL meshes and 14 collision STL meshes. Collision geometry is configurable: `use_mesh_collision:=false` selects the faster primitive collision geometry where defined; `use_mesh_collision:=true` selects the detailed collision meshes.

## Coordinate frames

The physical robot-description tree is:

```text
base_link
├── battery_link
├── landing_gear_link
├── lidar_link
│   └── laser_frame
├── motor_1_motor_link
│   └── motor_1_propeller_link
├── motor_2_motor_link
│   └── motor_2_propeller_link
├── motor_3_motor_link
│   └── motor_3_propeller_link
├── motor_4_motor_link
│   └── motor_4_propeller_link
└── payload_link
    └── camera_link
        └── camera_optical_frame
```

`base_link` uses the FLU convention: +X forward, +Y left, +Z up. `camera_optical_frame` uses the ROS optical convention: +X right, +Y down, +Z forward.

At runtime, localization and odometry extend the robot-description tree with:

```text
map
└── odom
    └── base_link
```

The `map -> odom` and `odom -> base_link` transforms are runtime transforms; they are not fixed links in this URDF. Fixed component and sensor-mounting transforms are published by `robot_state_publisher`. Movable propeller-joint transforms require one selected `/joint_states` source for the active robot instance.

Sensor mounting values in the Xacro are CAD-derived starting values, not a substitute for physical calibration. In particular, verify that `laser_frame` matches the actual LiDAR measurement origin and scan convention, and validate the camera optical orientation with a known forward-facing image. Some sensor mass/inertia values are documented in the Xacro as placeholders because they have not been physically measured.

## Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- `xacro`
- `robot_state_publisher`
- `joint_state_publisher`
- `joint_state_publisher_gui` (for the GUI mode)
- RViz2

Install the ROS packages on Ubuntu 24.04 with ROS 2 Jazzy:

```bash
sudo apt update
sudo apt install -y \
  ros-jazzy-xacro \
  ros-jazzy-robot-state-publisher \
  ros-jazzy-joint-state-publisher \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-rviz2
```

When building the full workspace, install package-declared dependencies with `rosdep` from the workspace root:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
```

## Build

From the workspace root (the directory containing `src/`):

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select drone_description --symlink-install
source install/setup.bash
```

For a new terminal, source the ROS 2 installation and the workspace overlay:

```bash
source /opt/ros/jazzy/setup.bash
source /path/to/your/workspace/install/setup.bash
```

## Visualize in RViz

Launch RViz with the joint-state publisher GUI:

```bash
ros2 launch drone_description display.launch.py
```

The GUI provides sliders for movable joints during visualization. It is a development/visualization tool; it is not the source of physical propeller feedback or a flight-control interface.

To use the non-GUI joint-state publisher while RViz remains open:

```bash
ros2 launch drone_description display.launch.py gui:=false
```

### Launch arguments

| Argument | Default | Purpose |
|---|---|---|
| `model` | Installed `urdf/drone.urdf.xacro` | Xacro or URDF file to load. |
| `rviz_config` | Installed `rviz/drone.rviz` | RViz configuration file. |
| `gui` | `true` | `true` launches `joint_state_publisher_gui`; `false` launches `joint_state_publisher`. |
| `use_mesh_collision` | `false` | Selects detailed mesh collision geometry instead of the faster primitive geometry where available. |

Example using detailed collision meshes:

```bash
ros2 launch drone_description display.launch.py use_mesh_collision:=true
```

## Validate the description

Expand the Xacro into a temporary URDF:

```bash
xacro src/drone_description/urdf/drone.urdf.xacro \
  -o /tmp/nidar_drone_expanded.urdf
```

Check the URDF link/joint tree:

```bash
check_urdf /tmp/nidar_drone_expanded.urdf
```

The expected root link is `base_link`. The expected model has 16 links and 15 joints, including `lidar_link -> laser_frame` and the four movable propeller joints.

The repository also contains helper scripts under `scripts/` for URDF generation/validation and collision/inertial auditing. Run them from the package source directory and consult each script's arguments/help before use:

```bash
cd src/drone_description
python3 scripts/generate_and_validate_urdf.py
python3 scripts/audit_collisions_and_inertials.py
```

## Scope and limitations

This package currently provides a robot description and RViz visualization. **It does not, by itself, make the drone fly in Gazebo.** The current description does not provide Gazebo motor-thrust plugins, a complete flight-dynamics model, or active simulated camera/LiDAR sensor plugins. Those are separate simulation-integration tasks.

The CAD-derived mounting offsets, collision approximations, and placeholder inertial values must be validated for the physical hardware before hardware acceptance. The final Gazebo spawn pose/height must be selected after checking the collision geometry and landing-gear ground clearance; it is not encoded as a permanent `base_footprint` transform.

## Related project documentation

- [Shared Topics, Frames & Naming Contract v1.1](../../docs/shared_topics_and_names.md)
- [Assigned Engineering Milestones](../../docs/project_milestones.pdf)
