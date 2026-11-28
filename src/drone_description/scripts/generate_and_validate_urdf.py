#!/usr/bin/env python3
# DEPRECATED (v1.1.0): xacro is the source of truth. This generator still writes the v1.0.0 masses and has no electronics link. Do not use it to overwrite urdf/drone.urdf.
"""
Portable Offline Xacro-to-URDF Generator and Structural Validator for NIDAR Drone.

Reproduces Xacro expansion cleanly without requiring ROS installed, writes
urdf/drone.urdf, and executes a 10-point structural, geometric, kinematic,
sensor-frame, and inertial validation suite.

Note: On a machine with ROS 2 Humble installed, you can also regenerate via:
    ros2 run xacro xacro urdf/drone.urdf.xacro > urdf/drone.urdf
"""

import math
import os
from pathlib import Path
import re
import struct
import sys
import xml.etree.ElementTree as ET


PKG_DIR = Path(__file__).resolve().parent.parent


def expand_xacro_offline(pkg_dir: Path) -> str:
    """Expand Xacro properties and macros into standalone URDF XML."""
    urdf_dir = pkg_dir / "urdf"
    materials_src = (urdf_dir / "materials.xacro").read_text()
    inertials_src = (urdf_dir / "inertials.xacro").read_text()
    main_src = (urdf_dir / "drone.urdf.xacro").read_text()

    props = {}
    for m in re.finditer(r'<xacro:property\s+name="(\w+)"\s+value="([^"]+)"', inertials_src):
        props[m.group(1)] = float(m.group(2))
    for m in re.finditer(r'<xacro:property\s+name="(\w+)"\s+value="([^"]+)"', main_src):
        try:
            props[m.group(1)] = float(m.group(2))
        except ValueError:
            props[m.group(1)] = m.group(2)

    def fmt(val, precision=10):
        if isinstance(val, float):
            s = f"{val:.{precision}f}".rstrip("0").rstrip(".")
            return "0" if s == "-0" else s
        return str(val)

    def box_inertia_xml(m, x, y, z, xyz="0 0 0", rpy="0 0 0", indent="    "):
        m, x, y, z = float(m), float(x), float(y), float(z)
        ixx = (1.0 / 12.0) * m * (y * y + z * z)
        iyy = (1.0 / 12.0) * m * (x * x + z * z)
        izz = (1.0 / 12.0) * m * (x * x + y * y)
        return [
            f"{indent}<inertial>",
            f'{indent}  <origin xyz="{xyz}" rpy="{rpy}" />',
            f'{indent}  <mass value="{fmt(m)}" />',
            f'{indent}  <inertia ixx="{fmt(ixx)}" ixy="0.0" ixz="0.0"',
            f'{indent}           iyy="{fmt(iyy)}" iyz="0.0"',
            f'{indent}           izz="{fmt(izz)}" />',
            f"{indent}</inertial>",
        ]

    def cylinder_inertia_xml(m, r, h, xyz="0 0 0", rpy="0 0 0", indent="    "):
        m, r, h = float(m), float(r), float(h)
        ixx = (1.0 / 12.0) * m * (3.0 * r * r + h * h)
        izz = 0.5 * m * r * r
        return [
            f"{indent}<inertial>",
            f'{indent}  <origin xyz="{xyz}" rpy="{rpy}" />',
            f'{indent}  <mass value="{fmt(m)}" />',
            f'{indent}  <inertia ixx="{fmt(ixx)}" ixy="0.0" ixz="0.0"',
            f'{indent}           iyy="{fmt(ixx)}" iyz="0.0"',
            f'{indent}           izz="{fmt(izz)}" />',
            f"{indent}</inertial>",
        ]

    def custom_inertia_xml(
        m, ixx, iyy, izz, ixy="0.0", ixz="0.0", iyz="0.0", xyz="0 0 0", rpy="0 0 0", indent="    "
    ):
        return [
            f"{indent}<inertial>",
            f'{indent}  <origin xyz="{xyz}" rpy="{rpy}" />',
            f'{indent}  <mass value="{m}" />',
            f'{indent}  <inertia ixx="{ixx}" ixy="{ixy}" ixz="{ixz}"',
            f'{indent}           iyy="{iyy}" iyz="{iyz}"',
            f'{indent}           izz="{izz}" />',
            f"{indent}</inertial>",
        ]

    total_mass = (
        props["mass_base_airframe"]
        + props["mass_landing_gear"]
        + props["mass_battery"]
        + props["mass_payload"]
        + props["mass_camera"]
        + props["mass_lidar"]
        + 4.0 * (props["mass_motor"] + props["mass_propeller"])
    )

    lines = [
        '<?xml version="1.0"?>',
        '<robot name="nidar_drone">',
        "",
        "  <!-- ================================================================ -->",
        "  <!-- NIDAR Ducted Quadcopter Robot Description                        -->",
        "  <!-- Standard: ROS 2 Humble / REP-103 FLU Convention                  -->",
        "  <!-- Coordinate Alignment: +X = Forward, +Y = Left, +Z = Up          -->",
        f"  <!-- Total Configured Mass: {total_mass:.3f} kg (Estimates + Placeholders)     -->",
        "  <!-- Generated from drone.urdf.xacro (use_mesh_collision:=false)      -->",
        "  <!-- ================================================================ -->",
        "",
    ]

    mat_root = ET.fromstring(materials_src.replace('xmlns:xacro="http://www.ros.org/wiki/xacro"', ""))
    for mat in mat_root.findall("material"):
        name = mat.get("name")
        rgba = mat.find("color").get("rgba")
        lines.extend([
            f'  <material name="{name}">',
            f'    <color rgba="{rgba}"/>',
            "  </material>",
        ])
    lines.append("")

    # 1. base_footprint
    lines.extend([
        '  <link name="base_footprint" />',
        "",
        '  <joint name="base_footprint_joint" type="fixed">',
        '    <parent link="base_footprint" />',
        '    <child link="base_link" />',
        '    <origin xyz="0 0 0.135" rpy="0 0 0" />',
        "  </joint>",
        "",
    ])

    # 2. base_link
    lines.extend([
        '  <link name="base_link">',
        "    <visual>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <mesh filename="package://drone_description/meshes/visual/base_link.stl" scale="1 1 1" />',
        "      </geometry>",
        '      <material name="carbon_fiber" />',
        "    </visual>",
        "    <collision>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <box size="0.180 0.150 0.042" />',
        "      </geometry>",
        "    </collision>",
    ])

    for ax, ay, az, ayaw in [
        (0.0725, -0.0725, 0.028, -0.7854),
        (-0.0725, 0.0725, 0.028, -0.7854),
        (0.0725, 0.0725, 0.028, 0.7854),
        (-0.0725, -0.0725, 0.028, 0.7854),
    ]:
        lines.extend([
            "    <collision>",
            f'      <origin xyz="{ax} {ay} {az}" rpy="0 0 {ayaw}" />',
            '      <geometry><box size="0.190 0.045 0.016" /></geometry>',
            "    </collision>",
        ])

    r_mid = 0.137
    angles = [0, 0.7854, 1.5708, 2.3562, 3.1416, -2.3562, -1.5708, -0.7854]
    cos_vals = [1.0, 0.7071, 0.0, -0.7071, -1.0, -0.7071, 0.0, 0.7071]
    sin_vals = [0.0, 0.7071, 1.0, 0.7071, 0.0, -0.7071, -1.0, -0.7071]
    for dx, dy, dz in [(0.145, -0.145, 0.046), (-0.145, 0.145, 0.046), (0.145, 0.145, 0.046), (-0.145, -0.145, 0.046)]:
        for i in range(8):
            sx = dx + r_mid * cos_vals[i]
            sy = dy + r_mid * sin_vals[i]
            lines.extend([
                "    <collision>",
                f'      <origin xyz="{fmt(sx, 4)} {fmt(sy, 4)} {dz}" rpy="0 0 {angles[i]}" />',
                '      <geometry><box size="0.010 0.113 0.032" /></geometry>',
                "    </collision>",
            ])

    lines.extend(box_inertia_xml(props["mass_base_airframe"], 0.574, 0.574, 0.197, "0.0 0.0 0.0310"))
    lines.extend(["  </link>", ""])

    # 3. landing_gear_link
    lines.extend([
        '  <joint name="landing_gear_joint" type="fixed">',
        '    <parent link="base_link" />',
        '    <child link="landing_gear_link" />',
        '    <origin xyz="0 0 0" rpy="0 0 0" />',
        "  </joint>",
        "",
        '  <link name="landing_gear_link">',
        "    <visual>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <mesh filename="package://drone_description/meshes/visual/landing_gear.stl" scale="1 1 1" />',
        "      </geometry>",
        '      <material name="landing_gear_mat" />',
        "    </visual>",
        "    <collision>",
        '      <origin xyz="0.0098 0 -0.0672" rpy="0 0 0" />',
        "      <geometry>",
        '        <box size="0.176 0.144 0.123" />',
        "      </geometry>",
        "    </collision>",
    ])
    lines.extend(box_inertia_xml(props["mass_landing_gear"], 0.176, 0.144, 0.123, "0.0098 0.0 -0.0672"))
    lines.extend(["  </link>", ""])

    # 4. battery_link
    lines.extend([
        '  <joint name="battery_joint" type="fixed">',
        '    <parent link="base_link" />',
        '    <child link="battery_link" />',
        '    <origin xyz="0 0 -0.0525" rpy="0 0 0" />',
        "  </joint>",
        "",
        '  <link name="battery_link">',
        "    <visual>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <mesh filename="package://drone_description/meshes/visual/battery.stl" scale="1 1 1" />',
        "      </geometry>",
        '      <material name="battery_casing" />',
        "    </visual>",
        "    <collision>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <box size="0.180 0.060 0.050" />',
        "      </geometry>",
        "    </collision>",
    ])
    lines.extend(box_inertia_xml(props["mass_battery"], 0.180, 0.060, 0.050))
    lines.extend(["  </link>", ""])

    # 5. payload_link
    lines.extend([
        '  <joint name="payload_joint" type="fixed">',
        '    <parent link="base_link" />',
        '    <child link="payload_link" />',
        '    <origin xyz="0.105 0 -0.01975" rpy="0 0 0" />',
        "  </joint>",
        "",
        '  <link name="payload_link">',
        "    <visual>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <mesh filename="package://drone_description/meshes/visual/payload.stl" scale="1 1 1" />',
        "      </geometry>",
        '      <material name="payload_mount" />',
        "    </visual>",
        "    <collision>",
        '      <origin xyz="-0.0062 0 -0.0052" rpy="0 0 0" />',
        "      <geometry>",
        '        <box size="0.050 0.080 0.050" />',
        "      </geometry>",
        "    </collision>",
    ])
    lines.extend(box_inertia_xml(props["mass_payload"], 0.050, 0.080, 0.050, "-0.0062 0.0 -0.0052"))
    lines.extend(["  </link>", ""])

    # 5b. RGB USB Webcam
    lines.extend([
        "  <!-- RGB USB Webcam (Extracted from CAD; unverified placeholder mass) -->",
        '  <joint name="camera_joint" type="fixed">',
        '    <parent link="payload_link" />',
        '    <child link="camera_link" />',
        '    <origin xyz="0.0 0.0 0.00975" rpy="0 0 0" />',
        "  </joint>",
        "",
        '  <link name="camera_link">',
        "    <visual>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <mesh filename="package://drone_description/meshes/visual/camera.stl" scale="1 1 1" />',
        "      </geometry>",
        '      <material name="camera_body" />',
        "    </visual>",
        "    <collision>",
        '      <origin xyz="0.003 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <box size="0.035 0.070 0.045" />',
        "      </geometry>",
        "    </collision>",
    ])
    lines.extend(box_inertia_xml(props["mass_camera"], 0.035, 0.070, 0.045, "0.003 0.0 0.0"))
    lines.extend([
        "  </link>",
        "",
        "  <!-- Camera Optical Frame: +Z forward, +X right, +Y down (REP-103) -->",
        '  <joint name="camera_optical_joint" type="fixed">',
        '    <parent link="camera_link" />',
        '    <child link="camera_optical_frame" />',
        '    <origin xyz="0.0205 0 0" rpy="-1.57079632679 0 -1.57079632679" />',
        "  </joint>",
        "",
        '  <link name="camera_optical_frame" />',
        "",
    ])

    # 5c. YDLIDAR Mini Plus
    lines.extend([
        "  <!-- YDLIDAR Mini Plus (Extracted from CAD; unverified placeholder mass) -->",
        '  <joint name="lidar_joint" type="fixed">',
        '    <parent link="base_link" />',
        '    <child link="lidar_link" />',
        '    <origin xyz="-0.040 0 0.1515" rpy="0 0 0" />',
        "  </joint>",
        "",
        '  <link name="lidar_link">',
        "    <visual>",
        '      <origin xyz="0 0 0" rpy="0 0 0" />',
        "      <geometry>",
        '        <mesh filename="package://drone_description/meshes/visual/lidar.stl" scale="1 1 1" />',
        "      </geometry>",
        '      <material name="lidar_body" />',
        "    </visual>",
        "    <collision>",
        '      <origin xyz="0 0 -0.0045" rpy="0 0 0" />',
        "      <geometry>",
        '        <cylinder radius="0.0195" length="0.034" />',
        "      </geometry>",
        "    </collision>",
    ])
    lines.extend(cylinder_inertia_xml(props["mass_lidar"], 0.0195, 0.034, "0.0 0.0 -0.0045"))
    lines.extend(["  </link>", ""])

    # 6. Four motors + propellers
    motors = [
        ("motor_1", "base_link", 0.145, -0.145, 0.033, int(props["m1_dir"]), "prop_front_red", 0.00006698, 0.00002340, 0.00009020, 0.00003857),
        ("motor_2", "base_link", -0.145, 0.145, 0.033, int(props["m2_dir"]), "prop_rear_black", 0.00006698, 0.00002340, 0.00009020, 0.00003857),
        ("motor_3", "base_link", 0.145, 0.145, 0.033, int(props["m3_dir"]), "prop_front_red", 0.00002347, 0.00006689, 0.00009019, -0.00003861),
        ("motor_4", "base_link", -0.145, -0.145, 0.033, int(props["m4_dir"]), "prop_rear_black", 0.00002347, 0.00006689, 0.00009019, -0.00003861),
    ]
    for i, (prefix, parent, mx, my, mz, rdir, pmat, ixx, iyy, izz, ixy) in enumerate(motors, start=1):
        lines.extend([
            f'  <joint name="{prefix}_motor_joint" type="fixed">',
            f'    <parent link="{parent}" />',
            f'    <child link="{prefix}_motor_link" />',
            f'    <origin xyz="{mx} {my} {mz}" rpy="0 0 0" />',
            "  </joint>",
            "",
            f'  <link name="{prefix}_motor_link">',
            "    <visual>",
            '      <origin xyz="0 0 0" rpy="0 0 0" />',
            "      <geometry>",
            f'        <mesh filename="package://drone_description/meshes/visual/motor_{i}.stl" scale="1 1 1" />',
            "      </geometry>",
            '      <material name="motor_bell" />',
            "    </visual>",
            "    <collision>",
            '      <origin xyz="0 0 0" rpy="0 0 0" />',
            "      <geometry>",
            '        <cylinder radius="0.014" length="0.041" />',
            "      </geometry>",
            "    </collision>",
        ])
        lines.extend(cylinder_inertia_xml(props["mass_motor"], 0.014, 0.041))
        lines.extend([
            "  </link>",
            "",
            f'  <joint name="{prefix}_propeller_joint" type="continuous">',
            f'    <parent link="{prefix}_motor_link" />',
            f'    <child link="{prefix}_propeller_link" />',
            '    <origin xyz="0 0 0.015" rpy="0 0 0" />',
            f'    <axis xyz="0 0 {rdir}" />',
            '    <limit effort="10.0" velocity="2500.0" />',
            '    <dynamics damping="0.001" friction="0.001" />',
            "  </joint>",
            "",
            f'  <link name="{prefix}_propeller_link">',
            "    <visual>",
            '      <origin xyz="0 0 0" rpy="0 0 0" />',
            "      <geometry>",
            f'        <mesh filename="package://drone_description/meshes/visual/propeller_{i}.stl" scale="1 1 1" />',
            "      </geometry>",
            f'      <material name="{pmat}" />',
            "    </visual>",
            "    <collision>",
            '      <origin xyz="0 0 0" rpy="0 0 0" />',
            "      <geometry>",
            '        <cylinder radius="0.1275" length="0.006" />',
            "      </geometry>",
            "    </collision>",
        ])
        lines.extend(custom_inertia_xml(fmt(props["mass_propeller"]), fmt(ixx), fmt(iyy), fmt(izz), fmt(ixy)))
        lines.extend(["  </link>", ""])

    lines.append("</robot>")
    return "\n".join(lines) + "\n"


def validate_urdf(urdf_str: str, pkg_dir: Path) -> bool:
    """Validate URDF structure, paths, sensors, tree connectivity, and inertias."""
    root = ET.fromstring(urdf_str)
    links = [l.get("name") for l in root.findall("link")]
    joints = root.findall("joint")
    joint_names = [j.get("name") for j in joints]

    assert len(links) == 16, f"Expected 16 links, got {len(links)}"
    assert len(set(links)) == 16, "Duplicate link names found"
    assert len(joint_names) == 15, f"Expected 15 joints, got {len(joint_names)}"
    assert len(set(joint_names)) == 15, "Duplicate joint names found"

    for req in ("camera_link", "camera_optical_frame", "lidar_link"):
        assert req in links, f"Missing required sensor link: {req}"

    children_of, parent_of = {}, {}
    for j in joints:
        p, c = j.find("parent").get("link"), j.find("child").get("link")
        children_of.setdefault(p, []).append(c)
        parent_of[c] = p

    roots = [l for l in links if l not in parent_of]
    assert roots == ["base_footprint"], f"Expected root ['base_footprint'], got {roots}"

    visited, queue = set(), list(roots)
    while queue:
        cur = queue.pop(0)
        visited.add(cur)
        queue.extend(children_of.get(cur, []))
    assert visited == set(links), f"Disconnected links: {set(links) - visited}"

    # Verify visual and xacro collision meshes resolve
    for elem in root.iter("mesh"):
        fname = elem.get("filename")
        rel = fname.replace("package://drone_description/", "")
        assert (pkg_dir / rel).is_file(), f"Missing mesh: {pkg_dir / rel}"
        assert elem.get("scale") == "1 1 1", f"Unexpected scale on {fname}"

    xacro_txt = (pkg_dir / "urdf" / "drone.urdf.xacro").read_text()
    for rel in re.findall(r"package://drone_description/(meshes/[^\s\"]+)", xacro_txt):
        assert (pkg_dir / rel).is_file(), f"Missing xacro-referenced mesh: {pkg_dir / rel}"

    # Verify optical frame orientation and LiDAR scan orientation
    for j in joints:
        if j.get("name") == "camera_optical_joint":
            rpy = [float(v) for v in j.find("origin").get("rpy").split()]
            assert abs(rpy[0] + math.pi / 2) < 1e-6 and abs(rpy[1]) < 1e-6 and abs(rpy[2] + math.pi / 2) < 1e-6
        if j.get("name") == "lidar_joint":
            rpy = [float(v) for v in j.find("origin").get("rpy").split()]
            assert all(abs(v) < 1e-6 for v in rpy)

    # Verify positive definiteness and triangle inequalities for all inertials
    total_mass = 0.0
    for l in root.findall("link"):
        iner = l.find("inertial")
        if iner is None:
            continue
        m = float(iner.find("mass").get("value"))
        total_mass += m
        ie = iner.find("inertia")
        ixx, iyy, izz = float(ie.get("ixx")), float(ie.get("iyy")), float(ie.get("izz"))
        ixy = float(ie.get("ixy", 0.0))
        assert m > 0 and ixx > 0 and iyy > 0 and izz > 0
        assert ixx * iyy - ixy * ixy > 0
        assert (ixx + iyy >= izz) and (ixx + izz >= iyy) and (iyy + izz >= ixx)

    print(f"PASS: 16 links, 15 joints, root='base_footprint', total_mass={total_mass:.4f} kg, all checks passed.")
    return True


def main():
    urdf_str = expand_xacro_offline(PKG_DIR)
    out_path = PKG_DIR / "urdf" / "drone.urdf"
    out_path.write_text(urdf_str)
    print(f"Regenerated {out_path} ({len(urdf_str)} bytes)")
    validate_urdf(urdf_str, PKG_DIR)
    return 0


if __name__ == "__main__":
    sys.exit(main())
