#!/usr/bin/env python3
"""
Portable CAD-to-STL Extraction & LOD Mesh Generator for NIDAR Drone.

Takes the raw combined CAD export `nidar UD.stl` (in millimeters with an
as-exported coordinate offset) and:
  1. Applies the CAD alignment offset (+47.82, -213.82, +23.67) mm so the
     airframe center lies at (0, 0, 0) in REP-103 FLU coordinates.
  2. Identifies propellers, motors, RGB USB webcam (416 tris), and YDLIDAR
     Mini Plus (372 tris) via connected-component analysis so zero sensor
     geometry remains duplicated inside base_link.stl or payload.stl.
  3. Separates landing gear, battery pack, payload mount, and airframe.
  4. Exports SI-meter binary STL files to meshes/visual/ and voxel-decimated
     low-poly STL files to meshes/collision/.

Usage:
  python3 extract_meshes.py [--input /path/to/nidar\\ UD.stl]
"""

import argparse
from collections import defaultdict
import math
import os
from pathlib import Path
import struct
import sys


# Alignment shift restoring CAD geometric origin to base_link (0, 0, 0) in mm
OFFSET_MM = (47.82, -213.82, 23.67)

# Component frame origins in base_link frame (millimeters)
FRAME_ORIGINS_MM = {
    "base_link": (0.0, 0.0, 0.0),
    "landing_gear": (0.0, 0.0, 0.0),
    "battery": (0.0, 0.0, -52.5),
    "payload": (105.0, 0.0, -19.75),
    "camera": (105.0, 0.0, -10.0),
    "lidar": (-40.0, 0.0, 151.5),
    "motors": [
        (145.0, -145.0, 33.0),   # M1 Front-Right
        (-145.0, 145.0, 33.0),   # M2 Rear-Left
        (145.0, 145.0, 33.0),    # M3 Front-Left
        (-145.0, -145.0, 33.0),  # M4 Rear-Right
    ],
    "propellers": [
        (145.0, -145.0, 48.0),   # M1 Front-Right
        (-145.0, 145.0, 48.0),   # M2 Rear-Left
        (145.0, 145.0, 48.0),    # M3 Front-Left
        (-145.0, -145.0, 48.0),  # M4 Rear-Right
    ],
}


def find_default_input(pkg_dir: Path) -> Path:
    """Locate nidar UD.stl in common relative handover/workspace paths."""
    candidates = [
        pkg_dir.parent / "original_assets" / "nidar UD.stl",
        pkg_dir.parent / "nidar UD.stl",
        pkg_dir / "nidar UD.stl",
    ]
    for c in candidates:
        if c.is_file():
            return c
    raise FileNotFoundError(
        "Could not locate 'nidar UD.stl'. Pass --input /path/to/nidar\\ UD.stl"
    )


def quad_sort_key(item):
    """Order M1 (FR), M2 (RL), M3 (FL), M4 (RR) matching PX4 Quad X."""
    _, x, y, _ = item
    if x > 0 and y < 0:
        return 1
    if x < 0 and y > 0:
        return 2
    if x > 0 and y > 0:
        return 3
    return 4


def write_binary_stl(filepath: Path, data: bytes, tri_indices, center_mm):
    """Write high-detail SI-meter visual STL relative to component origin."""
    ox, oy, oz = center_mm
    tri_list = sorted(tri_indices)
    with open(filepath, "wb") as f:
        header = (
            f"NIDAR Drone Visual Mesh: {filepath.name}".ljust(80)[:80].encode("ascii")
        )
        f.write(header)
        f.write(struct.pack("<I", len(tri_list)))
        for t in tri_list:
            vals = struct.unpack("<12fH", data[t * 50 : (t + 1) * 50])
            v1x = (vals[3] + OFFSET_MM[0] - ox) * 0.001
            v1y = (vals[4] + OFFSET_MM[1] - oy) * 0.001
            v1z = (vals[5] + OFFSET_MM[2] - oz) * 0.001
            v2x = (vals[6] + OFFSET_MM[0] - ox) * 0.001
            v2y = (vals[7] + OFFSET_MM[1] - oy) * 0.001
            v2z = (vals[8] + OFFSET_MM[2] - oz) * 0.001
            v3x = (vals[9] + OFFSET_MM[0] - ox) * 0.001
            v3y = (vals[10] + OFFSET_MM[1] - oy) * 0.001
            v3z = (vals[11] + OFFSET_MM[2] - oz) * 0.001

            ax, ay, az = v2x - v1x, v2y - v1y, v2z - v1z
            bx, by, bz = v3x - v1x, v3y - v1y, v3z - v1z
            cx = ay * bz - az * by
            cy = az * bx - ax * bz
            cz = ax * by - ay * bx
            norm = math.sqrt(cx * cx + cy * cy + cz * cz)
            nx, ny, nz = (cx / norm, cy / norm, cz / norm) if norm > 1e-9 else (0.0, 0.0, 1.0)
            f.write(
                struct.pack(
                    "<12fH", nx, ny, nz, v1x, v1y, v1z, v2x, v2y, v2z, v3x, v3y, v3z, 0
                )
            )
    return len(tri_list)


def write_collision_stl(filepath: Path, data: bytes, tri_indices, center_mm, cell_size=0.006):
    """Write voxel-decimated low-poly SI-meter collision STL."""
    ox, oy, oz = center_mm
    tri_list = sorted(tri_indices)
    pts_m = []
    for t in tri_list:
        vals = struct.unpack("<12fH", data[t * 50 : (t + 1) * 50])
        v1 = (
            (vals[3] + OFFSET_MM[0] - ox) * 0.001,
            (vals[4] + OFFSET_MM[1] - oy) * 0.001,
            (vals[5] + OFFSET_MM[2] - oz) * 0.001,
        )
        v2 = (
            (vals[6] + OFFSET_MM[0] - ox) * 0.001,
            (vals[7] + OFFSET_MM[1] - oy) * 0.001,
            (vals[8] + OFFSET_MM[2] - oz) * 0.001,
        )
        v3 = (
            (vals[9] + OFFSET_MM[0] - ox) * 0.001,
            (vals[10] + OFFSET_MM[1] - oy) * 0.001,
            (vals[11] + OFFSET_MM[2] - oz) * 0.001,
        )
        pts_m.append((v1, v2, v3))

    grid = {}

    def quantize(p):
        k = (round(p[0] / cell_size), round(p[1] / cell_size), round(p[2] / cell_size))
        if k not in grid:
            grid[k] = (k[0] * cell_size, k[1] * cell_size, k[2] * cell_size)
        return grid[k]

    simplified = []
    seen = set()
    for v1, v2, v3 in pts_m:
        p1, p2, p3 = quantize(v1), quantize(v2), quantize(v3)
        if p1 != p2 and p2 != p3 and p3 != p1:
            key = tuple(sorted((p1, p2, p3)))
            if key not in seen:
                seen.add(key)
                simplified.append((p1, p2, p3))

    with open(filepath, "wb") as f:
        header = (
            f"NIDAR Drone Collision Mesh: {filepath.name}".ljust(80)[:80].encode("ascii")
        )
        f.write(header)
        f.write(struct.pack("<I", len(simplified)))
        for p1, p2, p3 in simplified:
            ax, ay, az = p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]
            bx, by, bz = p3[0] - p1[0], p3[1] - p1[1], p3[2] - p1[2]
            cx = ay * bz - az * by
            cy = az * bx - ax * bz
            cz = ax * by - ay * bx
            norm = math.sqrt(cx * cx + cy * cy + cz * cz)
            nx, ny, nz = (cx / norm, cy / norm, cz / norm) if norm > 1e-9 else (0.0, 0.0, 1.0)
            f.write(
                struct.pack(
                    "<12fH", nx, ny, nz, p1[0], p1[1], p1[2], p2[0], p2[1], p2[2], p3[0], p3[1], p3[2], 0
                )
            )
    return len(simplified)


def main():
    pkg_dir = Path(__file__).resolve().parent.parent
    parser = argparse.ArgumentParser(description="Extract NIDAR drone component STLs")
    parser.add_argument("--input", type=Path, default=None, help="Path to nidar UD.stl")
    args = parser.parse_args()

    input_stl = args.input if args.input else find_default_input(pkg_dir)
    vis_dir = pkg_dir / "meshes" / "visual"
    col_dir = pkg_dir / "meshes" / "collision"
    vis_dir.mkdir(parents=True, exist_ok=True)
    col_dir.mkdir(parents=True, exist_ok=True)

    with open(input_stl, "rb") as f:
        f.seek(84)
        data = f.read()

    count = len(data) // 50
    print(f"Loaded {count} triangles from {input_stl}")

    # Connected component union-find (0.01 mm tolerance)
    parent = list(range(count))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    def union(i, j):
        ri, rj = find(i), find(j)
        if ri != rj:
            parent[ri] = rj

    tri_verts = []
    vert_to_tri = defaultdict(list)
    for t in range(count):
        vals = struct.unpack("<12fH", data[t * 50 : (t + 1) * 50])
        v1 = (round(vals[3] + OFFSET_MM[0], 2), round(vals[4] + OFFSET_MM[1], 2), round(vals[5] + OFFSET_MM[2], 2))
        v2 = (round(vals[6] + OFFSET_MM[0], 2), round(vals[7] + OFFSET_MM[1], 2), round(vals[8] + OFFSET_MM[2], 2))
        v3 = (round(vals[9] + OFFSET_MM[0], 2), round(vals[10] + OFFSET_MM[1], 2), round(vals[11] + OFFSET_MM[2], 2))
        tri_verts.append((v1, v2, v3))
        for v in (v1, v2, v3):
            for nt in vert_to_tri[v]:
                union(t, nt)
            vert_to_tri[v].append(t)

    groups = defaultdict(list)
    for t in range(count):
        groups[find(t)].append(t)

    prop_groups = []
    motor_groups = []
    camera_tris = set()
    lidar_tris = set()

    for _, tris in groups.items():
        n = len(tris)
        pts = [tri_verts[t][i] for t in tris for i in range(3)]
        xs = [p[0] for p in pts]
        ys = [p[1] for p in pts]
        zs = [p[2] for p in pts]
        cx = (min(xs) + max(xs)) / 2.0
        cy = (min(ys) + max(ys)) / 2.0
        cz = (min(zs) + max(zs)) / 2.0

        if n == 632:
            prop_groups.append((n, sum(xs) / len(xs), sum(ys) / len(ys), tris))
        elif n == 304:
            motor_groups.append((n, sum(xs) / len(xs), sum(ys) / len(ys), tris))
        elif n == 416 and 100 < cx < 115 and abs(cy) < 5 and -15 < cz < -5:
            camera_tris.update(tris)
        elif n == 372 and -45 < cx < -35 and abs(cy) < 5 and 140 < cz < 155:
            lidar_tris.update(tris)

    assert len(prop_groups) == 4, f"Expected 4 propellers, found {len(prop_groups)}"
    assert len(motor_groups) == 4, f"Expected 4 motors, found {len(motor_groups)}"
    assert len(camera_tris) == 416, f"Expected 416 camera tris, got {len(camera_tris)}"
    assert len(lidar_tris) == 372, f"Expected 372 lidar tris, got {len(lidar_tris)}"

    prop_groups.sort(key=quad_sort_key)
    motor_groups.sort(key=quad_sort_key)

    prop_tri_set = {t for _, _, _, tris in prop_groups for t in tris}
    motor_tri_set = {t for _, _, _, tris in motor_groups for t in tris}

    landing_gear_tris = set()
    battery_tris = set()
    payload_tris = set()
    airframe_tris = set()

    for t in range(count):
        if t in prop_tri_set or t in motor_tri_set or t in camera_tris or t in lidar_tris:
            continue

        v1, v2, v3 = tri_verts[t]
        cx = (v1[0] + v2[0] + v3[0]) / 3.0
        cy = (v1[1] + v2[1] + v3[1]) / 3.0
        cz = (v1[2] + v2[2] + v3[2]) / 3.0

        is_lg = False
        if cz < -21.0:
            for sx in (-84, 84):
                for sy in (-57, 57):
                    if (cx - sx) ** 2 + (cy - sy) ** 2 < 38 ** 2:
                        is_lg = True
                        break
            if not is_lg:
                for sx in (-78, 78):
                    for sy in (-40, -31, 31, 40):
                        if (cx - sx) ** 2 + (cy - sy) ** 2 < 24 ** 2:
                            is_lg = True
                            break
        if is_lg:
            landing_gear_tris.add(t)
            continue

        if cz < -25.0 and abs(cx) <= 95.0 and abs(cy) <= 45.0:
            battery_tris.add(t)
            continue

        if cx >= 75.0 and abs(cy) <= 45.0 and cz < 15.0:
            payload_tris.add(t)
            continue

        airframe_tris.add(t)

    exports = [
        ("base_link.stl", airframe_tris, FRAME_ORIGINS_MM["base_link"], 0.010),
        ("landing_gear.stl", landing_gear_tris, FRAME_ORIGINS_MM["landing_gear"], 0.008),
        ("battery.stl", battery_tris, FRAME_ORIGINS_MM["battery"], 0.008),
        ("payload.stl", payload_tris, FRAME_ORIGINS_MM["payload"], 0.006),
        ("camera.stl", camera_tris, FRAME_ORIGINS_MM["camera"], 0.005),
        ("lidar.stl", lidar_tris, FRAME_ORIGINS_MM["lidar"], 0.005),
    ]
    for i, (_, _, _, tris) in enumerate(motor_groups):
        exports.append((f"motor_{i+1}.stl", tris, FRAME_ORIGINS_MM["motors"][i], 0.005))
    for i, (_, _, _, tris) in enumerate(prop_groups):
        exports.append((f"propeller_{i+1}.stl", tris, FRAME_ORIGINS_MM["propellers"][i], 0.006))

    total_vis = 0
    for fname, tris, offset, cell in exports:
        vn = write_binary_stl(vis_dir / fname, data, tris, offset)
        cn = write_collision_stl(col_dir / fname, data, tris, offset, cell_size=cell)
        total_vis += vn
        print(f"  {fname:16s}: visual={vn:6d} tris | collision={cn:5d} tris")

    assert total_vis == count, f"Triangle conservation failed: {total_vis} != {count}"
    print(f"\nExtraction complete: {total_vis}/{count} triangles strictly partitioned (0 duplicates).")
    return 0


if __name__ == "__main__":
    sys.exit(main())
