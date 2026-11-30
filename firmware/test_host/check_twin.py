#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host check of the model on the Pi against the firmware.

Reads the poses printed by twin_poses (firmware kinematics and gait) from stdin, moves the URDF
of hg_description to the same joint angles, and compares where each foot ends up. The joint
values given to the URDF are the firmware angles in radians, exactly what the bridge publishes
on /joint_states, so this also checks the URDF's joint axes and zero poses. It checks the URDF
joint limits against the firmware limits too.

Run with firmware/test_host/run_tests.sh. Needs the xacro Python module: it comes with ROS 2
(source /opt/ros/jazzy/setup.bash), or `pip install xacro`.
"""

from __future__ import annotations

import math
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
XACRO_FILE = REPO_ROOT / "ros2_ws" / "src" / "hg_description" / "urdf" / "hg.urdf.xacro"
TOLERANCE_MM = 1.0
LIMIT_TOLERANCE_DEG = 0.001


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def apply(rotation, vector):
    return [sum(rotation[i][k] * vector[k] for k in range(3)) for i in range(3)]


def rotation_rpy(roll, pitch, yaw):
    """URDF rpy: fixed-axis roll about x, then pitch about y, then yaw about z."""
    cr, sr, cp, sp, cy, sy = (
        math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw),
        math.sin(yaw),
    )
    rx = [[1, 0, 0], [0, cr, -sr], [0, sr, cr]]
    ry = [[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]]
    rz = [[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]]
    return matmul(rz, matmul(ry, rx))


def rotation_axis(axis, angle):
    """Rotation by `angle` about the unit vector `axis` (Rodrigues)."""
    x, y, z = axis
    c, s, t = math.cos(angle), math.sin(angle), 1.0 - math.cos(angle)
    return [
        [t * x * x + c, t * x * y - s * z, t * x * z + s * y],
        [t * x * y + s * z, t * y * y + c, t * y * z - s * x],
        [t * x * z - s * y, t * y * z + s * x, t * z * z + c],
    ]


def load_urdf() -> dict:
    """Returns {child link: joint data} of the URDF made from the xacro file."""
    try:
        import xacro
    except ImportError:
        sys.exit("check_twin: no xacro Python module (source ROS 2, or pip install xacro)")
    root = ET.fromstring(xacro.process_file(str(XACRO_FILE)).toxml())
    joints = {}
    for joint in root.findall("joint"):
        origin = joint.find("origin")
        axis = joint.find("axis")
        limit = joint.find("limit")
        joints[joint.find("child").get("link")] = {
            "name": joint.get("name"),
            "type": joint.get("type"),
            "parent": joint.find("parent").get("link"),
            "xyz": [float(v) for v in origin.get("xyz", "0 0 0").split()],
            "rpy": [float(v) for v in origin.get("rpy", "0 0 0").split()],
            "axis": [float(v) for v in axis.get("xyz").split()] if axis is not None else None,
            "lower": float(limit.get("lower")) if limit is not None else None,
            "upper": float(limit.get("upper")) if limit is not None else None,
        }
    return joints


def link_position(joints: dict, link: str, values: dict) -> list[float]:
    """Position of a link's origin in base_link, in metres, for the given joint values (rad)."""
    chain = []
    while link != "base_link":
        chain.append(joints[link])
        link = joints[link]["parent"]
    rotation = [[1, 0, 0], [0, 1, 0], [0, 0, 1]]
    position = [0.0, 0.0, 0.0]
    for joint in reversed(chain):
        offset = apply(rotation, joint["xyz"])
        position = [position[i] + offset[i] for i in range(3)]
        rotation = matmul(rotation, rotation_rpy(*joint["rpy"]))
        if joint["type"] == "revolute":
            rotation = matmul(rotation, rotation_axis(joint["axis"], values[joint["name"]]))
    return position


def main() -> int:
    joints = load_urdf()
    by_name = {joint["name"]: joint for joint in joints.values()}
    failures = 0
    worst_mm = 0.0
    feet = 0
    for line in sys.stdin:
        fields = line.split()
        if not fields:
            continue
        if fields[0] == "limits":
            hip_min, hip_max, knee_min, knee_max = (float(v) for v in fields[1:5])
            for leg in ("fl", "fr", "rl", "rr"):
                for kind, lower, upper in (("hip", hip_min, hip_max), ("knee", knee_min, knee_max)):
                    joint = by_name.get(f"{leg}_{kind}_joint")
                    ok = (
                        joint is not None
                        and abs(math.degrees(joint["lower"]) - lower) <= LIMIT_TOLERANCE_DEG
                        and abs(math.degrees(joint["upper"]) - upper) <= LIMIT_TOLERANCE_DEG
                    )
                    if not ok:
                        failures += 1
                        print(f"check_twin: {leg}_{kind}_joint: limits differ from the firmware")
        elif fields[0] == "pose":
            name, leg = fields[1], fields[2]
            hip_deg, knee_deg = float(fields[3]), float(fields[4])
            firmware_mm = [float(v) for v in fields[5:8]]
            # The bridge publishes the firmware angles in radians, without any conversion.
            values = {
                f"{leg}_hip_joint": math.radians(hip_deg),
                f"{leg}_knee_joint": math.radians(knee_deg),
            }
            urdf_mm = [1000.0 * v for v in link_position(joints, f"{leg}_foot", values)]
            error = math.dist(firmware_mm, urdf_mm)
            worst_mm = max(worst_mm, error)
            feet += 1
            if error > TOLERANCE_MM:
                failures += 1
                print(
                    f"check_twin: {name} {leg}: firmware foot {firmware_mm} mm, "
                    f"URDF foot {[round(v, 3) for v in urdf_mm]} mm, {error:.3f} mm apart"
                )
    if feet == 0:
        failures += 1
        print("check_twin: no poses on stdin")
    print(f"twin check: {feet} feet compared, worst {worst_mm:.4f} mm, {failures} failures")
    return 0 if failures == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
