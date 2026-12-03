# SPDX-License-Identifier: Apache-2.0
"""Starts the Teensy bridge, robot_state_publisher with the hg_description model, the thermal
camera (thermal_node and thermal_detector), and foxglove_bridge for the live model in Foxglove
(WebSocket port 8765; needs ros-jazzy-foxglove-bridge; foxglove:=false leaves it out).

Example:
    ros2 launch hg_bringup robot.launch.py port:=/dev/ttyACM0

The bridge's launch arguments (port, baud, heartbeat_rate_hz, status_timeout_s,
calibration_file) pass through. If teensy_bridge exits with an error, everything started here
stops with it (see bridge.launch.py).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    bridge_launch = os.path.join(
        get_package_share_directory("hg_teensy_bridge"), "launch", "bridge.launch.py"
    )
    urdf_xacro = os.path.join(
        get_package_share_directory("hg_description"), "urdf", "hg.urdf.xacro"
    )
    robot_description = ParameterValue(Command(["xacro ", urdf_xacro]), value_type=str)
    # If the thermal camera is missing, thermal_node keeps retrying; nothing else is affected.
    thermal_launch = os.path.join(
        get_package_share_directory("hg_perception"), "launch", "thermal.launch.py"
    )

    return LaunchDescription(
        [
            IncludeLaunchDescription(PythonLaunchDescriptionSource(bridge_launch)),
            IncludeLaunchDescription(PythonLaunchDescriptionSource(thermal_launch)),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            DeclareLaunchArgument(
                "foxglove", default_value="true", description="Start foxglove_bridge"
            ),
            # Foxglove (desktop or web) connects to ws://<pi-ip>:8765. The model is made of
            # boxes and cylinders, so there are no mesh files to serve. If package:// meshes are
            # added to the URDF, foxglove_bridge serves them through its asset_uri_allowlist
            # parameter, whose default allows mesh files of installed packages.
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[{"port": 8765, "address": "0.0.0.0"}],
                condition=IfCondition(LaunchConfiguration("foxglove")),
            ),
        ]
    )
