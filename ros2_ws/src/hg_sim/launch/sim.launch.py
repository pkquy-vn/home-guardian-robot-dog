# SPDX-License-Identifier: Apache-2.0
"""Home Guardian in Gazebo (Harmonic): the world, the robot lying on its belly, ros2_control
with a position controller for the eight joints, and sim_teensy, which runs the firmware's
posture and gait code in place of the Teensy. Everything runs on simulation time.

Examples:
    ros2 launch hg_sim sim.launch.py
    ros2 launch hg_sim sim.launch.py world:=threshold    # a 30 mm door threshold ahead
    ros2 launch hg_sim sim.launch.py gui:=false          # no Gazebo window (server only)
    ros2 launch hg_sim sim.launch.py foxglove:=true      # also foxglove_bridge on port 8765

Then, in a second terminal, the same commands as on the robot:
    ros2 run hg_teensy_bridge servo stand
    ros2 run hg_teensy_bridge servo walk 0.04
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WORLDS = ("flat", "threshold")
# Base link height when lying (the firmware's LIE pose puts the hip axes 75 mm up), plus a
# little, so that the robot drops onto the floor.
SPAWN_Z = "0.08"


def gazebo(context):
    """Starts Gazebo with the chosen world, with or without its window."""
    world = LaunchConfiguration("world").perform(context)
    if world not in WORLDS:
        raise RuntimeError(f"world:={world} is unknown; use one of {', '.join(WORLDS)}")
    world_file = os.path.join(get_package_share_directory("hg_sim"), "worlds", f"{world}.sdf")
    gui = LaunchConfiguration("gui").perform(context).lower() in ("true", "1", "yes")
    # -r: start running at once. -s: server only (no window).
    gz_args = f"-r -v 2 {world_file}" if gui else f"-r -s -v 2 {world_file}"
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(
                    get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py"
                )
            ),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items(),
        )
    ]


def generate_launch_description() -> LaunchDescription:
    urdf_xacro = os.path.join(get_package_share_directory("hg_sim"), "urdf", "hg_sim.urdf.xacro")
    robot_description = ParameterValue(Command(["xacro ", urdf_xacro]), value_type=str)
    sim_time = {"use_sim_time": True}

    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=["-topic", "robot_description", "-name", "home_guardian", "-z", SPAWN_Z],
        output="screen",
    )
    # Started once the robot exists in Gazebo, which starts the controller manager.
    controllers = Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            "joint_state_broadcaster",
            "leg_controller",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("world", default_value="flat", description="flat or threshold"),
            DeclareLaunchArgument("gui", default_value="true", description="Gazebo window"),
            DeclareLaunchArgument(
                "foxglove", default_value="false", description="Start foxglove_bridge (8765)"
            ),
            OpaqueFunction(function=gazebo),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}, sim_time],
            ),
            spawn,
            RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
            # Gazebo -> ROS: the clock, the IMU, and the true body pose (world -> base_link).
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="gz_bridge",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
                    "/sim/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/sim/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
                ],
                remappings=[("/imu", "/imu/data"), ("/sim/tf", "/tf")],
                parameters=[sim_time],
                output="screen",
            ),
            Node(
                package="hg_sim",
                executable="sim_teensy",
                name="sim_teensy",
                parameters=[sim_time],
                output="screen",
            ),
            Node(
                package="foxglove_bridge",
                executable="foxglove_bridge",
                name="foxglove_bridge",
                output="screen",
                parameters=[{"port": 8765, "address": "0.0.0.0"}, sim_time],
                condition=IfCondition(LaunchConfiguration("foxglove")),
            ),
        ]
    )
