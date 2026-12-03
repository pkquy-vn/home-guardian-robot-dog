# SPDX-License-Identifier: Apache-2.0
"""Launches the teensy_bridge node.

Example:
    ros2 launch hg_teensy_bridge bridge.launch.py port:=/dev/ttyACM0 heartbeat_rate_hz:=20.0

If teensy_bridge exits with an error (for example because another bridge already has the serial
port), the whole launch stops, including a launch that includes this file.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, LogInfo, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

ARGUMENTS = [
    # name, default, type, description
    ("port", "/dev/ttyACM0", str, "Serial port of the Teensy"),
    ("baud", "115200", int, "Baud rate (ignored by USB serial)"),
    ("heartbeat_rate_hz", "20.0", float, "HEARTBEAT send rate"),
    ("status_timeout_s", "0.5", float, "Link is 'connected' while STATUS arrived within this time"),
    (
        "calibration_file",
        "~/.config/home_guardian/servo_calibration.yaml",
        str,
        "The Pi's copy of the joint calibration (keep it outside the repository)",
    ),
]


def stop_launch_on_error(event, context):
    """Runs when teensy_bridge exits (event: ProcessExited). A non-zero exit code stops the
    whole launch, so no other node keeps running without the bridge. A clean exit, or an exit
    while the launch is already shutting down (Ctrl-C), changes nothing."""
    if event.returncode == 0 or context.is_shutdown:
        return None
    reason = f"teensy_bridge exited with code {event.returncode}"
    return [
        LogInfo(msg=reason + ": stopping the whole launch"),
        EmitEvent(event=Shutdown(reason=reason)),
    ]


def generate_launch_description() -> LaunchDescription:
    declared = [
        DeclareLaunchArgument(name, default_value=default, description=description)
        for name, default, _, description in ARGUMENTS
    ]
    parameters = {
        name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
        for name, _, value_type, _ in ARGUMENTS
    }
    bridge = Node(
        package="hg_teensy_bridge",
        executable="teensy_bridge",
        name="teensy_bridge",
        output="screen",
        parameters=[parameters],
    )
    stop_on_error = RegisterEventHandler(
        OnProcessExit(target_action=bridge, on_exit=stop_launch_on_error)
    )
    return LaunchDescription([*declared, bridge, stop_on_error])
