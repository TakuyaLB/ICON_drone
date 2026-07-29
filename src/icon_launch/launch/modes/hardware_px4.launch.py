"""
Real PX4 hardware mode: starts MicroXRCEAgent (serial), px4_command_node,
and px4_odom_node. No Gazebo, no SITL.

Override serial port via env var: XRCE_SERIAL_PORT=/dev/ttyUSB0 (default)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import shutil
import yaml


def _find_micro_xrce():
    for cmd in ["micro-xrce-dds-agent", "MicroXRCEAgent"]:
        if shutil.which(cmd):
            return cmd
    return os.environ.get("MICRO_XRCE_DDS_AGENT_CMD", "MicroXRCEAgent")


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)
    micro_xrce_cmd = _find_micro_xrce()
    serial_port = os.environ.get("XRCE_SERIAL_PORT", "/dev/ttyUSB0")

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    return [
        ExecuteProcess(
            cmd=[
                "gnome-terminal",
                "--",
                "bash",
                "-c",
                f"{micro_xrce_cmd} serial --dev {serial_port} -b 921600; exec bash",
            ],
            output="both",
        ),
        Node(
            package="px4_interface",
            executable="px4_command_node",
            name="px4_command_node",
            output="both",
            additional_env={"ICON_INIT_YAML": yaml_path},
            # Real hardware: wall clock, no /clock publisher.
            parameters=[cfg, {"use_sim_time": False}],
        ),
        Node(
            package="px4_interface",
            executable="px4_odom_node",
            name="px4_odom_node",
            output="both",
            # Real hardware: wall clock.
            parameters=[{"use_sim_time": False}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "yaml_path", description="Absolute path to drone config YAML"
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
