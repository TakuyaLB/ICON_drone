"""Attach ICON's ROS 2 PX4 interface to an independently running Isaac/Pegasus simulator.

Start simulation/isaac/run.py with Isaac Sim's Python before this launch file.
Keeping the runtimes separate lets ROS 2 Humble use its system Python while
Isaac Sim 5.1 uses its bundled Python. Pegasus owns the PX4 SITL process.
"""

import shutil

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _find_micro_xrce():
    for name in ("MicroXRCEAgent", "micro-xrce-dds-agent"):
        path = shutil.which(name)
        if path:
            return path
    raise RuntimeError(
        "Micro XRCE-DDS Agent not found on PATH. Install MicroXRCEAgent to "
        "connect Pegasus/PX4 to ROS 2 over UDP port 8888."
    )


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)
    with open(yaml_path) as stream:
        cfg = yaml.safe_load(stream)
    if cfg.get("controller_choice", "mpc") not in ("mpc", "px4_position"):
        raise RuntimeError("sim_isaac supports controller_choice: mpc or px4_position")

    return [
        ExecuteProcess(
            cmd=[_find_micro_xrce(), "udp4", "-p", "8888"],
            output="screen",
        ),
        Node(
            package="px4_interface",
            executable="px4_command_node",
            name="px4_command_node",
            output="screen",
            parameters=[cfg, {"use_sim_time": True}],
        ),
        Node(
            package="px4_interface",
            executable="px4_odom_node",
            name="px4_odom_node",
            output="screen",
            parameters=[{"use_sim_time": True}],
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("yaml_path", description="Absolute path to drone config YAML"),
            OpaqueFunction(function=launch_setup),
        ]
    )
