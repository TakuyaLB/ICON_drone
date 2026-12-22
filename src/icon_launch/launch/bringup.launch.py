"""
Top-level ICON launch portal. Selects drone config and mode, then includes
the mode-specific and algorithm-core launch files.

Usage:
  ros2 launch icon_launch bringup.launch.py                                                      # X500 in Gazebo
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie                               # Crazyflie in Gazebo
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=hardware_crazyflie      # Crazyflie on real hardware
  ros2 launch icon_launch bringup.launch.py log_level:=debug                                     # verbose per-cycle diagnostics
  ros2 launch icon_launch bringup.launch.py drone_model:=x500_isaac launch_navigation:=false     # attach ROS to Isaac/Pegasus
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def launch_setup(context, *args, **kwargs):
    drone_model = LaunchConfiguration("drone_model").perform(context)
    mode = LaunchConfiguration("mode").perform(context)

    # Explicit mode:= overrides the default associated with the selected drone config.
    if not mode:
        if drone_model.endswith("_isaac"):
            mode = "sim_isaac"
        else:
            mode = "sim_crazyflie" if "crazyflie" in drone_model.lower() else "sim_px4"

    share_dir = get_package_share_directory("icon_launch")
    yaml_path = os.path.join(share_dir, "config", f"{drone_model}.yaml")
    if not os.path.exists(yaml_path):
        raise RuntimeError(
            f"No config found for drone_model='{drone_model}': {yaml_path}\n"
            f"Available configs: {os.listdir(os.path.join(share_dir, 'config'))}"
        )

    launch_dir = os.path.join(share_dir, "launch")
    mode_launch = os.path.join(launch_dir, "modes", f"{mode}.launch.py")
    if not os.path.exists(mode_launch):
        raise RuntimeError(
            f"No launch file for mode='{mode}': {mode_launch}\n"
            f"Available modes: {os.listdir(os.path.join(launch_dir, 'modes'))}"
        )

    return [
        # Mode layer: hardware/sim infrastructure + flight controller interface nodes
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(mode_launch),
            launch_arguments={"yaml_path": yaml_path}.items(),
        ),
        # Algorithm layer: ICON exploration/planning/control nodes
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(launch_dir, "navigation_algorithms.launch.py")
            ),
            condition=IfCondition(LaunchConfiguration("launch_navigation")),
            launch_arguments={
                "yaml_path": yaml_path,
                "mode": mode,
                "log_level": LaunchConfiguration("log_level"),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "drone_model",
                default_value="x500_depth",
                description="Drone config name — must match config/<drone_model>.yaml",
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="",
                description="Launch mode: sim_px4 | sim_isaac | sim_crazyflie | hardware_px4 | hardware_crazyflie. "
                "Leave unset to auto-pick: *_isaac → sim_isaac, crazyflie → sim_crazyflie, else sim_px4.",
            ),
            DeclareLaunchArgument(
                "launch_navigation",
                default_value="true",
                description="Start ICON mapping, planning, control, and RViz. Set false to validate the simulator/PX4 connection first.",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="debug | info | warn | error | fatal. "
                "debug adds per-cycle diagnostics; info is the normal level.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
