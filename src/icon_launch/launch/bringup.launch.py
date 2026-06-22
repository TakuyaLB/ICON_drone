"""
Top-level ICON launch portal. Selects drone config and mode, then includes
the mode-specific and algorithm-core launch files.

Usage:
  ros2 launch icon_launch bringup.launch.py                                                      # X500 in Gazebo
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie                               # Crazyflie in Gazebo
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=hardware_crazyflie      # Crazyflie on real hardware
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    IncludeLaunchDescription,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
import os


def launch_setup(context, *args, **kwargs):
    drone_model = LaunchConfiguration("drone_model").perform(context)
    mode = LaunchConfiguration("mode").perform(context)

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
                os.path.join(launch_dir, "icon_core.launch.py")
            ),
            launch_arguments={"yaml_path": yaml_path, "mode": mode}.items(),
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
                default_value="gz_sim",
                description="Launch mode: gz_sim | hardware_px4 | hardware_crazyflie",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
