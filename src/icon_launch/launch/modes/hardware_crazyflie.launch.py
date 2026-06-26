"""
Real Crazyflie hardware mode (cflib backend).

Starts crazyflie_server (crazyswarm2 cflib backend), cf_command_node, and
cf_odom_node.  No Gazebo, no PX4, no MicroXRCEAgent.

Usage:
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=hardware_crazyflie

The crazyswarm2 config (URI, radio channel, firmware params) lives in:
  src/icon_launch/config/crazyflie_hw_crazyswarm2.yaml

Drone mass/gains/algorithm params are still read from the shared crazyflie.yaml.
"""

import os
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    cf_name = cfg.get("cf_name", "crazyflie_0")
    use_high_level = cfg.get("use_high_level_control", False)

    share_dir = get_package_share_directory("icon_launch")
    cs2_yaml = os.path.join(share_dir, "config", "crazyflie_hw_crazyswarm2.yaml")

    # Select the Crazyflie's FIRMWARE onboard controller per ICON control mode.
    #   controller_manager mode → firmware PID (controller:1) tracks the body-rate cmd_vel_legacy setpoints from controller_manager.
    #   high-level mode → firmware Mellinger (controller:2) tracks FullState.
    controller_id = 2 if use_high_level else 1

    firmware_params = {
        "stabilizer": {
            "estimator": 2,  # Kalman (flow deck)
            "controller": controller_id,
        }
    }
    # controller_manager mode streams body RATES via cmd_vel_legacy. The legacy commander interprets
    # roll/pitch as angles unless flightmode.stabModeRoll/Pitch = RATE(0). High-level mode (FullState/Mellinger) keeps the default ANGLE(1).
    if not use_high_level:
        firmware_params["flightmode"] = {
            "stabModeRoll": 0,  # RATE
            "stabModePitch": 0,  # RATE
        }

    # Build the crazyswarm2 param override dict
    cs2_override = {
        "robots": {cf_name: {"enabled": True}},
        "all": {"firmware_params": firmware_params},
    }

    pkg_crazyflie = get_package_share_directory("crazyflie")

    # Load base cs2 yaml for the server params the launch.py would normally supply
    with open(cs2_yaml) as f:
        cs2_cfg = yaml.safe_load(f)

    # Merge override into cs2_cfg
    def deep_update(base, override):
        for k, v in override.items():
            if isinstance(v, dict) and k in base and isinstance(base[k], dict):
                deep_update(base[k], v)
            else:
                base[k] = v

    deep_update(cs2_cfg, cs2_override)

    # Build server.yaml content (crazyflie_server needs its own params too)
    server_yaml_path = os.path.join(pkg_crazyflie, "config", "server.yaml")
    with open(server_yaml_path) as f:
        server_cfg = yaml.safe_load(f)
    server_params = server_cfg["/crazyflie_server"]["ros__parameters"]

    # Load URDF for robot_description
    urdf_path = os.path.join(pkg_crazyflie, "urdf", "crazyflie_description.urdf")
    with open(urdf_path) as f:
        server_params["robot_description"] = f.read().replace("$NAME", cf_name)

    # Node params shared between cf_command_node and cf_odom_node
    shared_params = {
        k: v
        for k, v in cfg.items()
        if k
        in (
            "cf_name",
            "use_high_level_control",
            "g",
            "max_thrust",
            "bare_mass",
            "flow_deck",
            "flow_deck_mass",
            "multiranger_deck",
            "multiranger_deck_mass",
            "agent_mass",
            "thrust_unlock_s",
        )
    }
    shared_params.setdefault("cf_name", cf_name)
    shared_params["init_hover_pos_and_yaw"] = cfg.get(
        "hw_init_hover_pos_and_yaw",
        cfg.get("init_hover_pos_and_yaw", [0.0, 0.0, 0.2, 0.0]),
    )

    # Hardware odometry topics: cflib_server publishes /{cf_name}/odom (ENU, no conversion needed)
    # cf_odom_node relays this to /odom for controller_manager.
    # Map building subscribes to /{cf_name}/odom directly (set via odometry_topic in yaml).
    return [
        # --- crazyflie_server (cflib backend) ---
        Node(
            package="crazyflie",
            executable="crazyflie_server.py",
            name="crazyflie_server",
            output="both",
            parameters=[cs2_cfg, server_params],
        ),
        # --- ICON command node: ICON control output → crazyswarm2 setpoints ---
        Node(
            package="cf_interface",
            executable="cf_command_node",
            name="cf_command_node",
            output="both",
            parameters=[shared_params],
        ),
        # --- Odom relay: /{cf_name}/odom → /odom (for controller_manager) ---
        Node(
            package="cf_interface",
            executable="cf_odom_node",
            name="cf_odom_node",
            output="both",
            parameters=[{"cf_name": cf_name}],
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
