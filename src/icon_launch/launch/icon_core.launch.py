"""
ICON algorithm core nodes: controller_manager, exploration_manager, traj_server,
waypoint_generator, rviz2, tf static publisher.

Fixed FUEL algorithm constants live in config/fuel_defaults.yaml.
Per-drone tuning values come from the drone YAML (passed via yaml_path argument).
Both use the exact ROS2 parameter names (namespaced), so no renaming is needed here.
"""

import os
import yaml

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# YAML keys consumed by launch infrastructure only — not forwarded to ROS2 nodes.
_LAUNCH_KEYS = {
    "gz_world",
    "gz_airframe",
    "gz_model",
    "gz_bridge_topics",
    "odometry_topic",
    "sensor_pose_topic",
    "depth_topic",
    "cloud_topic",
}


def launch_setup(context):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)
    config_dir = os.path.dirname(yaml_path)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    with open(os.path.join(config_dir, "fuel_defaults.yaml")) as f:
        fuel_defaults = yaml.safe_load(f)

    # workspace root is 5 levels up from the installed config dir:
    # install/icon_launch/share/icon_launch/config → workspace root
    workspace_dir = os.path.normpath(
        os.path.join(config_dir, "..", "..", "..", "..", "..")
    )
    tsp_dir = os.path.join(
        workspace_dir, "src", "fuel", "utils", "lkh_tsp_solver", "resource"
    )
    rviz_config = os.path.join(config_dir, "ros2_fuel.rviz")

    ros_params = dict(fuel_defaults)
    ros_params.update({k: v for k, v in cfg.items() if k not in _LAUNCH_KEYS})
    ros_params["exploration/tsp_dir"] = tsp_dir
    # sdf_map box bounds: x/y are symmetric around the map centre; z is asymmetric (ground offset).
    ros_params["sdf_map/box_min_x"] = -cfg["sdf_map/map_size_x"] / 2.0
    ros_params["sdf_map/box_min_y"] = -cfg["sdf_map/map_size_y"] / 2.0
    ros_params["sdf_map/box_max_x"] = cfg["sdf_map/map_size_x"] / 2.0
    ros_params["sdf_map/box_max_y"] = cfg["sdf_map/map_size_y"] / 2.0
    if "sdf_map/box_max_z" not in ros_params:
        ros_params["sdf_map/box_max_z"] = (
            cfg["sdf_map/box_min_z"] + cfg["sdf_map/map_size_z"]
        )

    return [
        Node(
            package="controller_manager",
            executable="controller_manager",
            name="controller_manager_node",
            output="both",
            parameters=[ros_params],
            arguments=["--ros-args", "--log-level", "info"],
        ),
        TimerAction(
            period=50.0,
            actions=[
                Node(
                    package="exploration_manager",
                    executable="exploration_node",
                    name="exploration_node",
                    output="screen",
                    remappings=[
                        ("/odom_world", cfg["odometry_topic"]),
                        ("/map_ros/pose", cfg["sensor_pose_topic"]),
                        ("/map_ros/depth", cfg["depth_topic"]),
                        ("/map_ros/cloud", cfg["cloud_topic"]),
                    ],
                    parameters=[ros_params],
                ),
            ],
        ),
        Node(
            package="plan_manage",
            executable="traj_server",
            name="traj_server",
            output="screen",
            remappings=[("/odom_world", cfg["odometry_topic"])],
            parameters=[ros_params],
        ),
        Node(
            package="waypoint_generator",
            executable="waypoint_generator",
            name="waypoint_generator",
            output="screen",
            remappings=[
                ("odom", cfg["odometry_topic"]),
                ("goal", "/move_base_simple/goal"),
                ("traj_start_trigger", "/traj_start_trigger"),
            ],
            parameters=[{"waypoint_type": "point"}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rvizvisualisation",
            output="log",
            arguments=["-d", rviz_config, "--ros-args", "--log-level", "info"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tf_world_odom",
            output="screen",
            arguments=[
                "--x",
                "0",
                "--y",
                "0",
                "--z",
                "0",
                "--roll",
                "0",
                "--pitch",
                "0",
                "--yaw",
                "0",
                "--frame-id",
                "world",
                "--child-frame-id",
                "navigation",
            ],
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
