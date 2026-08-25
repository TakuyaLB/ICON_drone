"""
ICON algorithm core nodes: controller_manager, exploration_manager, traj_server,
waypoint_generator, rviz2, tf static publisher.

Constants shared by all drones live in config/shared_params.yaml; per-drone values come from the drone YAML.
Per-drone tuning values come from the drone YAML (passed via yaml_path argument).
Both use the exact ROS2 parameter names (namespaced), so no renaming is needed here.
"""

import os
from datetime import datetime

import yaml

import launch.logging
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# Topics captured when record_bag is true in shared_params.yaml.
_BAG_TOPICS = ["/pathfg/debug"]
# Recorder is triggered when the Crazyflie starts taking off or the x500 starts exploring.
_TRIGGER_NAV_GOAL = ("/waypoint_generator/waypoints", "nav_msgs/msg/Path", False)
_TRIGGER_CF_TAKEOFF = ("{cf}/icon_takeoff_started", "std_msgs/msg/Empty", True)

_CONTROLLERS = {
    "mpc": ("ICON controller_manager (MPC)", None),
    "px4_position": ("PX4 onboard position controller", ("sim_px4", "hardware_px4")),
    "cf_mellinger": (
        "Crazyflie firmware Mellinger",
        ("sim_crazyflie", "hardware_crazyflie"),
    ),
}


def _resolve_controller(cfg, mode):
    """Validate controller_choice against the drone YAML and launch mode; return (choice, label)."""
    choice = str(cfg.get("controller_choice", "mpc"))
    if choice not in _CONTROLLERS:
        raise RuntimeError(
            f"Unknown controller_choice '{choice}' — expected one of {sorted(_CONTROLLERS)}."
        )
    label, modes = _CONTROLLERS[choice]
    if modes is not None and mode not in modes:
        raise RuntimeError(
            f"controller_choice '{choice}' ({label}) is not available in mode '{mode}' — "
            f"it only applies to {list(modes)}. Use 'mpc' instead."
        )
    return choice, label


# YAML keys consumed by launch infrastructure only — not forwarded to ROS2 nodes.
_LAUNCH_KEYS = {
    "gz_world",
    "gz_airframe",
    "gz_model",
    "gz_bridge_topics",
    "sim_cf_name",
    "sim_crazyflie_uri",
    "sim_crazyflie_cffirm_port",
    "odometry_topic",
    "sensor_pose_topic",
    "depth_topic",
    "cloud_topic",
    "scan_topic",
    "record_bag",
}


def launch_setup(context):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)
    mode = LaunchConfiguration("mode").perform(context)
    log_level = LaunchConfiguration("log_level").perform(context)
    is_hw_crazyflie = mode == "hardware_crazyflie"
    config_dir = os.path.dirname(yaml_path)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    with open(os.path.join(config_dir, "shared_params.yaml")) as f:
        shared_params = yaml.safe_load(f)

    record_bag = bool(shared_params.get("record_bag", False))

    controller_choice, controller_label = _resolve_controller(cfg, mode)
    launch.logging.get_logger("navigation_algorithms.launch").info(
        f"controller_choice: '{controller_choice}' → {controller_label}"
        + ("" if controller_choice == "mpc" else " (controller_manager NOT started)")
    )

    # workspace root is 5 levels up from the installed config dir:
    # install/icon_launch/share/icon_launch/config → workspace root
    workspace_dir = os.path.normpath(
        os.path.join(config_dir, "..", "..", "..", "..", "..")
    )
    tsp_dir = os.path.join(
        workspace_dir, "src", "fuel", "utils", "lkh_tsp_solver", "resource"
    )
    rviz_config = os.path.join(config_dir, "icon.rviz")

    # In hardware_crazyflie mode, use the hardware connectivity overrides from the yaml. For all other modes (sim_px4, sim_crazyflie, hardware_px4), the standard keys apply.
    odom_topic = (
        cfg.get("hw_odometry_topic", cfg["odometry_topic"])
        if is_hw_crazyflie
        else cfg["odometry_topic"]
    )
    # Crazyflie hardware has one odom source (cflib /odom), so sensor pose reuses hw_odometry_topic (no separate hw_sensor_pose_topic). In sim the two topics are equal anyway.
    sensor_topic = (
        cfg.get("hw_odometry_topic", cfg["sensor_pose_topic"])
        if is_hw_crazyflie
        else cfg["sensor_pose_topic"]
    )
    scan_topic = (
        cfg.get("hw_scan_topic", cfg.get("scan_topic"))
        if is_hw_crazyflie
        else cfg.get("scan_topic")
    )
    ros_params = dict(shared_params)
    ros_params.update(cfg)
    for key in _LAUNCH_KEYS:
        ros_params.pop(key, None)
    # clock source: sim follows Gazebo's /clock; hardware uses the wall clock.
    # Both sim_px4 and sim_crazyflie run in Gazebo, so any sim_* mode uses sim time.
    use_sim_time = mode.startswith("sim_")
    ros_params["use_sim_time"] = use_sim_time
    # Controller odom source: sim uses the YAML value (copied above); hardware has no Gazebo, so force PX4/EKF.
    if not use_sim_time:
        ros_params["controller_use_gazebo_odom"] = False
    if is_hw_crazyflie:
        ros_params["init_hover_pos_and_yaw"] = cfg.get(
            "hw_init_hover_pos_and_yaw", cfg["init_hover_pos_and_yaw"]
        )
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

    nodes = [
        TimerAction(
            period=15.0,
            actions=[
                Node(
                    package="exploration_manager",
                    executable="exploration_node",
                    name="exploration_node",
                    output="screen",
                    remappings=[
                        ("/odom_world", odom_topic),
                        ("/map_ros/pose", sensor_topic),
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
            remappings=[("/odom_world", odom_topic)],
            parameters=[ros_params],
        ),
        Node(
            package="waypoint_generator",
            executable="waypoint_generator",
            name="waypoint_generator",
            output="both",
            remappings=[
                ("odom", odom_topic),
                ("goal", "/move_base_simple/goal"),
                ("traj_start_trigger", "/traj_start_trigger"),
            ],
            parameters=[{"waypoint_type": "point", "use_sim_time": use_sim_time}],
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rvizvisualisation",
            output="log",
            # RViz runs on the wall clock: forcing use_sim_time made it drop the map PointCloud2 displays in sim.
            arguments=["-d", rviz_config, "--ros-args", "--log-level", "info"],
        ),
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="tf_world_odom",
            output="screen",
            parameters=[{"use_sim_time": use_sim_time}],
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

    if controller_choice == "mpc":
        nodes.insert(
            0,
            Node(
                package="controller_manager",
                executable="controller_manager",
                name="controller_manager_node",
                output="both",
                parameters=[ros_params],
                # prefix="gdbserver localhost:3000",
                # prefix="gnome-terminal -- gdb --args",
                arguments=["--ros-args", "--log-level", log_level],
            ),
        )

    # Multi-ranger adapter: LaserScan -> PointCloud2 for map_ros. Same node in sim and hardware (the sim<->hardware seam), so sim exercises the real drone's code. Only added when the YAML defines scan_topic (crazyflie has one; depth drones like x500 don't).
    if scan_topic:
        nodes.append(
            Node(
                package="icon_launch",
                executable="multiranger_scan_to_cloud.py",
                name="multiranger_scan_to_cloud",
                output="screen",
                remappings=[
                    ("scan_in", scan_topic),
                    ("cloud_out", cfg["cloud_topic"]),
                ],
                parameters=[
                    {
                        "min_range_m": cfg.get("multiranger_min_range_m", 0.0),
                        "use_sim_time": use_sim_time,
                    }
                ],
            )
        )

    # Auto-record the debug topic.
    if record_bag:
        bag_dir = os.path.join(
            os.path.expanduser("~"),
            ".ros",
            "bags",
            "icon_" + datetime.now().strftime("%Y-%m-%d-%H-%M-%S"),
        )
        if is_hw_crazyflie:
            trigger_topic, trigger_type, transient_local = _TRIGGER_CF_TAKEOFF
            trigger_topic = trigger_topic.format(cf="/" + cfg["cf_name"])
        else:
            trigger_topic, trigger_type, transient_local = _TRIGGER_NAV_GOAL
        nodes.append(
            Node(
                package="icon_launch",
                executable="triggered_bag_recorder.py",
                name="triggered_bag_recorder",
                output="screen",
                parameters=[
                    {
                        "topics": _BAG_TOPICS,
                        "bag_dir": bag_dir,
                        "trigger_topic": trigger_topic,
                        "trigger_type": trigger_type,
                        "trigger_transient_local": transient_local,
                        "record_use_sim_time": use_sim_time,
                        "use_sim_time": use_sim_time,
                    }
                ],
            )
        )

    return nodes


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "yaml_path", description="Absolute path to drone config YAML"
            ),
            DeclareLaunchArgument(
                "mode",
                default_value="sim_px4",
                description="Launch mode (sim_px4 | sim_crazyflie | hardware_px4 | hardware_crazyflie) — "
                "selects hardware vs sim connectivity parameters",
            ),
            DeclareLaunchArgument(
                "log_level",
                default_value="info",
                description="debug | info | warn | error | fatal. "
                "debug add per-cycle diagnostics; info is the normal level.",
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
