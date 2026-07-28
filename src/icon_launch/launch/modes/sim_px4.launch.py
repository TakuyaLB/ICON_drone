"""
PX4 simulation mode (sim_px4): starts PX4 SITL, MicroXRCEAgent,
QGroundControl, ros_gz_bridge, px4_command_node, and px4_odom_node in Gazebo.
"""

import launch.logging
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    OpaqueFunction,
    ExecuteProcess,
    TimerAction,
)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import shutil
import subprocess
import yaml


def _terminal(cmd):
    # Mirror original launch_drone_circle.sh wrapper():
    #   gnome-terminal -- bash -c "$1; exec bash"
    # `bash -c` interprets its argument as a command to run rather than a filename
    # contrary to just running `bash`, `bash -c` exits immediately after executing its command
    # this is why `exec bash` is used to replace it with an interactive shell that will keep the terminal open
    return ExecuteProcess(
        cmd=["gnome-terminal", "--", "bash", "-c", f"{cmd}; exec bash"],
        output="both",
    )


def _find_micro_xrce():
    for name in ["micro-xrce-dds-agent", "MicroXRCEAgent"]:
        path = shutil.which(name)
        if path:
            return (
                path  # return absolute path to avoid PATH issues inside gnome-terminal
            )
    raise RuntimeError(
        "Micro XRCE-DDS Agent not found on PATH "
        "(looked for 'micro-xrce-dds-agent' / 'MicroXRCEAgent'). Install it to bridge PX4<->ROS2."
    )


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    gz_world = cfg.get("gz_world", "baylands")
    gz_airframe = cfg.get("gz_airframe", "x500_depth")
    bridge_topics = cfg.get("gz_bridge_topics", [])
    # Initial spawn pose "x,y,z,roll,pitch,yaw" (gz world ENU). Pins where the drone
    # appears and its heading, instead of PX4's georeferenced default for the world.
    gz_model_pose = cfg.get("gz_model_pose", "0,0,0,0,0,0")
    gz_headless = "1" if cfg.get("gz_no_gui", False) else ""
    gz_drone_model_path = cfg.get(
        "gz_drone_model_path", "x500/model_with_depth_camera/model.sdf"
    )
    gz_world_model_path = cfg.get("gz_world_model_path", "px4/baylands.sdf")

    # yaml_path is always the installed absolute path:
    # <workspace>/install/icon_launch/share/icon_launch/config/<model>.yaml
    # 5 levels up from its dirname → workspace root (ICON/); one more → Drone_Nav/
    workspace_dir = os.path.normpath(
        os.path.join(os.path.dirname(yaml_path), "../../../../..")
    )
    px4_dir = os.path.join(workspace_dir, "third_party/PX4-Autopilot")
    setup_bash = os.path.join(workspace_dir, "install/setup.bash")
    micro_xrce_cmd = _find_micro_xrce()
    in_docker = os.path.exists("/.dockerenv")
    qgc_path = os.path.join(workspace_dir, "third_party/QGroundControl-x86_64.AppImage")

    gz_plugin_dir = os.path.join(workspace_dir, "install/icon_gz_plugins/lib")

    # copy models into the PX4-Autopilot/Tools/simulation/gz directory
    model_dir = os.path.normpath(os.path.join(os.path.dirname(yaml_path), "../models"))
    px4_gz_dir = os.path.join(
        workspace_dir, "third_party/PX4-Autopilot/Tools/simulation/gz"
    )
    subprocess.run(
        [
            "cp",  # short for "copy"
            os.path.join(model_dir, f"drones/{gz_drone_model_path}"),
            os.path.join(px4_gz_dir, f"models/{gz_airframe}/model.sdf"),
        ],
        check=True,
    )
    subprocess.run(
        [
            "cp",
            os.path.join(model_dir, f"worlds/{gz_world_model_path}"),
            os.path.join(px4_gz_dir, f"worlds/{gz_world}.sdf"),
        ],
        check=True,
    )

    if not os.path.isdir(px4_dir):
        raise RuntimeError(f"PX4-Autopilot not found at: {px4_dir}")
    if not os.path.isfile(setup_bash):
        raise RuntimeError(
            f"Workspace not built — {setup_bash} not found. Run 'colcon build' first."
        )

    # Delete PX4's persisted parameters before each launch so every run starts from the airframe's compiled defaults. This prevents cross-airframe contamination:
    # crazyflie sets SYS_HAS_GPS=0, which would otherwise poison the next x500_depth (GPS) run.
    px4_rootfs = os.path.join(px4_dir, "build", "px4_sitl_default", "rootfs")
    for fname in ("parameters.bson", "parameters_backup.bson"):
        fpath = os.path.join(px4_rootfs, fname)
        if os.path.exists(fpath):
            os.remove(fpath)

    # Kill stale Gazebo synchronously BEFORE spawning any terminal.
    # 'gz sim' is actually a Ruby script, so its kernel process name is 'ruby', not 'gz'.
    # pkill -x gz therefore never matches. Use pkill -f "gz sim" to match the command line.
    # This is safe: the PX4 terminal cmdline contains "gz_<airframe>", not "gz sim".
    subprocess.run(["pkill", "-f", "gz sim"])
    subprocess.run(["pkill", "gnome-terminal"])  # also close all open terminals

    actions = [
        # PX4 SITL — source workspace so Gazebo libs are on LD_LIBRARY_PATH
        _terminal(
            f"source {setup_bash} && sleep 2 && cd {px4_dir} && "
            f"GZ_SIM_SYSTEM_PLUGIN_PATH={gz_plugin_dir}:$GZ_SIM_SYSTEM_PLUGIN_PATH "
            f"PX4_GZ_WORLD={gz_world} PX4_GZ_MODEL_POSE='{gz_model_pose}' "
            f"PX4_SIM_SPEED_FACTOR=1.0 HEADLESS={gz_headless} "
            f"make px4_sitl gz_{gz_airframe}"
        ),
        # MicroXRCEAgent — use absolute path from shutil.which to avoid PATH issues
        _terminal(f"{micro_xrce_cmd} udp4 -p 8888"),
    ]

    # QGroundControl — warn and skip if the AppImage is missing.
    if os.path.exists(qgc_path):
        actions.append(
            ExecuteProcess(
                cmd=(["sudo", "-u", "qgc", qgc_path] if in_docker else [qgc_path]),
                output="both",
            )
        )
    else:
        launch.logging.get_logger("sim_px4.launch").warning(
            f"QGroundControl AppImage not found at {qgc_path} — skipping QGC."
        )

    # ros_gz_bridge — delayed 21 s to let Gazebo and PX4 come up
    if bridge_topics:
        actions.append(
            TimerAction(
                period=10.0,
                actions=[
                    ExecuteProcess(
                        cmd=["ros2", "run", "ros_gz_bridge", "parameter_bridge"]
                        + bridge_topics,
                        output="both",
                    )
                ],
            )
        )

    # px4_command_node needs only a small subset of the drone params
    # Forward the raw mass build-up so px4_command_node computes agent_mass itself (same math as the controller_manager / MPC). Drones without bare_mass (e.g. x500) fall back to agent_mass.
    px4_params = {
        "agent_mass": float(cfg.get("agent_mass", 2.66)),
        "bare_mass": float(cfg.get("bare_mass", -1.0)),
        "flow_deck": bool(cfg.get("flow_deck", False)),
        "flow_deck_mass": float(cfg.get("flow_deck_mass", 0.0)),
        "multiranger_deck": bool(cfg.get("multiranger_deck", False)),
        "multiranger_deck_mass": float(cfg.get("multiranger_deck_mass", 0.0)),
        "max_thrust": float(cfg.get("max_thrust", 34.192)),
        "g": float(cfg.get("g", 9.81)),
        "use_high_level_control": bool(cfg.get("use_high_level_control", False)),
    }

    # PX4 interface nodes
    actions += [
        Node(
            package="px4_interface",
            executable="px4_command_node",
            name="px4_command_node",
            output="both",
            parameters=[px4_params, {"use_sim_time": True}],
        ),
        Node(
            package="px4_interface",
            executable="px4_odom_node",
            name="px4_odom_node",
            output="both",
            # Gazebo SITL publishes /clock.
            parameters=[{"use_sim_time": True}],
        ),
    ]

    return actions


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "yaml_path", description="Absolute path to drone config YAML"
            ),
            OpaqueFunction(function=launch_setup),
        ]
    )
