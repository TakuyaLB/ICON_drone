"""
Crazyflie SITL simulation mode (sim_crazyflie) — CrazySim backend.

Runs the REAL Crazyflie firmware in the loop (CrazySim: `cf2` SITL + a Gazebo plugin) through the
SAME stack as hardware — crazyswarm2's cflib backend (`crazyflie_server`) over UDP + our
`cf_command_node`/`cf_odom_node` — so both control modes (high-level FullState, low-level
cmd_vel_legacy body-rate) exercise the identical firmware/cflib code path that flies the real drone.

Layering: ICON → cf_command_node → crazyflie_server (cflib, udp://127.0.0.1:19850) → CrazySim Gazebo
plugin → cf2 firmware → Gazebo physics. Multiranger + odom come from GAZEBO (bridged), NOT the
firmware: gz gpu_lidar `multiranger` → /multiranger → multiranger_scan_to_cloud; gz /cf_0/odom →
remapped to /model/crazyflie_0/odometry (the topic crazyflie.yaml's sim keys name).

Startup ORDER is critical (see README Debug): gz server → spawn model (plugin binds udp
19850/19950) → THEN cf2 (client), encoded via TimerAction.

Usage:
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=sim_crazyflie
  # once up, give the go (same gate as hardware):
  ros2 service call /crazyflie_0/icon_takeoff std_srvs/srv/Trigger
"""

import os
import subprocess
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
    TimerAction,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _deep_update(base, override):
    for k, v in override.items():
        if isinstance(v, dict) and k in base and isinstance(base[k], dict):
            _deep_update(base[k], v)
        else:
            base[k] = v


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration("yaml_path").perform(context)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    # --- sim identity / connectivity ---
    cf_name = cfg.get(
        "sim_cf_name", "crazyflie_0"
    )  # crazyswarm2 robot name == cf_command_node cf_name
    sim_uri = cfg.get("sim_crazyflie_uri", "udp://127.0.0.1:19850")
    cffirm_port = int(cfg.get("sim_crazyflie_cffirm_port", 19950))  # cf2 <-> gz plugin
    use_mellinger = str(cfg.get("controller_choice", "mpc")) == "cf_mellinger"
    world_name = cfg.get(
        "gz_world", "baylands"
    )  # same key as sim_px4; resolved below to CrazySim's worlds/ dir
    # Spawn at the world origin (matches sim_px4). NOTE: the controller's init ref is
    # init_hover_pos_and_yaw relative to the start.
    spawn_x, spawn_y = 0.0, 0.0

    # --- locate CrazySim (sibling of the ICON workspace under Drone_Nav/) ---
    # yaml_path = <ws>/install/icon_launch/share/icon_launch/config/<model>.yaml
    config_dir = os.path.dirname(yaml_path)
    workspace_dir = os.path.normpath(
        os.path.join(config_dir, "..", "..", "..", "..", "..")
    )
    drone_nav_dir = os.path.dirname(workspace_dir)
    firmware_dir = os.path.join(drone_nav_dir, "CrazySim", "crazyflie-firmware")
    gz_dir = os.path.join(
        firmware_dir, "tools", "crazyflie-simulation", "simulator_files", "gazebo"
    )
    plugin_dir = os.path.join(firmware_dir, "sitl_make", "build", "build_crazysim_gz")
    cf2_bin = os.path.join(firmware_dir, "sitl_make", "build", "cf2")
    models_dir = os.path.join(gz_dir, "models")
    worlds_dir = os.path.join(gz_dir, "worlds")
    world_file = os.path.join(worlds_dir, f"{world_name}.sdf")

    if not os.path.isfile(cf2_bin):
        raise RuntimeError(
            f"CrazySim firmware not built — {cf2_bin} not found.\n"
            f"Build it first (see README Prerequisite 6):\n"
            f"  cmake -S {firmware_dir}/sitl_make -B {firmware_dir}/sitl_make/build && "
            f"cmake --build {firmware_dir}/sitl_make/build -j"
        )
    if not os.path.isfile(world_file):
        raise RuntimeError(f"World not found: {world_file}")

    # Kill any stale Gazebo/cf2 from a previous run BEFORE starting. A leftover gz
    # server holds the plugin's UDP ports (19850 cflib / 19950 firmware), so the new
    # plugin's socket bind fails ("Bind socket CfFirm failed") and the firmware never
    # connects → cflib hangs forever. 'gz sim' runs as ruby, so match the command line.
    # Safe here: this launch process' cmdline is "ros2 launch ...", not "gz sim"/"cf2".
    subprocess.run(["pkill", "-f", "gz sim"], check=False)
    subprocess.run(["pkill", "-x", "cf2"], check=False)

    share_dir = get_package_share_directory("icon_launch")
    model_sdf = os.path.join(
        share_dir,
        "models",
        "drones",
        cfg.get("gz_crazysim_model_path", "crazyflie/crazysim/model.sdf"),
    )
    # Checked here because the spawn is a gz service call: a missing SDF fails silently,
    # leaving Gazebo up with no drone in it.
    if not os.path.isfile(model_sdf):
        raise RuntimeError(
            f"Crazyflie model SDF not found: {model_sdf}\n"
            f"Set gz_crazysim_model_path in {yaml_path} (relative to models/drones/)."
        )

    # Gazebo needs the CrazySim plugin (.so) + models/worlds + meshes on its paths.
    gz_env = dict(os.environ)
    gz_env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = os.pathsep.join(
        [plugin_dir, gz_env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")]
    )
    gz_env["LD_LIBRARY_PATH"] = os.pathsep.join(
        [plugin_dir, gz_env.get("LD_LIBRARY_PATH", "")]
    )
    gz_env["GZ_SIM_RESOURCE_PATH"] = os.pathsep.join(
        [models_dir, worlds_dir, gz_env.get("GZ_SIM_RESOURCE_PATH", "")]
    )

    # ── crazyswarm2 (crazyflie_server) config — built inline like hardware_crazyflie,
    #    but the robot URI points at the SITL over UDP instead of a radio. ───────────
    controller_id = (
        2 if use_mellinger else 1
    )  # 2=Mellinger (FullState), 1=PID (cmd_vel_legacy)
    firmware_params = {
        "stabilizer": {"estimator": 2, "controller": controller_id}  # 2 = Kalman
    }
    if not use_mellinger:
        firmware_params["flightmode"] = {"stabModeRoll": 0, "stabModePitch": 0}  # RATE

    pkg_crazyflie = get_package_share_directory("crazyflie")
    with open(os.path.join(pkg_crazyflie, "config", "server.yaml")) as f:
        server_cfg = yaml.safe_load(f)
    server_params = server_cfg["/crazyflie_server"]["ros__parameters"]

    with open(os.path.join(pkg_crazyflie, "urdf", "crazyflie_description.urdf")) as f:
        server_params["robot_description"] = f.read().replace("$NAME", cf_name)

    cs2_cfg = {
        "robots": {
            cf_name: {
                "enabled": True,
                "uri": sim_uri,
                "initial_position": [0.0, 0.0, 0.0],
                "type": "cf_sim",
            }
        },
        "robot_types": {
            "cf_sim": {
                "motion_capture": {"enabled": False},
                "big_quad": False,
            }
        },
        "all": {
            # Multiranger comes from Gazebo, NOT firmware logging — only log odom here.
            "firmware_logging": {
                "enabled": True,
                "default_topics": {"odom": {"frequency": 50}},
            },
            "firmware_params": firmware_params,
        },
    }
    _deep_update(server_params, cs2_cfg)

    # Node params shared by cf_command_node + cf_odom_node (same set hardware uses).
    shared_params = {
        k: v
        for k, v in cfg.items()
        if k
        in (
            "controller_choice",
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
    shared_params["cf_name"] = cf_name
    shared_params["use_sim_time"] = True  # sim runs on Gazebo's /clock
    shared_params["init_hover_pos_and_yaw"] = cfg.get(
        "init_hover_pos_and_yaw", [1.0, 1.0, 1.2, 0.0]
    )

    # ── Gazebo bringup (headless server + GUI), in the required order ──────────────
    gz_server = ExecuteProcess(
        cmd=["gz", "sim", "-s", "-r", world_file, "-v", "3"],
        additional_env=gz_env,
        output="both",
    )
    gz_gui = ExecuteProcess(
        cmd=["gz", "sim", "-g"], additional_env=gz_env, output="log"
    )
    # Spawn the model via the gz `create` service. Two-stage gating gets the order right:
    #   1. The spawn itself waits a fixed 4 s (TimerAction below) for gz to cold-start, else the
    #      service call races an unready server.
    #   2. cf2 starts on the spawn process EXITING (OnProcessExit below), NOT a fixed timer. The
    #      CrazySim plugin only binds its UDP ports (19850 cflib / 19950 firmware) once the model is
    #      actually in the world; a fixed timer could fire while the spawn is still finishing (gz
    #      cold-start is slow), starting cf2 before those ports exist → cf2 connects to nothing →
    #      cflib hangs. The service call blocks until done (--timeout 5000 milliseconds), so its exit is a
    #      reliable "plugin is up, ports bound" signal.
    spawn_proc = ExecuteProcess(
        cmd=[
            "gz",
            "service",
            "-s",
            f"/world/{world_name}/create",
            "--reqtype",
            "gz.msgs.EntityFactory",
            "--reptype",
            "gz.msgs.Boolean",
            "--timeout",
            "5000",
            "--req",
            f'sdf_filename: "{model_sdf}", name: "crazyflie_0", '
            f"pose: {{position: {{x: {spawn_x}, y: {spawn_y}, z: 0.05}}}}, allow_renaming: 1",
        ],
        additional_env=gz_env,
        output="both",
    )
    spawn = TimerAction(period=4.0, actions=[spawn_proc])

    # cf2 runs from a per-instance working dir (parity with CrazySim's sitl_singleagent.sh).
    build_0_dir = os.path.join(firmware_dir, "sitl_make", "build", "0")
    os.makedirs(build_0_dir, exist_ok=True)
    firmware_proc = ExecuteProcess(
        cmd=[cf2_bin, str(cffirm_port)], cwd=build_0_dir, output="log"
    )
    firmware = RegisterEventHandler(
        OnProcessExit(target_action=spawn_proc, on_exit=[firmware_proc])
    )
    # ros_gz_bridge: clock + ground-truth odom (remapped to the sim odom topic name) + multiranger.
    bridge = TimerAction(
        period=10.0,
        actions=[
            Node(
                package="ros_gz_bridge",
                executable="parameter_bridge",
                name="sim_crazyflie_bridge",
                output="both",
                arguments=[
                    "/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock",
                    "/cf_0/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
                    "/multiranger@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan",
                ],
                remappings=[("/cf_0/odom", "/model/crazyflie_0/odometry")],
                parameters=[{"use_sim_time": True}],
            )
        ],
    )

    # ── crazyswarm2 + cf_interface (identical to hardware, just over UDP) ────────
    # Delayed until AFTER cf2 (7s) is up + connected to the plugin, else the cflib
    # backend can't reach the SITL at startup and the scan/connect hangs.
    crazyflie_server = TimerAction(
        period=16.0,
        actions=[
            Node(
                package="crazyflie",
                executable="crazyflie_server.py",
                name="crazyflie_server",
                output="both",
                parameters=[server_params, {"use_sim_time": True}],
            )
        ],
    )
    command_node = Node(
        package="cf_interface",
        executable="cf_command_node",
        name="cf_command_node",
        output="both",
        parameters=[shared_params],
    )
    odom_node = Node(
        package="cf_interface",
        executable="cf_odom_node",
        name="cf_odom_node",
        output="both",
        parameters=[{"cf_name": cf_name, "use_sim_time": True}],
    )

    return [
        gz_server,
        gz_gui,
        spawn,
        firmware,
        bridge,
        crazyflie_server,
        command_node,
        odom_node,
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
