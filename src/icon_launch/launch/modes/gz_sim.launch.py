"""
Gazebo simulation mode: starts PX4 SITL, MicroXRCEAgent, QGroundControl,
ros_gz_bridge, px4_command_node, and px4_odom_node.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, ExecuteProcess, TimerAction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import os
import shutil
import subprocess
import yaml


def _terminal(cmd):
    # Mirror original launch_drone_circle.sh wrapper():
    #   gnome-terminal -- bash -c "$1 && exit"
    # If cmd fails, '&& exit' is skipped, keeping the terminal open for debugging.
    return ExecuteProcess(
        cmd=['gnome-terminal', '--', 'bash', '-c', f'{cmd} && exit'],
        output='both',
    )


def _find_micro_xrce():
    for name in ['micro-xrce-dds-agent', 'MicroXRCEAgent']:
        path = shutil.which(name)
        if path:
            return path  # return absolute path to avoid PATH issues inside gnome-terminal
    return 'MicroXRCEAgent'


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration('yaml_path').perform(context)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    gz_world    = cfg.get('gz_world',    'baylands')
    gz_airframe = cfg.get('gz_airframe', 'x500_depth')
    bridge_topics = cfg.get('gz_bridge_topics', [])

    # yaml_path is always the installed absolute path:
    # <workspace>/install/icon_launch/share/icon_launch/config/<model>.yaml
    # 5 levels up from its dirname → workspace root (ICON/); one more → Drone_Nav/
    workspace_dir = os.path.normpath(
        os.path.join(os.path.dirname(yaml_path), '..', '..', '..', '..', '..'))
    drone_nav_dir  = os.path.dirname(workspace_dir)
    px4_dir        = os.path.join(drone_nav_dir, 'PX4-Autopilot')
    setup_bash     = os.path.join(workspace_dir, 'install', 'setup.bash')
    qgc_path       = os.path.join(drone_nav_dir, 'QGroundControl-x86_64.AppImage')
    micro_xrce_cmd = _find_micro_xrce()

    if not os.path.isdir(px4_dir):
        raise RuntimeError(f"PX4-Autopilot not found at: {px4_dir}")

    # Kill stale Gazebo synchronously BEFORE spawning any terminal.
    # 'gz sim' is actually a Ruby script, so its kernel process name is 'ruby', not 'gz'.
    # pkill -x gz therefore never matches. Use pkill -f "gz sim" to match the command line.
    # This is safe: the PX4 terminal cmdline contains "gz_<airframe>", not "gz sim".
    subprocess.run(['pkill', '-f', 'gz sim'], check=False)

    actions = [
        # PX4 SITL — source workspace so Gazebo libs are on LD_LIBRARY_PATH
        _terminal(
            f'source {setup_bash} && sleep 2 && cd {px4_dir} && '
            f'PX4_GZ_WORLD={gz_world} PX4_SIM_SPEED_FACTOR=1.0 make px4_sitl gz_{gz_airframe}'
        ),
        # MicroXRCEAgent — use absolute path from shutil.which to avoid PATH issues
        _terminal(f'{micro_xrce_cmd} udp4 -p 8888'),
    ]

    # QGroundControl — optional, skip if AppImage not found
    if os.path.exists(qgc_path):
        actions.append(_terminal(qgc_path))

    # ros_gz_bridge — delayed 21 s to let Gazebo and PX4 come up
    if bridge_topics:
        actions.append(TimerAction(period=21.0, actions=[
            ExecuteProcess(
                cmd=['ros2', 'run', 'ros_gz_bridge', 'parameter_bridge'] + bridge_topics,
                output='both',
            )
        ]))

    # px4_command_node needs only a small subset of the drone params
    px4_params = {
        'agent_mass':    float(cfg.get('agent_mass',    2.66)),
        'max_thrust':    float(cfg.get('max_thrust',    34.192)),
        'g':             float(cfg.get('g',             9.81)),
        'use_FUEL_flag': bool(cfg.get('use_FUEL_flag',  False)),
    }

    # PX4 interface nodes
    actions += [
        Node(
            package='px4_interface',
            executable='px4_command_node',
            name='px4_command_node',
            output='both',
            parameters=[px4_params],
        ),
        Node(
            package='px4_interface',
            executable='px4_odom_node',
            name='px4_odom_node',
            output='both',
        ),
    ]

    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('yaml_path', description='Absolute path to drone config YAML'),
        OpaqueFunction(function=launch_setup),
    ])
