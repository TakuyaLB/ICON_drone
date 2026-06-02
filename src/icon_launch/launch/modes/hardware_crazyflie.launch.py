"""
Real Crazyflie hardware mode (cflib-based).

Unlike PX4 hardware, the Crazyflie communicates via Bitcraze's cflib Python
library over USB or Crazyradio PA — no MicroXRCEAgent, no PX4 MAVLink.

TODO (deferred): implement cflib_command_node and cflib_odom_node in
src/flight_controller/cflib_interface/ once the hardware translation layer
(ICON control output → cflib setpoint API) is ready.

Until then, this file serves as a placeholder that documents the intended
architecture and lets bringup.launch.py route correctly:
  ros2 launch icon_launch bringup.launch.py drone_model:=crazyflie mode:=hardware_crazyflie
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
import yaml
import os


def launch_setup(context, *args, **kwargs):
    yaml_path = LaunchConfiguration('yaml_path').perform(context)

    with open(yaml_path) as f:
        cfg = yaml.safe_load(f)

    radio_uri = cfg.get('crazyflie_radio_uri', 'radio://0/80/2M/E7E7E7E7E7')

    raise NotImplementedError(
        "\n\n"
        "hardware_crazyflie mode is not yet implemented.\n"
        f"  Radio URI from config: {radio_uri}\n"
        "  Waiting for: cflib_command_node and cflib_odom_node in\n"
        "  src/flight_controller/cflib_interface/\n"
    )


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('yaml_path', description='Absolute path to drone config YAML'),
        OpaqueFunction(function=launch_setup),
    ])
