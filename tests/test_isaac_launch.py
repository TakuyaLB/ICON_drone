"""Launch selection and ROS configuration checks without starting ROS or Isaac.

Small launch API stand-ins exercise our Python decisions, not ROS execution.
"""

import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import patch

import yaml


SHARE = Path(__file__).resolve().parents[1] / "src/icon_launch"


class Action:
    def __init__(self, *args, **kwargs):
        self.args = args
        self.kwargs = kwargs


class Configuration:
    def __init__(self, name):
        self.name = name

    def perform(self, context):
        return context[self.name]


class Condition(Action):
    def evaluate(self, context):
        return self.args[0].perform(context).lower() == "true"


def load_launch(relative):
    spec = importlib.util.spec_from_file_location("tested_launch", SHARE / "launch" / relative)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class LaunchTests(unittest.TestCase):
    def setUp(self):
        modules = {}
        for name in ("launch", "launch.actions", "launch.conditions", "launch.substitutions",
                     "launch.logging", "launch.launch_description_sources", "launch_ros",
                     "launch_ros.actions", "ament_index_python", "ament_index_python.packages"):
            modules[name] = types.ModuleType(name)
        modules["launch"].LaunchDescription = Action
        for name in ("DeclareLaunchArgument", "OpaqueFunction", "IncludeLaunchDescription", "TimerAction", "ExecuteProcess"):
            setattr(modules["launch.actions"], name, Action)
        modules["launch.conditions"].IfCondition = Condition
        modules["launch.substitutions"].LaunchConfiguration = Configuration
        modules["launch.launch_description_sources"].PythonLaunchDescriptionSource = Action
        modules["launch_ros.actions"].Node = Action
        modules["ament_index_python.packages"].get_package_share_directory = lambda _: str(SHARE)
        context = patch.dict(sys.modules, modules)
        context.start()
        self.addCleanup(context.stop)

    def test_isaac_attach_can_skip_navigation(self):
        launch = load_launch("bringup.launch.py")
        actions = launch.launch_setup({"drone_model": "x500_isaac", "mode": "", "launch_navigation": "false"})
        self.assertTrue(actions[0].args[0].args[0].endswith("modes/sim_isaac.launch.py"))
        self.assertFalse(actions[1].kwargs["condition"].evaluate({"launch_navigation": "false"}))
        self.assertTrue(actions[1].kwargs["condition"].evaluate({"launch_navigation": "true"}))

    def test_existing_models_and_explicit_modes_keep_their_selection(self):
        launch = load_launch("bringup.launch.py")
        for model, mode, expected in (("x500_depth", "", "sim_px4"), ("crazyflie", "", "sim_crazyflie"),
                                      ("crazyflie", "hardware_crazyflie", "hardware_crazyflie")):
            actions = launch.launch_setup({"drone_model": model, "mode": mode})
            self.assertTrue(actions[0].args[0].args[0].endswith(f"modes/{expected}.launch.py"))

    def test_attach_starts_agent_and_px4_nodes_only(self):
        launch = load_launch("modes/sim_isaac.launch.py")
        with patch.object(launch.shutil, "which", return_value="/test/MicroXRCEAgent"):
            actions = launch.launch_setup({"yaml_path": str(SHARE / "config/x500_isaac.yaml")})
        self.assertEqual(len(actions), 3)
        self.assertEqual(actions[0].kwargs["cmd"], ["/test/MicroXRCEAgent", "udp4", "-p", "8888"])
        self.assertEqual([action.kwargs["executable"] for action in actions[1:]], ["px4_command_node", "px4_odom_node"])
        self.assertTrue(all(action.kwargs["parameters"][-1]["use_sim_time"] for action in actions[1:]))
        self.assertTrue(actions[1].kwargs["parameters"][0]["await_first_position_command"])

    def test_isaac_default_does_not_wait_for_unimplemented_lidar(self):
        cfg = yaml.safe_load((SHARE / "config/x500_isaac.yaml").read_text())
        self.assertEqual(cfg["map_ros/sensor_mode"], "depth")
        self.assertEqual(cfg["controller_choice"], "px4_position")
        self.assertAlmostEqual(cfg["ctrl_input_min"][0], -cfg["agent_mass"] * cfg["g"])
        self.assertAlmostEqual(cfg["ctrl_input_max"][0], cfg["max_thrust"] - cfg["agent_mass"] * cfg["g"])
        launch = load_launch("navigation_algorithms.launch.py")
        self.assertEqual(launch._resolve_controller(cfg, "sim_isaac")[0], "px4_position")
        with self.assertRaises(RuntimeError):
            launch._resolve_controller({"controller_choice": "cf_mellinger"}, "sim_isaac")


if __name__ == "__main__":
    unittest.main()
