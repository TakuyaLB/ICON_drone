"""Check camera-free and camera-equipped ROS contracts without ROS or Kit."""

import importlib.util
from pathlib import Path
import sys
import types
import unittest
from unittest.mock import MagicMock, patch


BRIDGE = Path(__file__).resolve().parents[1] / "simulation/isaac/ros_bridge.py"
HAS_SCIENTIFIC_PYTHON = bool(importlib.util.find_spec("numpy") and importlib.util.find_spec("scipy"))


def odometry():
    return types.SimpleNamespace(
        header=types.SimpleNamespace(),
        pose=types.SimpleNamespace(pose=types.SimpleNamespace(
            position=types.SimpleNamespace(), orientation=types.SimpleNamespace())),
        twist=types.SimpleNamespace(twist=types.SimpleNamespace(
            linear=types.SimpleNamespace(), angular=types.SimpleNamespace())),
    )


def transform():
    return types.SimpleNamespace(
        header=types.SimpleNamespace(),
        transform=types.SimpleNamespace(
            translation=types.SimpleNamespace(), rotation=types.SimpleNamespace()),
    )


@unittest.skipUnless(HAS_SCIENTIFIC_PYTHON, "numpy/scipy are available in Isaac Python")
class RosBridgeTests(unittest.TestCase):
    def setUp(self):
        # Keep scientific modules outside the temporary ROS module registry.
        # patch.dict restores sys.modules, including removal of later imports.
        import numpy
        from scipy.spatial.transform import Rotation

        modules = {}
        for name in ("rclpy", "rclpy.qos", "builtin_interfaces", "builtin_interfaces.msg",
                     "geometry_msgs", "geometry_msgs.msg", "nav_msgs", "nav_msgs.msg",
                     "rosgraph_msgs", "rosgraph_msgs.msg", "tf2_msgs", "tf2_msgs.msg"):
            modules[name] = types.ModuleType(name)
        self.publishers = {}
        self.node = MagicMock()

        def create_publisher(message_type, topic, qos):
            publisher = MagicMock()
            self.publishers[topic] = publisher
            return publisher

        self.node.create_publisher.side_effect = create_publisher
        modules["rclpy"].init = MagicMock()
        modules["rclpy"].create_node = MagicMock(return_value=self.node)
        modules["rclpy"].spin_once = MagicMock()
        modules["rclpy"].shutdown = MagicMock()
        modules["rclpy.qos"].QoSProfile = types.SimpleNamespace
        modules["rclpy.qos"].qos_profile_clock = object()
        modules["builtin_interfaces.msg"].Time = types.SimpleNamespace
        modules["geometry_msgs.msg"].TransformStamped = transform
        modules["nav_msgs.msg"].Odometry = odometry
        modules["rosgraph_msgs.msg"].Clock = types.SimpleNamespace
        modules["tf2_msgs.msg"].TFMessage = types.SimpleNamespace
        # Fail if a camera-free model attempts any camera-related import.
        modules["isaacsim.sensors.camera"] = None
        modules["sensor_msgs.msg"] = None
        context = patch.dict(sys.modules, modules)
        context.start()
        self.addCleanup(context.stop)
        module_spec = importlib.util.spec_from_file_location("tested_ros_bridge", BRIDGE)
        self.module = importlib.util.module_from_spec(module_spec)
        module_spec.loader.exec_module(self.module)
        self.vehicle = MagicMock()
        self.vehicle.prim_path = "/World/fast250"
        dc = self.vehicle.get_dc_interface.return_value
        dc.get_rigid_body_pose.return_value = types.SimpleNamespace(p=[1.0, 2.0, 3.0], r=[0.0, 0.0, 0.0, 1.0])
        dc.get_rigid_body_linear_velocity.return_value = [0.1, 0.2, 0.3]
        dc.get_rigid_body_angular_velocity.return_value = [0.0, 0.0, 0.0]

    def test_camera_free_model_publishes_only_clock_odometry_and_body_tf(self):
        bridge = self.module.IconRosBridge(self.vehicle, {"camera": None, "ros_namespace": "/isaac/fast250"})
        bridge.initialize_camera()
        bridge.publish(0.02)
        self.assertIsNone(bridge.camera)
        self.assertEqual(set(self.publishers), {
            "/clock", "/isaac/fast250/odometry", "/isaac/fast250/odometry_world", "/tf",
        })
        for publisher in self.publishers.values():
            publisher.publish.assert_called_once()
        transforms = self.publishers["/tf"].publish.call_args.args[0].transforms
        self.assertEqual([(item.header.frame_id, item.child_frame_id) for item in transforms], [("world", "base_link")])
        message = self.publishers["/isaac/fast250/odometry"].publish.call_args.args[0]
        self.assertEqual(message.pose.pose.position.z, 3.0)
        self.assertEqual(message.twist.twist.linear.x, 0.1)
        bridge.close()
        self.node.destroy_node.assert_called_once()

    def test_x500_retains_camera_topics_and_optical_transforms(self):
        camera_module = types.ModuleType("isaacsim.sensors.camera")
        camera_module.Camera = MagicMock()
        camera_module.Camera.return_value.get_current_frame.return_value = {}
        messages = types.ModuleType("sensor_msgs.msg")
        messages.CameraInfo = types.SimpleNamespace
        messages.Image = types.SimpleNamespace
        self.vehicle.prim_path = "/World/x500"
        with patch.dict(sys.modules, {"isaacsim.sensors.camera": camera_module, "sensor_msgs.msg": messages}):
            bridge = self.module.IconRosBridge(self.vehicle, {"camera": {
                "position": [0.13233, 0.0, 0.02078], "width": 640, "height": 480,
                "horizontal_fov": 1.274, "near": 0.2, "far": 19.1,
            }})
            bridge.initialize_camera()
            bridge.publish(0.02)
        self.assertEqual(set(self.publishers), {
            "/clock", "/tf", "/isaac/x500/odometry", "/isaac/x500/odometry_world",
            "/isaac/x500/camera_pose", "/isaac/x500/depth", "/isaac/x500/camera_info",
        })
        self.assertEqual(camera_module.Camera.call_args.kwargs["prim_path"], "/World/x500/body/depth_camera")
        camera_module.Camera.return_value.initialize.assert_called_once()
        transforms = self.publishers["/tf"].publish.call_args.args[0].transforms
        self.assertEqual([item.child_frame_id for item in transforms], ["base_link", "camera_flu", "camera_optical"])
        bridge.close()


if __name__ == "__main__":
    unittest.main()
