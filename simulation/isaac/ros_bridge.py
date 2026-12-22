"""Publish the frame/clock contract consumed by ICON using Isaac's ROS Python.

Import only after SimulationApp and isaacsim.ros2.bridge are enabled. The
world-velocity odometry topic deliberately follows ICON's legacy convention;
the separate body-velocity topic follows the ROS Odometry convention.
"""

from collections import deque

import numpy as np
from scipy.spatial.transform import Rotation

import rclpy
from rclpy.qos import QoSProfile, qos_profile_clock
from builtin_interfaces.msg import Time
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage


def stamp(seconds):
    nanoseconds = round(seconds * 1_000_000_000)
    return Time(sec=nanoseconds // 1_000_000_000, nanosec=nanoseconds % 1_000_000_000)


def set_vector(message, values):
    message.x, message.y, message.z = (float(v) for v in values)


def set_quaternion(message, xyzw):
    message.x, message.y, message.z, message.w = (float(v) for v in xyzw)


class IconRosBridge:
    def __init__(self, vehicle, spec):
        self.vehicle = vehicle
        self.spec = spec
        self.camera_spec = spec.get("camera")
        self.camera = None
        self.namespace = spec.get("ros_namespace", "/isaac/x500").rstrip("/")
        rclpy.init(args=[])
        self.node = rclpy.create_node("icon_isaac_bridge")
        qos = QoSProfile(depth=5)
        self.clock_pub = self.node.create_publisher(Clock, "/clock", qos_profile_clock)
        self.body_pub = self.node.create_publisher(Odometry, f"{self.namespace}/odometry", qos)
        self.world_pub = self.node.create_publisher(Odometry, f"{self.namespace}/odometry_world", qos)
        self.tf_pub = self.node.create_publisher(TFMessage, "/tf", qos)
        if self.camera_spec is not None:
            self._create_camera(qos)

    def _create_camera(self, qos):
        from sensor_msgs.msg import CameraInfo, Image
        from isaacsim.sensors.camera import Camera

        self.last_image_time = -1.0
        self.pose_history = deque(maxlen=20)
        self.camera_pose_pub = self.node.create_publisher(Odometry, f"{self.namespace}/camera_pose", qos)
        self.depth_pub = self.node.create_publisher(Image, f"{self.namespace}/depth", qos)
        self.info_pub = self.node.create_publisher(CameraInfo, f"{self.namespace}/camera_info", qos)
        self.camera = Camera(
            prim_path=f"{self.vehicle.prim_path}/body/depth_camera",
            name=f"{self.vehicle.prim_path.rsplit('/', 1)[-1]}_depth_camera",
            frequency=25,
            resolution=(self.camera_spec["width"], self.camera_spec["height"]),
            translation=np.array(self.camera_spec["position"]),
            orientation=np.array([1.0, 0.0, 0.0, 0.0]),
        )
        # Camera's 'world' axes mean +X forward, +Y left, +Z up. It converts
        # this to USD's -Z-forward camera axes internally.
        self.camera.set_local_pose(
            translation=np.array(self.camera_spec["position"]),
            orientation=np.array([1.0, 0.0, 0.0, 0.0]),
            camera_axes="world",
        )
        self.camera.set_focal_length(0.02)
        self.camera.set_horizontal_aperture(0.04 * np.tan(self.camera_spec["horizontal_fov"] / 2))
        self.camera.set_clipping_range(self.camera_spec["near"], self.camera_spec["far"])

    def initialize_camera(self):
        if self.camera is not None:
            self.camera.initialize()
            # Distance along the optical axis, not Euclidean distance to camera.
            self.camera.add_distance_to_image_plane_to_frame()

    @staticmethod
    def odometry(timestamp, position, attitude, linear, angular, child):
        msg = Odometry()
        msg.header.stamp = timestamp
        msg.header.frame_id = "world"
        msg.child_frame_id = child
        set_vector(msg.pose.pose.position, position)
        set_quaternion(msg.pose.pose.orientation, attitude)
        set_vector(msg.twist.twist.linear, linear)
        set_vector(msg.twist.twist.angular, angular)
        return msg

    def publish(self, sim_time):
        timestamp = stamp(sim_time)
        self.clock_pub.publish(Clock(clock=timestamp))
        dc = self.vehicle.get_dc_interface()
        path = getattr(self.vehicle, "asset_prim_path", self.vehicle.prim_path)
        body = dc.get_rigid_body(f"{path}/body")
        pose = dc.get_rigid_body_pose(body)
        position = np.array(pose.p)
        attitude = np.array(pose.r)  # dynamic_control uses xyzw
        rotation = Rotation.from_quat(attitude)
        world_velocity = np.array(dc.get_rigid_body_linear_velocity(body))
        world_angular = np.array(dc.get_rigid_body_angular_velocity(body))
        body_angular = rotation.inv().apply(world_angular)
        body_velocity = rotation.inv().apply(world_velocity)
        self.body_pub.publish(self.odometry(timestamp, position, attitude, body_velocity, body_angular, "base_link"))
        self.world_pub.publish(self.odometry(timestamp, position, attitude, world_velocity, world_angular, "base_link"))

        frame_poses = [
            ("world", "base_link", position, attitude),
        ]
        if self.camera is not None:
            camera_offset_world = rotation.apply(self.camera_spec["position"])
            camera_position = position + camera_offset_world
            camera_velocity = world_velocity + np.cross(world_angular, camera_offset_world)
            self.pose_history.append((sim_time, camera_position, attitude, camera_velocity, world_angular))
            frame_poses.extend([
                ("base_link", "camera_flu", self.camera_spec["position"], [0.0, 0.0, 0.0, 1.0]),
                ("camera_flu", "camera_optical", [0.0, 0.0, 0.0], [-0.5, 0.5, -0.5, 0.5]),
            ])
        transforms = []
        for parent, child, translation, quaternion in frame_poses:
            transform = TransformStamped()
            transform.header.stamp = timestamp
            transform.header.frame_id = parent
            transform.child_frame_id = child
            set_vector(transform.transform.translation, translation)
            set_quaternion(transform.transform.rotation, quaternion)
            transforms.append(transform)
        self.tf_pub.publish(TFMessage(transforms=transforms))
        if self.camera is not None:
            self._publish_camera()
        rclpy.spin_once(self.node, timeout_sec=0.0)

    def _publish_camera(self):
        from sensor_msgs.msg import CameraInfo, Image

        frame = self.camera.get_current_frame()
        depth = frame.get("distance_to_image_plane")
        image_time = float(frame.get("rendering_time", -1.0))
        if depth is not None and depth.size and image_time > self.last_image_time:
            self.last_image_time = image_time
            # Render annotations can arrive after the frame was captured.
            # Pair with the recorded capture pose instead of relabeling a
            # delayed image as current. Reject frames with no matching pose.
            sample = min(self.pose_history, key=lambda entry: abs(entry[0] - image_time))
            if abs(sample[0] - image_time) > 0.0041:
                return
            image_stamp = stamp(image_time)
            self.camera_pose_pub.publish(self.odometry(image_stamp, *sample[1:], "camera_flu"))
            depth = np.asarray(depth, dtype="<f4").copy()
            depth[~np.isfinite(depth) | (depth < self.camera_spec["near"]) | (depth > self.camera_spec["far"])] = 0.0
            msg = Image()
            msg.header.stamp = image_stamp
            msg.header.frame_id = "camera_optical"
            msg.height, msg.width = depth.shape
            msg.encoding = "32FC1"
            msg.is_bigendian = False
            msg.step = msg.width * 4
            msg.data = depth.tobytes()
            self.depth_pub.publish(msg)

            info = CameraInfo()
            info.header = msg.header
            info.width, info.height = msg.width, msg.height
            fx = msg.width / (2 * np.tan(self.camera_spec["horizontal_fov"] / 2))
            cx, cy = msg.width / 2, msg.height / 2
            info.distortion_model = "plumb_bob"
            info.d = [0.0] * 5
            info.k = [fx, 0.0, cx, 0.0, fx, cy, 0.0, 0.0, 1.0]
            info.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
            info.p = [fx, 0.0, cx, 0.0, 0.0, fx, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
            self.info_pub.publish(info)

    def close(self):
        self.node.destroy_node()
        rclpy.shutdown()
