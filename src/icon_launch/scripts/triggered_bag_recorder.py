#!/usr/bin/env python3
"""Start `ros2 bag record` on the first message on a trigger topic, not at launch.

Recording from launch time would capture arming and the initial hover, which is dead
weight in the bag and puts every run's t=0 in a different place. What counts as the start
of a run differs by mode, so the trigger topic is a parameter:

  * Crazyflie hardware: /<cf_name>/icon_takeoff_started — cf_command_node announces the
    WAITING_FOR_GO -> READY transition (armed, streaming, lifting off). icon_takeoff is a
    service, so this announcement is the only way a subscriber can observe takeoff.
  * Everything else: /waypoint_generator/waypoints — the RViz nav goal, which is what moves
    the exploration FSM out of WAIT_TRIGGER.

The message type is resolved at runtime from the trigger_type parameter, so one node serves
both triggers. QoS durability must match the publisher (trigger_transient_local): a
TRANSIENT_LOCAL subscriber will not connect to a VOLATILE publisher at all, so getting this
wrong makes the trigger silently never fire.

The recorder is shut down with SIGINT, not SIGTERM: rosbag2 finalizes the bag and writes
metadata.yaml on SIGINT. Without that you get a .db3 with no metadata.
"""

import importlib
import os
import signal
import subprocess

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def import_msg_type(type_name):
    """'nav_msgs/msg/Path' -> the Path class."""
    pkg, kind, msg = type_name.split("/")
    return getattr(importlib.import_module(f"{pkg}.{kind}"), msg)


class TriggeredBagRecorder(Node):
    def __init__(self):
        super().__init__("triggered_bag_recorder")
        self.declare_parameter("topics", ["/pathfg/debug"])
        self.declare_parameter("bag_dir", "")
        self.declare_parameter("trigger_topic", "/waypoint_generator/waypoints")
        self.declare_parameter("trigger_type", "nav_msgs/msg/Path")
        self.declare_parameter("trigger_transient_local", False)
        self.declare_parameter("record_use_sim_time", False)

        self._topics = self.get_parameter("topics").value
        self._bag_dir = self.get_parameter("bag_dir").value
        self._record_use_sim_time = self.get_parameter("record_use_sim_time").value
        trigger_topic = self.get_parameter("trigger_topic").value
        trigger_type = self.get_parameter("trigger_type").value
        transient_local = self.get_parameter("trigger_transient_local").value

        self._proc = None
        # Durability must match the publisher: a TRANSIENT_LOCAL subscriber will not connect
        # to a VOLATILE publisher at all. The Crazyflie takeoff announcement is a one-shot
        # latched (transient-local) publish, so it needs TRANSIENT_LOCAL here to survive this
        # node subscribing late. The nav goal is an ordinary volatile publisher.
        qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=(
                DurabilityPolicy.TRANSIENT_LOCAL
                if transient_local
                else DurabilityPolicy.VOLATILE
            ),
        )
        self._sub = self.create_subscription(
            import_msg_type(trigger_type), trigger_topic, self._on_trigger, qos
        )
        self.get_logger().info(f"[bag] armed — waiting for trigger on {trigger_topic}")

    def _on_trigger(self, _msg):
        if self._proc is not None:
            return  # already recording; the trigger can fire more than once

        cmd = ["ros2", "bag", "record", "-o", self._bag_dir, *self._topics]
        if self._record_use_sim_time:
            cmd.append("--use-sim-time")

        os.makedirs(os.path.dirname(self._bag_dir), exist_ok=True)
        # New process group so the SIGINT on shutdown reaches the recorder itself.
        self._proc = subprocess.Popen(cmd, start_new_session=True)
        self.get_logger().info(
            f"[bag] exploration triggered — recording {' '.join(self._topics)} to {self._bag_dir}"
        )

    def stop(self):
        if self._proc is None or self._proc.poll() is not None:
            return
        # SIGINT, not SIGTERM: rosbag2 closes and finalizes the bag on SIGINT.
        self.get_logger().info("[bag] stopping recorder and closing bag...")
        os.killpg(os.getpgid(self._proc.pid), signal.SIGINT)
        try:
            self._proc.wait(timeout=10.0)
        except subprocess.TimeoutExpired:
            self.get_logger().warn("[bag] recorder did not exit in 10s — killing it")
            os.killpg(os.getpgid(self._proc.pid), signal.SIGKILL)


def main():
    rclpy.init()
    node = TriggeredBagRecorder()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
