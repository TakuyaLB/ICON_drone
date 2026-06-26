#!/usr/bin/env python3
"""
multiranger_scan_to_cloud — sim/hardware adapter for the multi-ranger.

The real Crazyflie driver publishes the 4 horizontal multi-ranger beams as a
single sensor_msgs/LaserScan on <prefix>/scan, ranges = [back, right, front,
left]. In Gazebo the same sensor is bridged from gz.msgs.LaserScan, with the
identical angle range (min_angle=-pi, increment=pi/2). This node turns either
LaserScan into the sensor_msgs/PointCloud2 that map_ros / buildBeamRays expects.

Because both sim and hardware feed a LaserScan of the same shape, this is the
ONE place where the sim<->hardware difference lives, and it is exercised
identically in both — every sim run validates the exact code that runs on the
real drone. Only the input topic name differs (remapped at launch).

Conversion rule (matches buildBeamRays' hit/miss semantics):
  - a valid return  -> emit a point at (r*cos(az), r*sin(az), 0); map_ros
                       inserts it as OCCUPIED.
  - a no-return     -> drop the beam (range non-finite, 0, or >= range_max);
                       map_ros sees an absent beam and clears free space along
                       it out to max range.
Geometry comes entirely from the LaserScan (angle_min, angle_increment,
range_min, range_max) — nothing about the sensor is hardcoded here.
"""

import math

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan, PointCloud2
from sensor_msgs_py import point_cloud2


class MultirangerScanToCloud(Node):
    def __init__(self):
        super().__init__("multiranger_scan_to_cloud")
        # min_range_m: drop readings closer than this (m). Filters floor-bounce
        # artifacts from the VL53L1X ±13.5° beam cone when the drone is near the
        # ground. Set to 0.0 in sim (no floor bounce); set to ~0.30 for hardware.
        self.min_range_m = self.declare_parameter("min_range_m", 0.0).value
        # Topics are remapped at launch ("scan_in" <- scan_topic, "cloud_out" <- cloud_topic).
        # Sensor-data QoS (best-effort) on both ends: the input is a live sensor
        # stream (ros_gz_bridge and the real cflib driver publish RELIABLE; a
        # best-effort sub is compatible with both), and map_ros subscribes to
        # /map_ros/cloud with rmw_qos_profile_sensor_data, so the output must be
        # best-effort to be QoS-compatible with it.
        self.sub = self.create_subscription(
            LaserScan, "scan_in", self.scan_callback, qos_profile_sensor_data
        )
        self.pub = self.create_publisher(
            PointCloud2, "cloud_out", qos_profile_sensor_data
        )

    def scan_callback(self, scan: LaserScan):
        if len(scan.ranges) >= 4:
            self.get_logger().info(
                f"[back: {scan.ranges[0]:.3f}; right: {scan.ranges[1]:.3f};"
                f" front: {scan.ranges[2]:.3f}; left: {scan.ranges[3]:.3f}]",
                throttle_duration_sec=2.0,
            )
        points = []
        for i, r in enumerate(scan.ranges):
            # Drop no-returns: non-finite, zero, or out of the sensor's range.
            # buildBeamRays treats the absent beam as a miss and clears free space.
            if not math.isfinite(r):
                continue
            if r <= scan.range_min or r >= scan.range_max:
                continue
            # Drop floor-bounce artifacts: readings closer than the configured minimum.
            if r < self.min_range_m:
                continue
            az = scan.angle_min + i * scan.angle_increment
            points.append((r * math.cos(az), r * math.sin(az), 0.0))

        cloud = point_cloud2.create_cloud_xyz32(scan.header, points)
        self.pub.publish(cloud)


def main(args=None):
    rclpy.init(args=args)
    node = MultirangerScanToCloud()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
