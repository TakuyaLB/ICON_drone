#pragma once

// convenience
#define RCLCPP_DEBUG_NODE(...) \
  RCLCPP_DEBUG(node_->get_logger(), __VA_ARGS__)
#define RCLCPP_INFO_NODE(...) \
  RCLCPP_INFO(node_->get_logger(), __VA_ARGS__)
#define RCLCPP_INFO_STREAM_NODE(...) \
  RCLCPP_INFO_STREAM(node_->get_logger(), __VA_ARGS__)
#define RCLCPP_WARN_NODE(...) \
  RCLCPP_WARN(node_->get_logger(), __VA_ARGS__)
#define RCLCPP_ERROR_NODE(...) \
  RCLCPP_ERROR(node_->get_logger(), __VA_ARGS__)

#include <Eigen/Core>
#include <Eigen/Geometry>

namespace ctrl_manager
{
  enum Status {
    INIT,
    IDLE,
    NEW_TARGET,
    EXECUTING,
    TASK_COMPLETE,
    LANDING
  };

  struct OdomWorld {
    Eigen::Vector3d odom_pos = Eigen::Vector3d::Zero();              // position, world ENU
    Eigen::Vector3d odom_vel = Eigen::Vector3d::Zero();              // linear velocity, world ENU
    Eigen::Quaterniond odom_orient = Eigen::Quaterniond::Identity(); // orientation, ROS (FLU body in ENU world). BODY-frame angular velocity = gyro rates (p, q, r). NOT Euler-angle rates (roll/pitch/yaw derivatives). Currently unused by the controller — getOdom() returns head<9>() and drops this; see TopicManager::convertToState.
    Eigen::Vector3d odom_angular_rate = Eigen::Vector3d::Zero();
  };

} // namespace ctrl_manager
