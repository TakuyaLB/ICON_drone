#pragma once

// convenience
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
    SAFETY_HOVERING,
    LANDING
  };

  struct OdomWorld {
    Eigen::Vector3d odom_pos = Eigen::Vector3d::Zero();
    Eigen::Vector3d odom_vel = Eigen::Vector3d::Zero();
    Eigen::Quaterniond odom_orient = Eigen::Quaterniond::Identity();
    Eigen::Vector3d odom_angular_rate = Eigen::Vector3d::Zero();
  };

} // namespace ctrl_manager
