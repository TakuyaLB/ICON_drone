#pragma once

#include <Eigen/Core>
#include <atomic>
#include <memory>
#include <mutex>

#include "controller_manager_types.h"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "quadrotor_msgs/msg/next_pos_and_yaw.hpp"
#include "quadrotor_msgs/msg/thrust_and_omega.hpp"
#include "rclcpp/rclcpp.hpp"

namespace ctrl_manager
{
  class TopicManager
  {
  public:
    TopicManager(std::shared_ptr<rclcpp::Node> node);

    bool getNewTargetFlag() const;
    void setNewTargetFlag(const bool& new_target_flag);
    Eigen::Vector4d getNewTarget() const;
    ctrl_manager::OdomWorld getOdom() const;
    void publishThrustAndOmega(const Eigen::Vector4d& ctrl_cmd) const;
    void publishWaypoint(const Eigen::Vector4d& waypoint) const;

  private:
    void nextPosAndYawCallback(const quadrotor_msgs::msg::NextPosAndYaw::SharedPtr msg);
    void odometryCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Subscription<quadrotor_msgs::msg::NextPosAndYaw>::SharedPtr next_pos_and_yaw_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Publisher<quadrotor_msgs::msg::ThrustAndOmega>::SharedPtr thrust_omega_pub_;
    // rclcpp::Publisher<quadrotor_msgs::msg::NextPosAndYaw>::SharedPtr waypoint_pub_;

    std::atomic<bool> new_target_flag_{false};
    mutable std::mutex task_mutex_;
    Eigen::Vector4d next_pos_and_yaw_;
    ctrl_manager::OdomWorld odom_world_;
  };

} // namespace ctrl_manager
