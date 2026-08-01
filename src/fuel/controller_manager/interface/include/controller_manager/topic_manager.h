#pragma once

#define EIGEN_MATRIXBASE_PLUGIN "controller_manager/canonical_euler_angles.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>

#include "controller_manager_types.h"
#include "geometry_msgs/msg/point.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "quadrotor_msgs/msg/next_pos_and_yaw.hpp"
#include "quadrotor_msgs/msg/thrust_and_omega.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "visualization_msgs/msg/marker.hpp"

namespace ctrl_manager
{
  enum class PUBTYPE {
    PUB_AGENT = 0,
    PUB_TRAVELLED_TRAJ = 1,
    PUB_LOCAL_PATH = 2,
    PUB_NEXT_POS_AND_YAW = 3,
    PUB_PREDICTED_POSES = 4,
    PUB_AUXI_REF = 5,
    PUB_GLOBAL_PATH = 6,
    PUB_LOCAL_TARGET = 7,
  };

  class TopicManager
  {
  public:
    TopicManager(std::shared_ptr<rclcpp::Node> node);

    bool getNewTargetFlag() const;
    bool isExplorationFinished() const;
    void setNewTargetFlag(const bool& new_target_flag);
    Eigen::Vector4d getNewTarget(std::vector<Eigen::Vector3d>& path_out) const;
    Eigen::VectorXd getOdom() const;
    void publishThrustAndOmega(const Eigen::Vector4d& ctrl_cmd) const;
    void publishDebug(const Eigen::VectorXd& state, const Eigen::VectorXd& ref_state, double s, const Eigen::Vector4d& ctrl_cmd, double t_governor_ms, double t_mpc_ms, double t_total_ms) const;
    Eigen::VectorXd convertToState(const ctrl_manager::OdomWorld& odom_world) const;
    void displayTrajWithColor(std::vector<Eigen::Vector4d>& path,
                              double resolution,
                              const Eigen::Vector4d color,
                              int id,
                              int pub_type,
                              bool show_yaw = true);

  private:
    void nextPosAndYawCallback(const quadrotor_msgs::msg::NextPosAndYaw::SharedPtr msg);
    void px4OdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void gazeboOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Subscription<quadrotor_msgs::msg::NextPosAndYaw>::SharedPtr next_pos_and_yaw_sub_;
    rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr exploration_finished_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr px4_odom_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gazebo_odom_sub_;
    rclcpp::Publisher<quadrotor_msgs::msg::ThrustAndOmega>::SharedPtr thrust_omega_pub_;
    rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr debug_pub_;
    std::vector<rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr> traj_pub_;
    // rclcpp::Publisher<quadrotor_msgs::msg::NextPosAndYaw>::SharedPtr waypoint_pub_;

    bool controller_use_gazebo_odom_{false};
    std::atomic<bool> new_target_flag_{false};
    std::atomic<bool> exploration_finished_{false};
    mutable std::mutex task_mutex_;
    Eigen::Vector4d next_pos_and_yaw_;
    std::vector<Eigen::Vector3d> next_path_;
    ctrl_manager::OdomWorld px4_odom_;
    ctrl_manager::OdomWorld gazebo_odom_;
  };

} // namespace ctrl_manager
