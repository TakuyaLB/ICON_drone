#ifndef PX4_INTERFACE__PX4_COMMAND_NODE_H
#define PX4_INTERFACE__PX4_COMMAND_NODE_H

#define RCLCPP_INFO_THROTTLE_THIS(...) \
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), __VA_ARGS__)

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_command_ack.hpp"
#include "px4_msgs/msg/vehicle_control_mode.hpp"
#include "px4_msgs/msg/vehicle_rates_setpoint.hpp"
#include "px4_ros_com/frame_transforms.h"
#include "quadrotor_msgs/msg/position_command.hpp"
#include "quadrotor_msgs/msg/thrust_and_omega.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>

class PX4CommandNode : public rclcpp::Node
{
public:
  PX4CommandNode();

private:
  void thrustOmegaCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg);
  void bsplineNextPosAndYawCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg);
  void acknowledgeCallback(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg);

  void publish_offboard_control_mode();
  void publish_vehicle_command(unsigned int command, float param1 = 0.0, float param2 = 0.0);
  void publish_trajectory_setpoint();
  // ICON plans in ENU, PX4 takes NED: the one place that conversion lives.
  void setTrajSetpointFromENU(const Eigen::Vector3d& pos_enu, double yaw_enu);

  double normalize_thrust(double thrust);

private:
  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr bspline_next_pos_and_yaw_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::ThrustAndOmega>::SharedPtr thrust_omega_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr acknowledge_sub_;

  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;
  rclcpp::Publisher<px4_msgs::msg::VehicleRatesSetpoint>::SharedPtr thrust_omega_publisher_;

  int timer_counter_;
  int arm_delay_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::milliseconds publish_frequency_;
  int log_frequency_;
  double agent_mass_;
  double max_thrust_;
  double g_;
  bool use_px4_position_ctrl_;
  bool holding_init_hover_ = false;
  bool awaiting_position_command_ = false;

  px4_msgs::msg::TrajectorySetpoint traj_setpoint_msg_;
  px4_msgs::msg::VehicleRatesSetpoint thrust_omega_msg_;

  bool acknowledged_mode_switch_;
  bool acknowledged_arm_;
};

#endif // PX4_INTERFACE__PX4_COMMAND_NODE_H
