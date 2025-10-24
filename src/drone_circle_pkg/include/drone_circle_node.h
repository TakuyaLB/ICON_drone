// I had no idea __VA_ARGS__ existed until I read GCC's warning carefully
#define RCLCPP_INFO_THROTTLE_THIS(...) \
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), __VA_ARGS__)

#include "px4_msgs/msg/offboard_control_mode.hpp"
#include "px4_msgs/msg/trajectory_setpoint.hpp"
#include "px4_msgs/msg/vehicle_command.hpp"
#include "px4_msgs/msg/vehicle_command_ack.hpp"
#include "px4_msgs/msg/vehicle_control_mode.hpp"
#include "px4_msgs/msg/vehicle_rates_setpoint.hpp"
#include "px4_ros_com/frame_transforms.h"
#include "quadrotor_msgs/msg/next_pos_and_yaw.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"
#include "quadrotor_msgs/msg/thrust_and_omega.hpp"

#include "utilities/common_types.h"
#include <chrono>
#include <cmath>
#include <iostream>
#include <rclcpp/rclcpp.hpp>

class DroneCircleNode : public rclcpp::Node
{
public:
  DroneCircleNode(const utilities::AllParams& params);

private:
  // subscriber callbacks
  void nextPosAndYawCallback(const quadrotor_msgs::msg::NextPosAndYaw::SharedPtr msg);
  void thrustOmegaCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg);
  void bsplineNextPosAndYawCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg);
  void acknowledgeCallback(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg);

  // publishing functions
  void publish_offboard_control_mode();
  void publish_vehicle_command(unsigned int command, float param1 = 0.0, float param2 = 0.0);

  // miscellaneous
  double normalize_thrust(double thrust);

private:
  // subscriptions
  rclcpp::Subscription<quadrotor_msgs::msg::NextPosAndYaw>::SharedPtr next_pos_and_yaw_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr bspline_next_pos_and_yaw_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::ThrustAndOmega>::SharedPtr thrust_omega_sub_;
  rclcpp::Subscription<px4_msgs::msg::VehicleCommandAck>::SharedPtr acknowledge_sub_;

  // publishers
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_publisher_;
  rclcpp::Publisher<px4_msgs::msg::TrajectorySetpoint>::SharedPtr trajectory_setpoint_publisher_;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_publisher_;
  rclcpp::Publisher<px4_msgs::msg::VehicleRatesSetpoint>::SharedPtr thrust_omega_publisher_;

  // things related to the timer
  int timer_counter_; // how many times timer_callback has been called
  int arm_delay_;     // measured in multiples of publish_frequency_
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::milliseconds publish_frequency_;
  int log_frequency_; // in milliseconds

  // messages that will be repeatedly published
  px4_msgs::msg::TrajectorySetpoint traj_setpoint_msg_;
  px4_msgs::msg::VehicleRatesSetpoint thrust_omega_msg_;

  // whether to use position setpoints from FUEL
  // or to use thrust and body rate commands from us
  bool use_FUEL_flag_;
  bool exploration_triggered_ = false;
  double agent_mass_; // [kg]
  double max_thrust_; // [N]
  double g_;          // gravitational acceleration

  // these flags determine if PX4 has sent acknowledgement
  // messages to us to confirm they have received our commands
  bool acknowledged_mode_switch_;
  bool acknowledged_arm_;
};