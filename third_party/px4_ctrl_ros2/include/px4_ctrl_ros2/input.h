#ifndef __INPUT_H
#define __INPUT_H

#include <Eigen/Dense>
#include <rclcpp/rclcpp.hpp>

#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/manual_control_setpoint.hpp> // UPDATED INCLUDE
#include <px4_msgs/msg/vehicle_status.hpp>
#include <quadrotor_msgs/msg/position_command.hpp>
#include <quadrotor_msgs/msg/takeoff_land.hpp>
#include <sensor_msgs/msg/battery_state.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include "PX4CtrlParam.h"

class RC_Data_t
{
public:
  double mode{0.0};
  double gear{0.0};
  double reboot_cmd{0.0};
  double last_mode{-1.0};
  double last_gear{-1.0};
  double last_reboot_cmd{-1.0};
  bool have_init_last_mode{false};
  bool have_init_last_gear{false};
  bool have_init_last_reboot_cmd{false};
  double ch[4];

  px4_msgs::msg::ManualControlSetpoint msg; // UPDATED MSG TYPE
  rclcpp::Time rcv_stamp{0, 0, RCL_ROS_TIME};

  bool is_command_mode{true};
  bool enter_command_mode{false};
  bool is_hover_mode{true};
  bool enter_hover_mode{false};
  bool toggle_reboot{false};

  static constexpr double GEAR_SHIFT_VALUE = 0.75;
  static constexpr double API_MODE_THRESHOLD_VALUE = 0.75;
  static constexpr double REBOOT_THRESHOLD_VALUE = 0.5;
  static constexpr double DEAD_ZONE = 0.25;

  RC_Data_t();
  void check_validity();
  bool check_centered();
  void feed(const px4_msgs::msg::ManualControlSetpoint::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock); // UPDATED ARGUMENT
  bool is_received(const rclcpp::Time& now_time);
};

class Odom_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  Eigen::Quaterniond q;
  Eigen::Vector3d w;

  nav_msgs::msg::Odometry msg;
  rclcpp::Time rcv_stamp{0, 0, RCL_ROS_TIME};
  bool recv_new_msg{false};

  Odom_Data_t();
  void feed(const nav_msgs::msg::Odometry::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock, const Parameter_t& param);
};

class Imu_Data_t
{
public:
  Eigen::Quaterniond q;
  Eigen::Vector3d w;
  Eigen::Vector3d a;

  sensor_msgs::msg::Imu msg;
  rclcpp::Time rcv_stamp{0, 0, RCL_ROS_TIME};

  Imu_Data_t();
  void feed(const sensor_msgs::msg::Imu::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock);
};

class State_Data_t
{
public:
  px4_msgs::msg::VehicleStatus current_state;
  px4_msgs::msg::VehicleStatus state_before_offboard;

  State_Data_t();
  void feed(const px4_msgs::msg::VehicleStatus::SharedPtr pMsg);
};

class Command_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  Eigen::Vector3d a;
  Eigen::Vector3d j;
  double yaw{0.0};
  double yaw_rate{0.0};

  quadrotor_msgs::msg::PositionCommand msg;
  rclcpp::Time rcv_stamp{0, 0, RCL_ROS_TIME};

  Command_Data_t();
  void feed(const quadrotor_msgs::msg::PositionCommand::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock);
};

class Battery_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double volt{0.0};
  double percentage{0.0};

  sensor_msgs::msg::BatteryState msg;
  rclcpp::Time rcv_stamp{0, 0, RCL_ROS_TIME};

  Battery_Data_t();
  void feed(const sensor_msgs::msg::BatteryState::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock);
};

class Takeoff_Land_Data_t
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool triggered{false};
  uint8_t takeoff_land_cmd{0};

  quadrotor_msgs::msg::TakeoffLand msg;
  rclcpp::Time rcv_stamp{0, 0, RCL_ROS_TIME};

  Takeoff_Land_Data_t();
  void feed(const quadrotor_msgs::msg::TakeoffLand::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock);
};

#endif