#ifndef __PX4CTRLFSM_H
#define __PX4CTRLFSM_H

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <px4_msgs/msg/offboard_control_mode.hpp>
#include <px4_msgs/msg/vehicle_attitude_setpoint.hpp>
#include <px4_msgs/msg/vehicle_command.hpp>
#include <rclcpp/rclcpp.hpp>

#include "controller.h"
#include "input.h"

struct AutoTakeoffLand_t {
  bool landed{true};
  rclcpp::Time toggle_takeoff_land_time{0, 0, RCL_ROS_TIME};
  std::pair<bool, rclcpp::Time> delay_trigger{std::pair<bool, rclcpp::Time>(false, rclcpp::Time(0, 0, RCL_ROS_TIME))};
  Eigen::Vector4d start_pose;

  static constexpr double MOTORS_SPEEDUP_TIME = 3.0;
  static constexpr double DELAY_TRIGGER_TIME = 2.0;
};

class PX4CtrlFSM
{
public:
  rclcpp::Node::SharedPtr node_;
  Parameter_t& param;

  RC_Data_t rc_data;
  State_Data_t state_data;
  Odom_Data_t odom_data;
  Imu_Data_t imu_data;
  Command_Data_t cmd_data;
  Battery_Data_t bat_data;
  Takeoff_Land_Data_t takeoff_land_data;

  LinearControl& controller;

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr traj_start_trigger_pub;
  rclcpp::Publisher<px4_msgs::msg::OffboardControlMode>::SharedPtr offboard_control_mode_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleAttitudeSetpoint>::SharedPtr attitude_setpoint_pub;
  rclcpp::Publisher<px4_msgs::msg::VehicleCommand>::SharedPtr vehicle_command_pub;
  rclcpp::Publisher<quadrotor_msgs::msg::Px4ctrlDebug>::SharedPtr debug_pub;

  quadrotor_msgs::msg::Px4ctrlDebug debug_msg;

  Eigen::Vector4d hover_pose;
  rclcpp::Time last_set_hover_pose_time{0, 0, RCL_ROS_TIME};

  enum State_t {
    MANUAL_CTRL = 1,
    AUTO_HOVER,
    CMD_CTRL,
    AUTO_TAKEOFF,
    AUTO_LAND
  };

  PX4CtrlFSM(rclcpp::Node::SharedPtr node, Parameter_t&, LinearControl&);
  void process();
  bool rc_is_received(const rclcpp::Time& now_time);
  bool cmd_is_received(const rclcpp::Time& now_time);
  bool odom_is_received(const rclcpp::Time& now_time);
  bool imu_is_received(const rclcpp::Time& now_time);
  bool bat_is_received(const rclcpp::Time& now_time);
  bool recv_new_odom();
  State_t get_state() { return state; }
  bool get_landed() { return takeoff_land.landed; }

private:
  State_t state;
  AutoTakeoffLand_t takeoff_land;

  Desired_State_t get_hover_des();
  Desired_State_t get_cmd_des();

  void motors_idling(const Imu_Data_t& imu, Controller_Output_t& u);
  void land_detector(const State_t state, const Desired_State_t& des, const Odom_Data_t& odom);
  void set_start_pose_for_takeoff_land(const Odom_Data_t& odom);
  Desired_State_t get_rotor_speed_up_des(const rclcpp::Time now);
  Desired_State_t get_takeoff_land_des(const double speed);

  void set_hov_with_odom();
  void set_hov_with_rc();

  void send_vehicle_command(uint16_t command, float param1 = 0.0f, float param2 = 0.0f);
  bool toggle_offboard_mode(bool on_off);
  bool toggle_arm_disarm(bool arm);
  void reboot_FCU();

  void publish_offboard_control_mode();
  void publish_bodyrate_ctrl(const Controller_Output_t& u, const rclcpp::Time& stamp);
  void publish_attitude_ctrl(const Controller_Output_t& u, const rclcpp::Time& stamp);
  void publish_trigger(const nav_msgs::msg::Odometry& odom_msg);
};

#endif