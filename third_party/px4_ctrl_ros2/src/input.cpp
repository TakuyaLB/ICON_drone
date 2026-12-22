#include "px4_ctrl_ros2/input.h"
#include "px4_ctrl_ros2/PX4CtrlParam.h"

RC_Data_t::RC_Data_t()
{
  rcv_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);

  last_mode = -1.0;
  last_gear = -1.0;

  is_hover_mode = true;
  enter_hover_mode = false;
  is_command_mode = true;
  enter_command_mode = false;
  toggle_reboot = false;
  for (int i = 0; i < 4; ++i) {
    ch[i] = 0.0;
  }
}

void RC_Data_t::feed(const px4_msgs::msg::ManualControlSetpoint::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock)
{
  msg = *pMsg;
  rcv_stamp = clock->now();

  // Map the named fields directly to the channel array
  double raw_ch[4] = {msg.roll, msg.pitch, msg.throttle, msg.yaw};

  for (int i = 0; i < 4; i++) {
    ch[i] = static_cast<double>(raw_ch[i]);
    if (ch[i] > DEAD_ZONE)
      ch[i] = (ch[i] - DEAD_ZONE) / (1 - DEAD_ZONE);
    else if (ch[i] < -DEAD_ZONE)
      ch[i] = (ch[i] + DEAD_ZONE) / (1 - DEAD_ZONE);
    else
      ch[i] = 0.0;
  }

  // Map aux fields directly to the mode, gear, and reboot commands
  mode = static_cast<double>(msg.aux1);
  gear = static_cast<double>(msg.aux2);
  reboot_cmd = static_cast<double>(msg.aux3);

  check_validity();

  if (!have_init_last_mode) {
    have_init_last_mode = true;
    last_mode = mode;
  }
  if (!have_init_last_gear) {
    have_init_last_gear = true;
    last_gear = gear;
  }
  if (!have_init_last_reboot_cmd) {
    have_init_last_reboot_cmd = true;
    last_reboot_cmd = reboot_cmd;
  }

  if (last_mode < API_MODE_THRESHOLD_VALUE && mode > API_MODE_THRESHOLD_VALUE)
    enter_hover_mode = true;
  else
    enter_hover_mode = false;

  if (mode > API_MODE_THRESHOLD_VALUE)
    is_hover_mode = true;
  else
    is_hover_mode = false;

  if (is_hover_mode) {
    if (last_gear < GEAR_SHIFT_VALUE && gear > GEAR_SHIFT_VALUE)
      enter_command_mode = true;
    else if (gear < GEAR_SHIFT_VALUE)
      enter_command_mode = false;

    if (gear > GEAR_SHIFT_VALUE)
      is_command_mode = true;
    else
      is_command_mode = false;
  }

  if (!is_hover_mode && !is_command_mode) {
    if (last_reboot_cmd < REBOOT_THRESHOLD_VALUE && reboot_cmd > REBOOT_THRESHOLD_VALUE)
      toggle_reboot = true;
    else
      toggle_reboot = false;
  } else
    toggle_reboot = false;

  last_mode = mode;
  last_gear = gear;
  last_reboot_cmd = reboot_cmd;
}

void RC_Data_t::check_validity()
{
  if (mode >= -1.1 && mode <= 1.1 && gear >= -1.1 && gear <= 1.1 && reboot_cmd >= -1.1 && reboot_cmd <= 1.1) {
    // pass
  } else {
    RCLCPP_ERROR(rclcpp::get_logger("px4ctrl"), "RC data validity check fail. mode=%f, gear=%f, reboot_cmd=%f", mode, gear, reboot_cmd);
  }
}

bool RC_Data_t::check_centered()
{
  bool centered = std::abs(ch[0]) < 1e-5 && std::abs(ch[1]) < 1e-5 && std::abs(ch[2]) < 1e-5 && std::abs(ch[3]) < 1e-5;
  return centered;
}

Odom_Data_t::Odom_Data_t()
{
  rcv_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
  q.setIdentity();
  recv_new_msg = false;
}

void Odom_Data_t::feed(const nav_msgs::msg::Odometry::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock, const Parameter_t& param)
{
  rclcpp::Time now = clock->now();

  msg = *pMsg;
  rcv_stamp = now;
  recv_new_msg = true;

  p = Eigen::Vector3d(pMsg->pose.pose.position.x, pMsg->pose.pose.position.y, pMsg->pose.pose.position.z);

  // Extract orientation first
  q = Eigen::Quaterniond(pMsg->pose.pose.orientation.w, pMsg->pose.pose.orientation.x, pMsg->pose.pose.orientation.y, pMsg->pose.pose.orientation.z);

  // Rotate the body-frame twist velocity into the world frame
  Eigen::Vector3d v_body(pMsg->twist.twist.linear.x, pMsg->twist.twist.linear.y, pMsg->twist.twist.linear.z);
  if (param.is_gazebo_simulation) {
    v = q * v_body;
  } else {
    v = v_body;
  }

  w = Eigen::Vector3d(pMsg->twist.twist.angular.x, pMsg->twist.twist.angular.y, pMsg->twist.twist.angular.z);

  static int one_min_count = 9999;
  static rclcpp::Time last_clear_count_time(0, 0, clock->get_clock_type());
  if ((now - last_clear_count_time).seconds() > 1.0) {
    if (one_min_count < 100) {
      RCLCPP_WARN(rclcpp::get_logger("px4ctrl"), "ODOM frequency seems lower than 100Hz, which is too low!");
    }
    one_min_count = 0;
    last_clear_count_time = now;
  }
  one_min_count++;
}

Imu_Data_t::Imu_Data_t()
{
  rcv_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void Imu_Data_t::feed(const sensor_msgs::msg::Imu::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock)
{
  rclcpp::Time now = clock->now();

  msg = *pMsg;
  rcv_stamp = now;

  w(0) = msg.angular_velocity.x;
  w(1) = msg.angular_velocity.y;
  w(2) = msg.angular_velocity.z;

  a(0) = msg.linear_acceleration.x;
  a(1) = msg.linear_acceleration.y;
  a(2) = msg.linear_acceleration.z;

  q.x() = msg.orientation.x;
  q.y() = msg.orientation.y;
  q.z() = msg.orientation.z;
  q.w() = msg.orientation.w;

  static int one_min_count = 9999;
  static rclcpp::Time last_clear_count_time(0, 0, clock->get_clock_type());
  if ((now - last_clear_count_time).seconds() > 1.0) {
    if (one_min_count < 100) {
      RCLCPP_WARN(rclcpp::get_logger("px4ctrl"), "IMU frequency seems lower than 100Hz, which is too low!");
    }
    one_min_count = 0;
    last_clear_count_time = now;
  }
  one_min_count++;
}

State_Data_t::State_Data_t()
{
}

void State_Data_t::feed(const px4_msgs::msg::VehicleStatus::SharedPtr pMsg)
{
  current_state = *pMsg;
}

Command_Data_t::Command_Data_t()
{
  rcv_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void Command_Data_t::feed(const quadrotor_msgs::msg::PositionCommand::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock)
{
  msg = *pMsg;
  rcv_stamp = clock->now();

  p(0) = msg.position.x;
  p(1) = msg.position.y;
  p(2) = msg.position.z;

  v(0) = msg.velocity.x;
  v(1) = msg.velocity.y;
  v(2) = msg.velocity.z;

  a(0) = msg.acceleration.x;
  a(1) = msg.acceleration.y;
  a(2) = msg.acceleration.z;

  j.setZero();

  yaw = msg.yaw;
  yaw_rate = msg.yaw_dot;
}

Battery_Data_t::Battery_Data_t()
{
  rcv_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void Battery_Data_t::feed(const sensor_msgs::msg::BatteryState::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock)
{
  msg = *pMsg;
  rcv_stamp = clock->now();

  double voltage = 0;
  for (size_t i = 0; i < pMsg->cell_voltage.size(); ++i) {
    voltage += pMsg->cell_voltage[i];
  }
  volt = 0.8 * volt + 0.2 * voltage;
  percentage = pMsg->percentage;

  static rclcpp::Time last_print_t(0, 0, clock->get_clock_type());
  if (percentage > 0.05) {
    if ((rcv_stamp - last_print_t).seconds() > 10) {
      RCLCPP_INFO(rclcpp::get_logger("px4ctrl"), "[px4ctrl] Voltage=%.3f, percentage=%.3f", volt, percentage);
      last_print_t = rcv_stamp;
    }
  } else {
    if ((rcv_stamp - last_print_t).seconds() > 1) {
      last_print_t = rcv_stamp;
    }
  }
}

Takeoff_Land_Data_t::Takeoff_Land_Data_t()
{
  rcv_stamp = rclcpp::Time(0, 0, RCL_ROS_TIME);
}

void Takeoff_Land_Data_t::feed(const quadrotor_msgs::msg::TakeoffLand::SharedPtr& pMsg, rclcpp::Clock::SharedPtr clock)
{
  msg = *pMsg;
  rcv_stamp = clock->now();

  triggered = true;
  takeoff_land_cmd = pMsg->takeoff_land_cmd;
}