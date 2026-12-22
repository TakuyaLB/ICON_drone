#include "px4_ctrl_ros2/PX4CtrlFSM.h"

using namespace std;

PX4CtrlFSM::PX4CtrlFSM(rclcpp::Node::SharedPtr node, Parameter_t& param_, LinearControl& controller_)
: node_(node), param(param_), controller(controller_)
{
  state = MANUAL_CTRL;
  hover_pose.setZero();

  offboard_control_mode_pub = node_->create_publisher<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode", 10);
  attitude_setpoint_pub = node_->create_publisher<px4_msgs::msg::VehicleAttitudeSetpoint>("/fmu/in/vehicle_attitude_setpoint", 10);
  vehicle_command_pub = node_->create_publisher<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command", 10);
  traj_start_trigger_pub = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/traj_start_trigger", 10);
  debug_pub = node_->create_publisher<quadrotor_msgs::msg::Px4ctrlDebug>("/debugPx4ctrl", 10);
}

void PX4CtrlFSM::process()
{
  rclcpp::Time now_time = node_->get_clock()->now();
  Controller_Output_t u;
  Desired_State_t des(odom_data);
  bool rotor_low_speed_during_land = false;

  publish_offboard_control_mode();

  const State_t state_before_update = state;
  switch (state) {
  case MANUAL_CTRL: {
    if (rc_data.enter_hover_mode) {
      if (!odom_is_received(now_time)) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_HOVER(L2). No odom!");
        break;
      }
      if (cmd_is_received(now_time)) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_HOVER(L2). Stop sending commands now!");
        break;
      }
      if (odom_data.v.norm() > 3.0) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_HOVER(L2). Odom_Vel=%fm/s!", odom_data.v.norm());
        break;
      }

      state = AUTO_HOVER;
      controller.resetThrustMapping();
      set_hov_with_odom();
      toggle_offboard_mode(true);

      RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] MANUAL_CTRL(L1) --> AUTO_HOVER(L2)\033[32m");
    } else if (param.takeoff_land.enable && takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::msg::TakeoffLand::TAKEOFF) {
      if (!odom_is_received(now_time)) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_TAKEOFF. No odom!");
        break;
      }
      if (cmd_is_received(now_time)) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_TAKEOFF. Stop sending commands now!");
        break;
      }
      if (odom_data.v.norm() > 0.1) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_TAKEOFF. Odom_Vel=%fm/s!", odom_data.v.norm());
        break;
      }
      if (!get_landed()) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_TAKEOFF. Land detector says drone is not landed!");
        break;
      }
      if (rc_is_received(now_time)) {
        if (!rc_data.is_hover_mode || !rc_data.is_command_mode || !rc_data.check_centered()) {
          RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_TAKEOFF. Keep RC switches at auto hover and command mode with sticks centered.");
          break;
        }
      }

      state = AUTO_TAKEOFF;
      controller.resetThrustMapping();
      set_start_pose_for_takeoff_land(odom_data);
      toggle_offboard_mode(true);

      if (param.takeoff_land.enable_auto_arm) {
        toggle_arm_disarm(true);
      }
      takeoff_land.toggle_takeoff_land_time = now_time;

      RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] MANUAL_CTRL(L1) --> AUTO_TAKEOFF\033[32m");
    }

    if (rc_data.toggle_reboot) {
      if (state_data.current_state.arming_state == px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
        RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject reboot! Disarm the drone first!");
        break;
      }
      reboot_FCU();
    }

    break;
  }

  case AUTO_HOVER: {
    if (!rc_data.is_hover_mode || !odom_is_received(now_time)) {
      state = MANUAL_CTRL;
      toggle_offboard_mode(false);
      RCLCPP_WARN(node_->get_logger(), "[px4ctrl] AUTO_HOVER(L2) --> MANUAL_CTRL(L1)");
    } else if (rc_data.is_command_mode && cmd_is_received(now_time)) {
      if (state_data.current_state.nav_state == px4_msgs::msg::VehicleStatus::NAVIGATION_STATE_OFFBOARD) {
        state = CMD_CTRL;
        des = get_cmd_des();
        RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] AUTO_HOVER(L2) --> CMD_CTRL(L3)\033[32m");
      }
    } else if (takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::msg::TakeoffLand::LAND) {
      state = AUTO_LAND;
      set_start_pose_for_takeoff_land(odom_data);
      RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] AUTO_HOVER(L2) --> AUTO_LAND\033[32m");
    } else {
      set_hov_with_rc();
      des = get_hover_des();
      if ((rc_data.enter_command_mode) ||
          (takeoff_land.delay_trigger.first && now_time > takeoff_land.delay_trigger.second)) {
        takeoff_land.delay_trigger.first = false;
        publish_trigger(odom_data.msg);
        RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] TRIGGER sent, allow user command.\033[32m");
      }
    }

    break;
  }

  case CMD_CTRL: {
    if (!rc_data.is_hover_mode || !odom_is_received(now_time)) {
      state = MANUAL_CTRL;
      toggle_offboard_mode(false);
      RCLCPP_WARN(node_->get_logger(), "[px4ctrl] From CMD_CTRL(L3) to MANUAL_CTRL(L1)!");
    } else if (!rc_data.is_command_mode || !cmd_is_received(now_time)) {
      state = AUTO_HOVER;
      set_hov_with_odom();
      des = get_hover_des();
      RCLCPP_INFO(node_->get_logger(), "[px4ctrl] From CMD_CTRL(L3) to AUTO_HOVER(L2)!");
    } else {
      des = get_cmd_des();
    }

    if (takeoff_land_data.triggered && takeoff_land_data.takeoff_land_cmd == quadrotor_msgs::msg::TakeoffLand::LAND) {
      RCLCPP_ERROR(node_->get_logger(), "[px4ctrl] Reject AUTO_LAND, trigger in AUTO_HOVER.");
    }

    break;
  }

  case AUTO_TAKEOFF: {
    if ((now_time - takeoff_land.toggle_takeoff_land_time).seconds() < AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME) {
      des = get_rotor_speed_up_des(now_time);
    } else if (odom_data.p(2) >= (takeoff_land.start_pose(2) + param.takeoff_land.height)) {
      state = AUTO_HOVER;
      set_hov_with_odom();
      RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] AUTO_TAKEOFF --> AUTO_HOVER(L2)\033[32m");

      takeoff_land.delay_trigger.first = true;
      takeoff_land.delay_trigger.second = now_time + rclcpp::Duration::from_seconds(AutoTakeoffLand_t::DELAY_TRIGGER_TIME);
    } else {
      des = get_takeoff_land_des(param.takeoff_land.speed);
    }

    break;
  }

  case AUTO_LAND: {
    if (!rc_data.is_hover_mode || !odom_is_received(now_time)) {
      state = MANUAL_CTRL;
      toggle_offboard_mode(false);
      RCLCPP_WARN(node_->get_logger(), "[px4ctrl] From AUTO_LAND to MANUAL_CTRL(L1)!");
    } else if (!rc_data.is_command_mode) {
      state = AUTO_HOVER;
      set_hov_with_odom();
      des = get_hover_des();
      RCLCPP_INFO(node_->get_logger(), "[px4ctrl] From AUTO_LAND to AUTO_HOVER(L2)!");
    } else if (!get_landed()) {
      des = get_takeoff_land_des(-param.takeoff_land.speed);
    } else {
      rotor_low_speed_during_land = true;
      if (toggle_arm_disarm(false)) {
        state = MANUAL_CTRL;
        toggle_offboard_mode(false);
        RCLCPP_INFO(node_->get_logger(), "\033[32m[px4ctrl] AUTO_LAND --> MANUAL_CTRL(L1)\033[32m");
      }
    }

    break;
  }

  default:
    break;
  }

  if (state != state_before_update || state == MANUAL_CTRL) {
    controller.resetIndi();
  }

  if (state == AUTO_HOVER || state == CMD_CTRL) {
    controller.estimateThrustModel(imu_data.a, param, node_->get_clock());
  }

  if (rotor_low_speed_during_land) {
    motors_idling(imu_data, u);
  } else {
    debug_msg = controller.calculateControl(des, odom_data, imu_data, u, node_->get_clock());
    debug_msg.header.stamp = now_time;
    debug_pub->publish(debug_msg);
  }

  if (param.use_bodyrate_ctrl) {
    publish_bodyrate_ctrl(u, now_time);
  } else {
    publish_attitude_ctrl(u, now_time);
  }

  land_detector(state, des, odom_data);

  rc_data.enter_hover_mode = false;
  rc_data.enter_command_mode = false;
  rc_data.toggle_reboot = false;
  takeoff_land_data.triggered = false;
}

void PX4CtrlFSM::send_vehicle_command(uint16_t command, float param1, float param2)
{
  px4_msgs::msg::VehicleCommand msg{};
  msg.timestamp = node_->get_clock()->now().nanoseconds() / 1000;
  msg.command = command;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  vehicle_command_pub->publish(msg);
}

void PX4CtrlFSM::motors_idling(const Imu_Data_t& imu, Controller_Output_t& u)
{
  u.q = imu.q;
  u.bodyrates = Eigen::Vector3d::Zero();
  u.thrust = 0.04;
}

void PX4CtrlFSM::land_detector(const State_t state, const Desired_State_t& des, const Odom_Data_t& odom)
{
  static State_t last_state = State_t::MANUAL_CTRL;
  if (last_state == State_t::MANUAL_CTRL && (state == State_t::AUTO_HOVER || state == State_t::AUTO_TAKEOFF)) {
    takeoff_land.landed = false;
  }
  last_state = state;

  if (state == State_t::MANUAL_CTRL && state_data.current_state.arming_state != px4_msgs::msg::VehicleStatus::ARMING_STATE_ARMED) {
    takeoff_land.landed = true;
    return;
  }

  constexpr double POSITION_DEVIATION_C = -0.5;
  constexpr double VELOCITY_THR_C = 0.1;
  constexpr double TIME_KEEP_C = 3.0;

  static rclcpp::Time time_C12_reached(0, 0, node_->get_clock()->get_clock_type());
  static bool is_last_C12_satisfy;
  if (takeoff_land.landed) {
    time_C12_reached = node_->get_clock()->now();
    is_last_C12_satisfy = false;
  } else {
    bool C12_satisfy = (des.p(2) - odom.p(2)) < POSITION_DEVIATION_C && odom.v.norm() < VELOCITY_THR_C;
    if (C12_satisfy && !is_last_C12_satisfy) {
      time_C12_reached = node_->get_clock()->now();
    } else if (C12_satisfy && is_last_C12_satisfy) {
      if ((node_->get_clock()->now() - time_C12_reached).seconds() > TIME_KEEP_C) {
        takeoff_land.landed = true;
      }
    }

    is_last_C12_satisfy = C12_satisfy;
  }
}

Desired_State_t PX4CtrlFSM::get_hover_des()
{
  Desired_State_t des;
  des.p = hover_pose.head<3>();
  des.v = Eigen::Vector3d::Zero();
  des.a = Eigen::Vector3d::Zero();
  des.j = Eigen::Vector3d::Zero();
  des.yaw = hover_pose(3);
  des.yaw_rate = 0.0;
  return des;
}

Desired_State_t PX4CtrlFSM::get_cmd_des()
{
  Desired_State_t des;
  des.p = cmd_data.p;
  des.v = cmd_data.v;
  des.a = cmd_data.a;
  des.j = cmd_data.j;
  des.yaw = cmd_data.yaw;
  des.yaw_rate = cmd_data.yaw_rate;
  return des;
}

Desired_State_t PX4CtrlFSM::get_rotor_speed_up_des(const rclcpp::Time now)
{
  double delta_t = (now - takeoff_land.toggle_takeoff_land_time).seconds();
  double des_a_z = exp((delta_t - AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME) * 6.0) * 7.0 - 7.0;
  if (des_a_z > 0.1) {
    RCLCPP_ERROR(node_->get_logger(), "des_a_z > 0.1!, des_a_z=%f", des_a_z);
    des_a_z = 0.0;
  }

  Desired_State_t des;
  des.p = takeoff_land.start_pose.head<3>();
  des.v = Eigen::Vector3d::Zero();
  des.a = Eigen::Vector3d(0, 0, des_a_z);
  des.j = Eigen::Vector3d::Zero();
  des.yaw = takeoff_land.start_pose(3);
  des.yaw_rate = 0.0;
  return des;
}

Desired_State_t PX4CtrlFSM::get_takeoff_land_des(const double speed)
{
  rclcpp::Time now = node_->get_clock()->now();
  double delta_t = (now - takeoff_land.toggle_takeoff_land_time).seconds() - (speed > 0 ? AutoTakeoffLand_t::MOTORS_SPEEDUP_TIME : 0);

  Desired_State_t des;
  des.p = takeoff_land.start_pose.head<3>() + Eigen::Vector3d(0, 0, speed * delta_t);
  des.v = Eigen::Vector3d(0, 0, speed);
  des.a = Eigen::Vector3d::Zero();
  des.j = Eigen::Vector3d::Zero();
  des.yaw = takeoff_land.start_pose(3);
  des.yaw_rate = 0.0;
  return des;
}

void PX4CtrlFSM::set_hov_with_odom()
{
  hover_pose.head<3>() = odom_data.p;
  hover_pose(3) = controller.fromQuaternion2yaw(odom_data.q);
  last_set_hover_pose_time = node_->get_clock()->now();
}

void PX4CtrlFSM::set_hov_with_rc()
{
  rclcpp::Time now = node_->get_clock()->now();
  double delta_t = (now - last_set_hover_pose_time).seconds();
  last_set_hover_pose_time = now;

  hover_pose(0) += rc_data.ch[1] * param.max_manual_vel * delta_t * (param.rc_reverse.pitch ? 1 : -1);
  hover_pose(1) += rc_data.ch[0] * param.max_manual_vel * delta_t * (param.rc_reverse.roll ? 1 : -1);
  hover_pose(2) += rc_data.ch[2] * param.max_manual_vel * delta_t * (param.rc_reverse.throttle ? 1 : -1);
  hover_pose(3) += rc_data.ch[3] * param.max_manual_vel * delta_t * (param.rc_reverse.yaw ? 1 : -1);

  if (hover_pose(2) < -0.3)
    hover_pose(2) = -0.3;
}

void PX4CtrlFSM::set_start_pose_for_takeoff_land(const Odom_Data_t&)
{
  takeoff_land.start_pose.head<3>() = odom_data.p;
  takeoff_land.start_pose(3) = controller.fromQuaternion2yaw(odom_data.q);
  takeoff_land.toggle_takeoff_land_time = node_->get_clock()->now();
}

bool PX4CtrlFSM::rc_is_received(const rclcpp::Time& now_time) { return (now_time - rc_data.rcv_stamp).seconds() < param.msg_timeout.rc; }
bool PX4CtrlFSM::cmd_is_received(const rclcpp::Time& now_time) { return (now_time - cmd_data.rcv_stamp).seconds() < param.msg_timeout.cmd; }
bool PX4CtrlFSM::odom_is_received(const rclcpp::Time& now_time) { return (now_time - odom_data.rcv_stamp).seconds() < param.msg_timeout.odom; }
bool PX4CtrlFSM::imu_is_received(const rclcpp::Time& now_time) { return (now_time - imu_data.rcv_stamp).seconds() < param.msg_timeout.imu; }
bool PX4CtrlFSM::bat_is_received(const rclcpp::Time& now_time) { return (now_time - bat_data.rcv_stamp).seconds() < param.msg_timeout.bat; }

bool PX4CtrlFSM::recv_new_odom()
{
  if (odom_data.recv_new_msg) {
    odom_data.recv_new_msg = false;
    return true;
  }
  return false;
}

void PX4CtrlFSM::publish_offboard_control_mode()
{
  px4_msgs::msg::OffboardControlMode msg{};
  msg.timestamp = node_->get_clock()->now().nanoseconds() / 1000;
  msg.position = false;
  msg.velocity = false;
  msg.acceleration = false;
  msg.attitude = true;
  msg.body_rate = param.use_bodyrate_ctrl;
  offboard_control_mode_pub->publish(msg);
}

void PX4CtrlFSM::publish_bodyrate_ctrl(const Controller_Output_t& u, const rclcpp::Time& stamp)
{
  px4_msgs::msg::VehicleAttitudeSetpoint msg{};
  msg.timestamp = stamp.nanoseconds() / 1000;
  msg.thrust_body[2] = -static_cast<float>(u.thrust);
  attitude_setpoint_pub->publish(msg);
}

void PX4CtrlFSM::publish_attitude_ctrl(const Controller_Output_t& u, const rclcpp::Time& stamp)
{
  px4_msgs::msg::VehicleAttitudeSetpoint msg{};
  msg.timestamp = stamp.nanoseconds() / 1000;
  msg.q_d[0] = static_cast<float>(u.q.w());
  msg.q_d[1] = static_cast<float>(u.q.x());
  msg.q_d[2] = static_cast<float>(u.q.y());
  msg.q_d[3] = static_cast<float>(u.q.z());
  msg.thrust_body[0] = 0.0f;
  msg.thrust_body[1] = 0.0f;
  msg.thrust_body[2] = -static_cast<float>(u.thrust);
  attitude_setpoint_pub->publish(msg);
}

void PX4CtrlFSM::publish_trigger(const nav_msgs::msg::Odometry& odom_msg)
{
  geometry_msgs::msg::PoseStamped msg;
  msg.header.frame_id = "world";
  msg.header.stamp = node_->get_clock()->now();
  msg.pose = odom_msg.pose.pose;
  traj_start_trigger_pub->publish(msg);
}

bool PX4CtrlFSM::toggle_offboard_mode(bool on_off)
{
  if (on_off) {
    send_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1.0f, 6.0f);
  }
  return true;
}

bool PX4CtrlFSM::toggle_arm_disarm(bool arm)
{
  send_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, arm ? 1.0f : 0.0f);
  return true;
}

void PX4CtrlFSM::reboot_FCU()
{
  send_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1.0f, 0.0f);
  RCLCPP_INFO(node_->get_logger(), "Reboot FCU");
}