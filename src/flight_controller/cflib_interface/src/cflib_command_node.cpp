#include "cflib_interface/cflib_command_node.h"

using namespace std::chrono_literals;
using std::placeholders::_1;

CflibCommandNode::CflibCommandNode()
: Node("cflib_command_node", rclcpp::NodeOptions().allow_undeclared_parameters(true))
{
  cf_name_ = declare_parameter("cf_name", std::string("crazyflie_real"));
  use_high_level_control_ = declare_parameter("use_high_level_control", false);
  g_ = declare_parameter("g", 9.81);
  max_thrust_ = declare_parameter("max_thrust", 0.436);
  cmd_frequency_hz_ = declare_parameter("cmd_frequency", 100);

  const double bare_mass = declare_parameter("bare_mass", -1.0);
  if (bare_mass >= 0.0) {
    double mass = bare_mass;
    if (declare_parameter("flow_deck", false))
      mass += declare_parameter("flow_deck_mass", 0.0);
    if (declare_parameter("multiranger_deck", false))
      mass += declare_parameter("multiranger_deck_mass", 0.0);
    agent_mass_ = mass;
  } else {
    agent_mass_ = declare_parameter("agent_mass", 0.0329);
  }

  // Zero-thrust setpoints sent on entering READY to release the firmware thrust-lock.
  const double thrust_unlock_s = declare_parameter("thrust_unlock_s", 0.5);
  thrust_unlock_ticks_ = static_cast<int>(thrust_unlock_s * cmd_frequency_hz_);

  // Single takeoff gate for BOTH control modes: hold on the ground streaming nothing (motors off) until the operator calls icon_takeoff. Once the go is given, the drone flies straight off our own control command (FullState or cmd_vel_legacy).
  startup_state_ = StartupState::WAITING_FOR_GO;
  RCLCPP_INFO(get_logger(),
              "Holding on ground (motors off). The drone will NOT take off until you give the go:\n"
              "  ros2 service call /%s/icon_takeoff std_srvs/srv/Trigger\n"
              "That arms the firmware and starts streaming the %s control command. ",
              cf_name_.c_str(),
              use_high_level_control_ ? "high-level (FullState/Mellinger)"
                                      : "controller_manager (cmd_vel_legacy)");

  // --- Publishers ---
  full_state_pub_ = create_publisher<crazyflie_interfaces::msg::FullState>(
    "/" + cf_name_ + "/cmd_full_state", rclcpp::QoS(10));
  cmd_vel_legacy_pub_ = create_publisher<geometry_msgs::msg::Twist>(
    "/" + cf_name_ + "/cmd_vel_legacy", rclcpp::QoS(10));

  // --- Service clients ---
  arm_client_ = create_client<crazyflie_interfaces::srv::Arm>(
    "/" + cf_name_ + "/arm");

  // --- Service servers ---
  // Explicit takeoff gate for both control modes (see WAITING_FOR_GO).
  start_srv_ = create_service<std_srvs::srv::Trigger>(
    "/" + cf_name_ + "/icon_takeoff",
    std::bind(&CflibCommandNode::startCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  // --- Subscriptions ---
  if (use_high_level_control_) {
    // high-level mode: traj_server position commands (x,y,z,yaw) → FullState → Mellinger
    high_level_sub_ = create_subscription<quadrotor_msgs::msg::PositionCommand>(
      "/position_cmd", rclcpp::QoS(10),
      std::bind(&CflibCommandNode::highLevelCmdCallback, this, _1));
    RCLCPP_INFO(get_logger(), "high-level mode: subscribing /position_cmd → cmd_full_state (Mellinger)");
  } else {
    // controller_manager mode: low-level thrust + body rates from controller_manager
    controller_manager_sub_ = create_subscription<quadrotor_msgs::msg::ThrustAndOmega>(
      "/ctrl_cmd/thrust_omega", rclcpp::QoS(10),
      std::bind(&CflibCommandNode::controllerManagerCmdCallback, this, _1));
    RCLCPP_INFO(get_logger(), "controller_manager mode: subscribing /ctrl_cmd/thrust_omega → cmd_vel_legacy (firmware PID inner loop)");
    RCLCPP_WARN(get_logger(),
                "controller_manager mode on real Crazyflie is experimental. Consider use_high_level_control:=true for better tracking.");
  }

  auto period = std::chrono::milliseconds(1000 / cmd_frequency_hz_);
  cmd_timer_ = create_wall_timer(period, std::bind(&CflibCommandNode::timerCallback, this));

  RCLCPP_INFO(get_logger(), "cflib_command_node started (cf_name=%s, mass=%.4f kg, max_thrust=%.3f N)",
              cf_name_.c_str(), agent_mass_, max_thrust_);
}

// ─── Subscriptions ──────────────────────────────────────────────────────────

void CflibCommandNode::highLevelCmdCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
{
  crazyflie_interfaces::msg::FullState fs;
  fs.header.stamp = get_clock()->now();

  fs.pose.position.x = msg->position.x;
  fs.pose.position.y = msg->position.y;
  fs.pose.position.z = msg->position.z;

  // Flat quaternion: roll=0, pitch=0, yaw=msg->yaw
  const double half_yaw = msg->yaw / 2.0;
  fs.pose.orientation.w = std::cos(half_yaw);
  fs.pose.orientation.x = 0.0;
  fs.pose.orientation.y = 0.0;
  fs.pose.orientation.z = std::sin(half_yaw);

  fs.twist.linear.x = msg->velocity.x;
  fs.twist.linear.y = msg->velocity.y;
  fs.twist.linear.z = msg->velocity.z;
  fs.twist.angular.x = 0.0;
  fs.twist.angular.y = 0.0;
  fs.twist.angular.z = msg->yaw_dot;

  fs.acc.x = msg->acceleration.x;
  fs.acc.y = msg->acceleration.y;
  fs.acc.z = msg->acceleration.z;

  last_full_state_ = fs;
  has_high_level_cmd_ = true;
}

void CflibCommandNode::controllerManagerCmdCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg)
{
  cm_thrust_ = msg->thrust;
  cm_omega_x_ = msg->omega_x;
  cm_omega_y_ = msg->omega_y;
  cm_omega_z_ = msg->omega_z;
  has_cm_cmd_ = true;
}

// ─── Takeoff gate ────────────────────────────────────────────────────────────

void CflibCommandNode::startCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  if (startup_state_ != StartupState::WAITING_FOR_GO) {
    res->success = false;
    res->message = "Ignored — already taken off.";
    RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
    return;
  }

  // Arm the firmware (best-effort; fire-and-forget), then release the hold → READY begins streaming our control command and the drone flies straight off it. For controller_manager mode publishControllerManagerCommand sends a few zero-thrust idle setpoints first (thrust-lock release), which also covers arm latency.
  if (arm_client_->service_is_ready()) {
    auto arm_req = std::make_shared<crazyflie_interfaces::srv::Arm::Request>();
    arm_req->arm = true;
    arm_client_->async_send_request(arm_req);
  } else {
    RCLCPP_WARN(get_logger(),
                "Arm service not ready (is crazyflie_server up?) — streaming anyway.");
  }

  startup_state_ = StartupState::READY;
  res->success = true;
  res->message = "Go received — armed and streaming control command.";
  RCLCPP_WARN(get_logger(), "icon_takeoff: %s", res->message.c_str());
}

// ─── Timer callback (cmd_frequency_hz_) ─────────────────────────────────────

void CflibCommandNode::timerCallback()
{
  switch (startup_state_) {
  case StartupState::WAITING_FOR_GO:
    // Explicit takeoff gate: publish nothing (motors off) until icon_takeoff is called. The drone never lifts off on its own when the map becomes ready.
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                         "Holding on ground — call /%s/icon_takeoff (std_srvs/srv/Trigger) to take off.",
                         cf_name_.c_str());
    break;

  case StartupState::READY:
    if (use_high_level_control_)
      publishHighLevelCommand();
    else
      publishControllerManagerCommand();
    break;
  }
}

// ─── Command publishers ───────────────────────────────────────────────────────

void CflibCommandNode::publishHighLevelCommand()
{
  if (!has_high_level_cmd_)
    return;

  last_full_state_.header.stamp = get_clock()->now();
  full_state_pub_->publish(last_full_state_);

  RCLCPP_INFO_THROTTLE_THIS(log_throttle_ms_,
                            "high-level → CF (%.2f, %.2f, %.2f) yaw=%.2f",
                            last_full_state_.pose.position.x,
                            last_full_state_.pose.position.y,
                            last_full_state_.pose.position.z,
                            2.0 * std::atan2(last_full_state_.pose.orientation.z,
                                             last_full_state_.pose.orientation.w));
}

void CflibCommandNode::publishControllerManagerCommand()
{
  // Stay silent until the first real controller_manager command arrives so the Crazyflie's
  // high-level commander can maintain hover undisturbed after takeoff.
  if (!has_cm_cmd_)
    return;

  // Safety gate: reject commands that are physically implausible — almost always
  // caused by bad odometry feeding the controller_manager garbage state.
  constexpr double kMaxOmeg = 3.0;    // rad/s per axis
  constexpr double kMaxThrust = 20.0; // m/s² above gravity
  if (std::abs(cm_omega_x_) > kMaxOmeg ||
      std::abs(cm_omega_y_) > kMaxOmeg ||
      std::abs(cm_omega_z_) > kMaxOmeg ||
      std::abs(cm_thrust_) > kMaxThrust) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "controller_manager command out of safe range (ωx=%.1f ωy=%.1f ωz=%.1f T=%.1f) — "
                         "check odometry. Not forwarding.",
                         cm_omega_x_, cm_omega_y_, cm_omega_z_, cm_thrust_);
    return;
  }

  // Thrust-lock release: the firmware legacy commander boots locked and only unlocks
  // on a thrust==0 setpoint (crtp_commander_rpyt.c). Stream a few zero-thrust idle
  // setpoints first, then forward real commands.
  if (thrust_unlock_counter_ < thrust_unlock_ticks_) {
    ++thrust_unlock_counter_;
    geometry_msgs::msg::Twist idle; // all zeros: roll=pitch=yawrate=0, thrust=0
    cmd_vel_legacy_pub_->publish(idle);
    RCLCPP_INFO_THROTTLE_THIS(log_throttle_ms_,
                              "Releasing thrust-lock: streaming zero-thrust idle (%d/%d)",
                              thrust_unlock_counter_, thrust_unlock_ticks_);
    return;
  }

  // Body-rate mode: firmware flightmode.stabModeRoll/Pitch = RATE(0), so the legacy
  // setpoint's roll/pitch fields are body RATES (deg/s), NOT angles. We forward the
  // controller's angular rates directly — no integration, no wind-up.
  //
  //   this node:                            roll=+ωx (linear.y), pitch=+ωy (linear.x), yaw=-ωz (angular.z)
  //   crazyswarm2 _cmd_vel_legacy_changed:  roll=+linear.y, pitch=-linear.x, yawrate=+angular.z
  //   cflib commander.send_setpoint packs:  <fffH roll, -pitch, yawrate, thrust   (note the -pitch!)
  //   firmware crtp_commander_rpyt.c RATE:  attitudeRate.roll/pitch straight, yaw = -values->yaw
  //   NET to firmware: +ωx, +ωy (the two pitch negations cancel), +ωz (node + firmware yaw negations cancel).
  const double rad2deg = 180.0 / M_PI;
  const double roll_rate_deg = cm_omega_x_ * rad2deg;
  const double pitch_rate_deg = cm_omega_y_ * rad2deg;
  const double yaw_rate_deg = -cm_omega_z_ * rad2deg; // negate: firmware re-inverts (yaw=-values->yaw) → net +ωz
  const double thrust_pwm = normalizeThrustToPwm(cm_thrust_);

  // cmd_vel_legacy Twist mapping (crazyswarm2 _cmd_vel_legacy_changed):
  //   roll = +linear.y, pitch = -linear.x, yawrate = +angular.z, thrust = linear.z (clamped 0..60000)
  geometry_msgs::msg::Twist cmd;
  cmd.linear.y = roll_rate_deg;
  cmd.linear.x = pitch_rate_deg;
  cmd.angular.z = yaw_rate_deg;
  cmd.linear.z = thrust_pwm;
  cmd_vel_legacy_pub_->publish(cmd);

  RCLCPP_INFO_THROTTLE_THIS(log_throttle_ms_,
                            "controller_manager → CF rollrate=%.1f°/s pitchrate=%.1f°/s yawrate=%.1f°/s thrust_pwm=%.0f",
                            roll_rate_deg, pitch_rate_deg, yaw_rate_deg, thrust_pwm);
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

// ThrustAndOmega.thrust = desired Z acceleration deviation from gravity (m/s²).
// Physical thrust [N] = (thrust + g) * mass.
// Normalized to [0, 1]: T_norm = physical_thrust / max_thrust.
// CF motor PWM = T_norm * 60000 (linear approximation).
double CflibCommandNode::normalizeThrustToPwm(double thrust_accel) const
{
  const double thrust_n = (thrust_accel + g_) * agent_mass_;
  const double thrust_norm = thrust_n / max_thrust_;
  return std::clamp(thrust_norm * 60000.0, 0.0, 60000.0);
}

int main(int argc, char** argv)
{
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CflibCommandNode>());
  rclcpp::shutdown();
  return 0;
}
