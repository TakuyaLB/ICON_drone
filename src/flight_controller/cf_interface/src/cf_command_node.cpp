#include "cf_interface/cf_command_node.h"

using namespace std::chrono_literals;
using std::placeholders::_1;

CfCommandNode::CfCommandNode()
: Node("cf_command_node", rclcpp::NodeOptions().allow_undeclared_parameters(true))
{
  cf_name_ = declare_parameter("cf_name", std::string("crazyflie_0"));

  // controller_choice: "mpc" = ICON controller_manager closes the loop (thrust + body rates);
  // "cf_mellinger" = the Crazyflie firmware's own Mellinger controller tracks FullState setpoints.
  const std::string controller_choice = declare_parameter("controller_choice", std::string("mpc"));
  if (controller_choice != "mpc" && controller_choice != "cf_mellinger") {
    RCLCPP_FATAL(get_logger(),
                 "controller_choice='%s' is not valid on the Crazyflie path — expected \"mpc\" or \"cf_mellinger\".",
                 controller_choice.c_str());
    throw std::runtime_error("invalid controller_choice for cf_command_node: " + controller_choice);
  }
  use_cf_mellinger_ = (controller_choice == "cf_mellinger");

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

  // Max time to wait for the firmware's arm confirmation before streaming anyway.
  const double arming_timeout_s = declare_parameter("arming_timeout_s", 3.0);
  arming_timeout_ticks_ = static_cast<int>(arming_timeout_s * cmd_frequency_hz_);

  // Takeoff gate (both modes): hold on the ground, stream nothing (motors off) until the
  // operator calls icon_takeoff; then fly straight off our command (FullState or cmd_vel_legacy).
  startup_state_ = StartupState::WAITING_FOR_GO;
  RCLCPP_INFO(get_logger(),
              "Holding on ground (motors off). The drone will NOT take off until you give the go:\n"
              "  ros2 service call /%s/icon_takeoff std_srvs/srv/Trigger\n"
              "That arms the firmware and starts streaming the %s control command. ",
              cf_name_.c_str(),
              use_cf_mellinger_ ? "firmware Mellinger (FullState)"
                                : "controller_manager (cmd_vel_legacy)");

  // --- Publishers ---
  full_state_pub_ = create_publisher<crazyflie_interfaces::msg::FullState>(
    "/" + cf_name_ + "/cmd_full_state", rclcpp::QoS(10));
  cmd_vel_legacy_pub_ = create_publisher<geometry_msgs::msg::Twist>(
    "/" + cf_name_ + "/cmd_vel_legacy", rclcpp::QoS(10));
  // Trigger bag recorder when receiving this transition signal from WAITING_FOR_GO -> READY.
  takeoff_pub_ = create_publisher<std_msgs::msg::Empty>(
    "/" + cf_name_ + "/icon_takeoff_started",
    rclcpp::QoS(1).transient_local().reliable());

  // --- Service clients ---
  arm_client_ = create_client<crazyflie_interfaces::srv::Arm>(
    "/" + cf_name_ + "/arm");

  // --- Service servers ---
  // Explicit takeoff gate for both control modes (see WAITING_FOR_GO).
  start_srv_ = create_service<std_srvs::srv::Trigger>(
    "/" + cf_name_ + "/icon_takeoff",
    std::bind(&CfCommandNode::startCallback, this,
              std::placeholders::_1, std::placeholders::_2));

  // --- Subscriptions ---
  if (use_cf_mellinger_) {
    // high-level mode: traj_server position commands (x,y,z,yaw) → FullState → Mellinger
    high_level_sub_ = create_subscription<quadrotor_msgs::msg::PositionCommand>(
      "/position_cmd", rclcpp::QoS(10),
      std::bind(&CfCommandNode::highLevelCmdCallback, this, _1));
    RCLCPP_INFO(get_logger(), "high-level mode: subscribing /position_cmd → cmd_full_state (Mellinger)");

    // Takeoff-to-hover: the firmware Mellinger climbs to it and holds. The first real /position_cmd (received while READY) overwrites this; see highLevelCmdCallback.
    std::vector<double> hover =
      declare_parameter("init_hover_pos_and_yaw", std::vector<double>{0.0, 0.0, 0.2, 0.0});
    if (hover.size() != 4) {
      RCLCPP_WARN(get_logger(),
                  "init_hover_pos_and_yaw must be [x, y, z, yaw]; got %zu values — using [0, 0, 0.2, 0]",
                  hover.size());
      hover = {0.0, 0.0, 0.2, 0.0};
    }
    last_full_state_ = crazyflie_interfaces::msg::FullState();
    last_full_state_.pose.position.x = hover[0];
    last_full_state_.pose.position.y = hover[1];
    last_full_state_.pose.position.z = hover[2];
    last_full_state_.pose.orientation.w = std::cos(hover[3] / 2.0);
    last_full_state_.pose.orientation.z = std::sin(hover[3] / 2.0);
    RCLCPP_INFO(get_logger(),
                "high-level takeoff target (init_hover_pos_and_yaw): [%.2f, %.2f, %.2f] yaw=%.2f",
                hover[0], hover[1], hover[2], hover[3]);
  } else {
    // controller_manager mode: low-level thrust + body rates from controller_manager
    controller_manager_sub_ = create_subscription<quadrotor_msgs::msg::ThrustAndOmega>(
      "/ctrl_cmd/thrust_omega", rclcpp::QoS(10),
      std::bind(&CfCommandNode::controllerManagerCmdCallback, this, _1));
    RCLCPP_INFO(get_logger(), "controller_manager mode: subscribing /ctrl_cmd/thrust_omega → cmd_vel_legacy (firmware PID inner loop)");
    RCLCPP_WARN(get_logger(),
                "controller_manager mode on real Crazyflie is experimental. Consider controller_choice:=\"cf_mellinger\" for better tracking.");
  }

  auto period = std::chrono::milliseconds(1000 / cmd_frequency_hz_);
  cmd_timer_ = create_wall_timer(period, std::bind(&CfCommandNode::timerCallback, this));

  RCLCPP_INFO(get_logger(), "cf_command_node started (cf_name=%s, mass=%.4f kg, max_thrust=%.3f N)",
              cf_name_.c_str(), agent_mass_, max_thrust_);
}

// ─── Subscriptions ──────────────────────────────────────────────────────────

void CfCommandNode::highLevelCmdCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
{
  if (startup_state_ != StartupState::READY)
    return;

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
}

void CfCommandNode::controllerManagerCmdCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg)
{
  cm_thrust_ = msg->thrust;
  cm_omega_x_ = msg->omega_x;
  cm_omega_y_ = msg->omega_y;
  cm_omega_z_ = msg->omega_z;
  has_cm_cmd_ = true;
}

// ─── Takeoff gate ────────────────────────────────────────────────────────────

void CfCommandNode::startCallback(
  const std::shared_ptr<std_srvs::srv::Trigger::Request> /*req*/,
  std::shared_ptr<std_srvs::srv::Trigger::Response> res)
{
  // Accept the go only from the ground: the initial hold (WAITING_FOR_GO) or after a previously
  // aborted arm (ABORTED). Reject while ARMING/READY so a re-call can't disturb an in-progress
  // arm or an airborne vehicle.
  if (startup_state_ != StartupState::WAITING_FOR_GO &&
      startup_state_ != StartupState::ABORTED) {
    res->success = false;
    res->message = "Ignored — already taking off / airborne.";
    RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
    return;
  }

  // One-shot takeoff (PX4-like): arm, then take off automatically. Order is critical — the
  // firmware ignores a thrust-lock-release setpoint sent before it is armed, so we send arm,
  // move to ARMING (motors off), and only enter READY (→ stream → liftoff) once the arm RESPONSE
  // arrives. (Fire-and-forget + immediate streaming raced the arm → intermittently dead motors.)
  if (!arm_client_->service_is_ready()) {
    res->success = false;
    res->message = "Arm service not available (is crazyflie_server connected?). Not taking off.";
    RCLCPP_WARN(get_logger(), "icon_takeoff: %s", res->message.c_str());
    return;
  }

  arming_wait_counter_ = 0;
  startup_state_ = StartupState::ARMING;

  auto arm_req = std::make_shared<crazyflie_interfaces::srv::Arm::Request>();
  arm_req->arm = true;
  arm_client_->async_send_request(
    arm_req,
    [this](rclcpp::Client<crazyflie_interfaces::srv::Arm>::SharedFuture /*future*/) {
      if (startup_state_ == StartupState::ARMING) {
        startup_state_ = StartupState::READY;
        takeoff_pub_->publish(std_msgs::msg::Empty());
        RCLCPP_WARN(get_logger(),
                    "icon_takeoff: firmware armed — streaming control command, lifting off.");
      }
    });

  res->success = true;
  res->message = "Go received — arming; will take off automatically once the firmware confirms armed.";
  RCLCPP_WARN(get_logger(), "icon_takeoff: %s", res->message.c_str());
}

// ─── Timer callback (cmd_frequency_hz_) ─────────────────────────────────────

void CfCommandNode::timerCallback()
{
  switch (startup_state_) {
  case StartupState::WAITING_FOR_GO:
    // Explicit takeoff gate: publish nothing (motors off) until icon_takeoff is called. The drone never lifts off on its own when the map becomes ready.
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 3000,
                         "Holding on ground — call /%s/icon_takeoff (std_srvs/srv/Trigger) to take off.",
                         cf_name_.c_str());
    break;

  case StartupState::ARMING:
    // Arm request sent; hold (motors off) until the arm response flips us to READY.
    // Fail CLOSED: if the response never arrives, ABORT (stay grounded) — never stream on a
    // guess. Streaming live setpoints into an unconfirmed arm risks an uncommanded liftoff if
    // the arm was merely lost-in-transit and lands late. On the ground "don't fly" is the safe
    // failure; the in-flight "never drop the stream" rule does not apply pre-takeoff.
    if (++arming_wait_counter_ > arming_timeout_ticks_) {
      RCLCPP_ERROR(get_logger(),
                   "icon_takeoff: no arm confirmation after %.1fs — ABORTING takeoff (staying on "
                   "the ground, motors off). Re-call /%s/icon_takeoff to retry.",
                   static_cast<double>(arming_timeout_ticks_) / cmd_frequency_hz_,
                   cf_name_.c_str());
      startup_state_ = StartupState::ABORTED;
    }
    break;

  case StartupState::READY:
    if (use_cf_mellinger_)
      publishHighLevelCommand();
    else
      publishControllerManagerCommand();
    break;

  case StartupState::ABORTED:
    // Arm never confirmed: hold on the ground (motors off). Operator re-calls icon_takeoff to retry.
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 3000,
                          "Takeoff aborted (no arm confirmation) — on the ground, motors off. "
                          "Re-call /%s/icon_takeoff to retry.",
                          cf_name_.c_str());
    break;
  }
}

// ─── Command publishers ───────────────────────────────────────────────────────

void CfCommandNode::publishHighLevelCommand()
{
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

void CfCommandNode::publishControllerManagerCommand()
{
  // Stay silent until the first real controller_manager command arrives so the Crazyflie's
  // high-level commander can maintain hover undisturbed after takeoff.
  if (!has_cm_cmd_)
    return;

  // Safety: clamp implausible commands (usually bad odometry) to safe bounds but ALWAYS
  // forward — never drop. A dropped command opens a stream gap → firmware re-locks thrust /
  // loses the setpoint → motor cut or tumble mid-air (open review item #5).
  constexpr double kMaxOmeg = 3.0;    // rad/s per axis
  constexpr double kMaxThrust = 20.0; // N of force deviation (far beyond CF range; the PWM clamp is the real limit)
  const double wx = std::clamp(cm_omega_x_, -kMaxOmeg, kMaxOmeg);
  const double wy = std::clamp(cm_omega_y_, -kMaxOmeg, kMaxOmeg);
  const double wz = std::clamp(cm_omega_z_, -kMaxOmeg, kMaxOmeg);
  const double th = std::clamp(cm_thrust_, -kMaxThrust, kMaxThrust);
  if (wx != cm_omega_x_ || wy != cm_omega_y_ || wz != cm_omega_z_ || th != cm_thrust_) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "controller_manager command out of safe range (ωx=%.1f ωy=%.1f ωz=%.1f T=%.1f) — "
                         "check odometry. Clamping and forwarding.",
                         cm_omega_x_, cm_omega_y_, cm_omega_z_, cm_thrust_);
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

  // Body-rate (firmware RATE mode): roll/pitch fields are body RATES (deg/s), forwarded
  // directly. Controller ω is ROS FLU (X-fwd,Y-left,Z-up); map each axis to the firmware's
  // physical convention (derived from firmware):
  //   roll : firmware tracks +gyro.x → matches FLU.                send +ωx
  //   pitch: firmware tracks -gyro.y (pitch-positive = nose-UP) →  send -ωy
  //   yaw  : firmware tracks +gyro.z (CF yaw is Z-up/FLU).         send +ωz
  // Chain: node → crazyswarm2 _cmd_vel_legacy_changed → cflib send_setpoint → firmware
  // (pitch ref: crazyflie-firmware controller_pid.c:124).
  //
  // NOTE (Only derived from firmware code; need to verify with the documentation but couldn't find one)
  // The conversion looks like PX4 but is NOT a frame change. px4_command_node negates pitch & yaw
  // because ROS FLU → PX4 FRD is a real 180°-about-X coordinate transform (negates Y,Z).
  // The Crazyflie body frame IS FLU (same as ROS), so there is no FLU→FRD conversion here.
  // The matching pitch/yaw negations are a COINCIDENCE of two independent firmware sign
  // conventions: pitch ← rate feedback uses -gyro.y (controller_pid.c:124); yaw ← legacy
  // commander inverts the input (crtp_commander_rpyt.c:214, "legacy rate input is inverted").
  const double rad2deg = 180.0 / M_PI;
  const double roll_rate_deg = wx * rad2deg;
  const double pitch_rate_deg = -wy * rad2deg;
  const double yaw_rate_deg = -wz * rad2deg; // node sends -ωz; firmware re-inverts (yaw=-values->yaw) → net +ωz
  const double thrust_pwm = normalizeThrustToPwm(th);

  // cmd_vel_legacy Twist mapping (crazyswarm2 _cmd_vel_legacy_changed):
  //   roll = +linear.y, pitch = -linear.x, yawrate = +angular.z, thrust = linear.z (clamped 0..60000)
  geometry_msgs::msg::Twist cmd;
  cmd.linear.y = roll_rate_deg;
  cmd.linear.x = pitch_rate_deg;
  cmd.angular.z = yaw_rate_deg;
  cmd.linear.z = thrust_pwm;
  cmd_vel_legacy_pub_->publish(cmd);

  RCLCPP_INFO_THROTTLE_THIS(log_throttle_ms_,
                            "controller_manager → CF: roll=%.1f pitch=%.1f yaw=%.1f deg/s  thrust_pwm=%.0f",
                            roll_rate_deg, pitch_rate_deg, yaw_rate_deg, thrust_pwm);
}

// ─── Helpers ─────────────────────────────────────────────────────────────────

// ThrustAndOmega.thrust is a FORCE deviation from hover [N] = ‖force‖−m·g (as geo_ctrl/LQR
// emit and px4_command_node consumes) — a FORCE, not an acceleration. PWM = (thrust+m·g)/max_thrust · 60000 (matches PX4's T_norm). Hover (deviation 0) is the max_thrust calibration point.
double CfCommandNode::normalizeThrustToPwm(double thrust_deviation) const
{
  const double thrust_n = thrust_deviation + agent_mass_ * g_;
  const double thrust_norm = thrust_n / max_thrust_;
  return std::clamp(thrust_norm * 60000.0, 0.0, 60000.0);
}

int main(int argc, char** argv)
{
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CfCommandNode>());
  rclcpp::shutdown();
  return 0;
}
