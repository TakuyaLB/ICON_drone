#ifndef CF_INTERFACE__CF_COMMAND_NODE_H
#define CF_INTERFACE__CF_COMMAND_NODE_H

#define RCLCPP_INFO_THROTTLE_THIS(...) \
  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), __VA_ARGS__)

#include "crazyflie_interfaces/msg/full_state.hpp"
#include "crazyflie_interfaces/srv/arm.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "quadrotor_msgs/msg/position_command.hpp"
#include "quadrotor_msgs/msg/thrust_and_omega.hpp"
#include "std_msgs/msg/empty.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <chrono>
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <stdexcept>
#include <string>

class CfCommandNode : public rclcpp::Node
{
public:
  CfCommandNode();

private:
  // Startup gate (both control modes share it):
  //   WAITING_FOR_GO — hold on the ground, stream nothing (motors off), until the
  //                    operator calls the icon_takeoff service.
  //   ARMING         — arm request in flight; hold (motors off) until the firmware confirms
  //                    armed, then go READY. Arming before streaming is mandatory (a setpoint
  //                    sent pre-arm is ignored → dead motors), so this makes takeoff deterministic.
  //   READY          — armed; stream the control command directly (FullState for
  //                    high-level mode, cmd_vel_legacy for controller_manager mode).
  //   ABORTED        — arm confirmation never arrived within the timeout; hold on the ground
  //                    (motors off) and surface an error. Fail CLOSED: on the ground the safe
  //                    failure is "don't fly", never "stream anyway" (a late/lost-ack arm while
  //                    already streaming live setpoints → uncommanded liftoff). The operator can
  //                    re-call icon_takeoff to retry (arming is idempotent).
  enum class StartupState { WAITING_FOR_GO,
                            ARMING,
                            READY,
                            ABORTED };

  void highLevelCmdCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg);
  void controllerManagerCmdCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg);
  void timerCallback();

  // Explicit takeoff gate: arms the firmware and releases the WAITING_FOR_GO hold so streaming (and thus takeoff) begins. Used by BOTH control modes.
  void startCallback(const std::shared_ptr<std_srvs::srv::Trigger::Request> req,
                     std::shared_ptr<std_srvs::srv::Trigger::Response> res);
  void publishHighLevelCommand();
  void publishControllerManagerCommand();

  double normalizeThrustToPwm(double thrust_accel) const;

private:
  // --- Parameters ---
  std::string cf_name_;
  bool use_cf_mellinger_; // controller_choice=="cf_mellinger": firmware Mellinger tracks FullState
  double g_, agent_mass_, max_thrust_;
  int cmd_frequency_hz_;

  // --- Subscriptions ---
  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr high_level_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::ThrustAndOmega>::SharedPtr controller_manager_sub_;

  // --- Publishers ---
  rclcpp::Publisher<crazyflie_interfaces::msg::FullState>::SharedPtr full_state_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_legacy_pub_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr takeoff_pub_; // one-shot: READY reached, lifting off

  // --- Service clients ---
  rclcpp::Client<crazyflie_interfaces::srv::Arm>::SharedPtr arm_client_;

  // --- Service servers ---
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr start_srv_; // icon_takeoff gate

  // --- Timer ---
  rclcpp::TimerBase::SharedPtr cmd_timer_;

  // --- Startup state ---
  StartupState startup_state_{StartupState::WAITING_FOR_GO};

  // --- Latest high-level command (high-level mode) ---
  crazyflie_interfaces::msg::FullState last_full_state_;

  // --- controller_manager command state (controller_manager mode). cm_ = controller_manager;
  //     it hosts the low-level controller (MPC / geometric / LQR), output = thrust + body rates. ---
  double cm_thrust_{0.0};
  double cm_omega_x_{0.0}, cm_omega_y_{0.0}, cm_omega_z_{0.0};
  bool has_cm_cmd_{false};

  // --- Thrust-lock release (controller_manager mode) ---
  // The Crazyflie legacy commander boots with thrust locked and only unlocks on a
  // thrust==0 setpoint (crtp_commander_rpyt.c). On entering READY we first stream
  // a few zero-thrust idle setpoints to release the lock, then forward real commands.
  int thrust_unlock_ticks_; // number of zero-thrust setpoints to send first
  int thrust_unlock_counter_{0};

  // --- Arm handshake (ARMING state) ---
  // We wait for the firmware's arm response before streaming. If the response never comes (e.g. service hiccup), go ABORTED after this many ticks — fail closed (stay grounded), never stream on a guess. The operator re-calls icon_takeoff to retry.
  int arming_timeout_ticks_;
  int arming_wait_counter_{0};

  // --- Logging ---
  int log_throttle_ms_{2000};
};

#endif // CF_INTERFACE__CF_COMMAND_NODE_H
