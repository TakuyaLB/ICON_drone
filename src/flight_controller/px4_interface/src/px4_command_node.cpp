#include "px4_interface/px4_command_node.h"
#include "px4_interface/topic_name.h"

PX4CommandNode::PX4CommandNode()
: Node("px4_command_node", rclcpp::NodeOptions().allow_undeclared_parameters(true)),
  timer_counter_(0), // don't modify this
  arm_delay_(100),
  publish_frequency_(200),
  log_frequency_(1000),
  agent_mass_(declare_parameter("agent_mass", 2.66)),
  max_thrust_(declare_parameter("max_thrust", 34.192)),
  g_(declare_parameter("g", 9.81)),
  acknowledged_mode_switch_(false), // don't modify this
  acknowledged_arm_(false)          // don't modify this
{
  using std::placeholders::_1;

  const std::string controller_choice = declare_parameter("controller_choice", std::string("mpc"));
  if (controller_choice != "mpc" && controller_choice != "px4_position") {
    RCLCPP_FATAL(get_logger(),
                 "controller_choice='%s' is not valid on the PX4 path — expected \"mpc\" or \"px4_position\".",
                 controller_choice.c_str());
    throw std::runtime_error("invalid controller_choice for px4_command_node: " + controller_choice);
  }
  use_px4_position_ctrl_ = (controller_choice == "px4_position");
  const bool await_first_position_command = declare_parameter("await_first_position_command", false);
  awaiting_position_command_ = use_px4_position_ctrl_ && await_first_position_command;
  RCLCPP_INFO(get_logger(),
              "controller_choice='%s' — %s", controller_choice.c_str(),
              use_px4_position_ctrl_ ? "PX4 position controller tracks /position_cmd" : "controller_manager tracks /ctrl_cmd/thrust_omega");

  // agent_mass = bare frame + each mounted deck when a build-up is provided (e.g. Crazyflie); otherwise keep the agent_mass declared above (e.g. x500).
  const double bare_mass = declare_parameter("bare_mass", -1.0);
  if (bare_mass >= 0.0) {
    double mass = bare_mass;
    if (declare_parameter("flow_deck", false))
      mass += declare_parameter("flow_deck_mass", 0.0);
    if (declare_parameter("multiranger_deck", false))
      mass += declare_parameter("multiranger_deck_mass", 0.0);
    agent_mass_ = mass;
  }

  // NOTE: all avaliable topics from/to the Micro XRCE DDS client can be found at
  // https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/uxrce_dds_client/dds_topics.yaml
  // NOTE: an example can be found at https://docs.px4.io/main/en/ros2/offboard_control.html and
  // contains a lot of useful information
  offboard_control_mode_publisher_ =
    create_publisher<px4_msgs::msg::OffboardControlMode>(
      px4_interface::topic_name<px4_msgs::msg::OffboardControlMode>("/fmu/in/offboard_control_mode"), rclcpp::QoS(10));
  trajectory_setpoint_publisher_ =
    create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      px4_interface::topic_name<px4_msgs::msg::TrajectorySetpoint>("/fmu/in/trajectory_setpoint"), rclcpp::QoS(10));
  vehicle_command_publisher_ =
    create_publisher<px4_msgs::msg::VehicleCommand>(
      px4_interface::topic_name<px4_msgs::msg::VehicleCommand>("/fmu/in/vehicle_command"), rclcpp::QoS(10));
  thrust_omega_publisher_ =
    create_publisher<px4_msgs::msg::VehicleRatesSetpoint>(
      px4_interface::topic_name<px4_msgs::msg::VehicleRatesSetpoint>("/fmu/in/vehicle_rates_setpoint"), rclcpp::QoS(10));

  if (use_px4_position_ctrl_ && !awaiting_position_command_) {
    const Eigen::Vector3d hover(declare_parameter("traj_server/init_x", 0.0), declare_parameter("traj_server/init_y", 0.0), declare_parameter("traj_server/init_z", 0.0));
    setTrajSetpointFromENU(hover, 0.0);
    holding_init_hover_ = true;
    RCLCPP_INFO(get_logger(),
                "Streaming traj_server/init_* [%.2f, %.2f, %.2f] until the first /position_cmd",
                hover(0), hover(1), hover(2));
  } else if (awaiting_position_command_) {
    RCLCPP_INFO(get_logger(),
                "Waiting for a finite ENU /position_cmd before streaming setpoints or requesting offboard/arm");
  }

  // NOTE: we have to add PX4CommandNode:: before the function name because ISO
  // C++ bans people from taking addresses of unqualified functions for some reason
  if (use_px4_position_ctrl_)
    bspline_next_pos_and_yaw_sub_ = // directly from FUEL
      create_subscription<quadrotor_msgs::msg::PositionCommand>(
        "/position_cmd", rclcpp::QoS(10),
        std::bind(&PX4CommandNode::bsplineNextPosAndYawCallback, this, _1));
  else
    thrust_omega_sub_ = // from our own controller
      create_subscription<quadrotor_msgs::msg::ThrustAndOmega>(
        "/ctrl_cmd/thrust_omega", rclcpp::QoS(10),
        std::bind(&PX4CommandNode::thrustOmegaCallback, this, _1));

  acknowledge_sub_ = // acknowledgement from PX4
    create_subscription<px4_msgs::msg::VehicleCommandAck>(
      px4_interface::topic_name<px4_msgs::msg::VehicleCommandAck>("/fmu/out/vehicle_command_ack"), rclcpp::QoS(10).best_effort(),
      std::bind(&PX4CommandNode::acknowledgeCallback, this, _1));

  // this doesn't work if we use a normal function for unknown reasons
  auto timer_callback = [this]() -> void {
    if (awaiting_position_command_)
      return;
    if (timer_counter_ >= arm_delay_) {
      if (!acknowledged_mode_switch_) // continue doing it until PX4 says no
        // the 1 means that we're using a custom mode (at least MAVLink sees it as custom)
        // the 6 means to switch to offboard mode (defined by PX4)
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
      else if (!acknowledged_arm_) // do this after successfully switching modes
        // arm the drone (set this to 0 for disarming)
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
    }
    publish_offboard_control_mode();
    // Setpoint keep-alive
    if (use_px4_position_ctrl_)
      publish_trajectory_setpoint();
    timer_counter_++;
  };

  timer_ = create_wall_timer(publish_frequency_, timer_callback);
  RCLCPP_INFO(get_logger(), "PX4 command node started");
}

// this needs to be published every 0.5s to assure PX4 that we're still alive;
// also tells PX4 what kind of signal we're sending
void PX4CommandNode::publish_offboard_control_mode()
{
  // PX4 will scan this list from top to bottom and use the first true value
  px4_msgs::msg::OffboardControlMode msg;
  msg.position = use_px4_position_ctrl_; // position commands
  msg.velocity = false;
  msg.acceleration = false;
  msg.attitude = false;
  msg.body_rate = true;          // (thrust, angular rates) commands
  msg.thrust_and_torque = false; // (thrust, torque) commands
  msg.direct_actuator = false;
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;
  offboard_control_mode_publisher_->publish(msg);
}

// sends a MAVLink command according to the COMMAND_INT or COMMAND_LONG definitions
// this is used to switch to offboard mode and arm the drone
// in the offboard_control.html example, the value 1 is given to target_system, target_component,
// source_system and source_component, but I can't find any documentation on this
void PX4CommandNode::publish_vehicle_command(unsigned int command, float param1, float param2)
{
  px4_msgs::msg::VehicleCommand msg;
  msg.param1 = param1;
  msg.param2 = param2;
  msg.command = command;
  msg.target_system = 1;
  msg.target_component = 1;
  msg.source_system = 1;
  msg.source_component = 1;
  msg.from_external = true;
  msg.timestamp = get_clock()->now().nanoseconds() / 1000;
  vehicle_command_publisher_->publish(msg);
}

// ICON plans in ENU; PX4 takes NED. This is the single place that crosses that boundary.
void PX4CommandNode::setTrajSetpointFromENU(const Eigen::Vector3d& pos_enu, double yaw_enu)
{
  const Eigen::Vector3d pos_ned = px4_ros_com::frame_transforms::enu_to_ned_local_frame(pos_enu);
  traj_setpoint_msg_.position[0] = pos_ned(0);
  traj_setpoint_msg_.position[1] = pos_ned(1);
  traj_setpoint_msg_.position[2] = pos_ned(2);
  traj_setpoint_msg_.yaw = M_PI / 2 - yaw_enu; // deriving this formula requires good mental visualization skills
}

void PX4CommandNode::bsplineNextPosAndYawCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
{
  if (!std::isfinite(msg->position.x) || !std::isfinite(msg->position.y) ||
      !std::isfinite(msg->position.z) || !std::isfinite(msg->yaw)) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "Ignoring /position_cmd with non-finite position or yaw");
    return;
  }
  if (awaiting_position_command_) {
    awaiting_position_command_ = false;
    RCLCPP_INFO(get_logger(), "First valid /position_cmd received — starting PX4 setpoint stream");
  }
  if (holding_init_hover_) {
    holding_init_hover_ = false;
    RCLCPP_INFO(get_logger(), "First /position_cmd received — traj_server now owns the setpoint");
  }
  setTrajSetpointFromENU(Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z), msg->yaw);
  publish_trajectory_setpoint();
}

void PX4CommandNode::publish_trajectory_setpoint()
{
  RCLCPP_INFO_THROTTLE_THIS(log_frequency_,
                            "%s: (%.2f, %.2f, %.2f, %.2f)",
                            holding_init_hover_ ? "Init hover" : "Ref",
                            traj_setpoint_msg_.position[0], traj_setpoint_msg_.position[1],
                            traj_setpoint_msg_.position[2], traj_setpoint_msg_.yaw);
  traj_setpoint_msg_.timestamp = get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_publisher_->publish(traj_setpoint_msg_);
}

void PX4CommandNode::thrustOmegaCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg)
{
  // // NOTE: the three angular rates can be viewed as a vector in 3D space,
  // // so they can be transformed just like any other ordinary 3D vector
  // // UPDATE: after second thought, I don't think you can do that
  // // NOTE: FLU (X Forward, Y Left, Z Up) is the body frame used by ROS (aka baselink frame),
  // // while FRD (X Forward, Y Right, Z Down) is the body frame used by PX4 (aka aircraft frame)
  // // NOTE: the information in the last note was taken from lines 191-193 of
  // // https://github.com/PX4/px4_ros_com/blob/main/include/px4_ros_com/frame_transforms.h
  // Eigen::Vector3d px4_omega = px4_ros_com::frame_transforms::baselink_to_aircraft_body_frame(
  //   Eigen::Vector3d(msg->omega_x, msg->omega_y, msg->omega_z));

  // take 3 -- do randomly change the sign until it works;
  thrust_omega_msg_.roll = msg->omega_x;
  thrust_omega_msg_.pitch = -msg->omega_y;
  thrust_omega_msg_.yaw = -msg->omega_z;
  thrust_omega_msg_.thrust_body[0] = 0.0; // thrust is zero in the x-axis
  thrust_omega_msg_.thrust_body[1] = 0.0; // thrust is zero in the y-axis
  thrust_omega_msg_.thrust_body[2] = -normalize_thrust(msg->thrust);
  thrust_omega_msg_.timestamp = get_clock()->now().nanoseconds() / 1000;
  thrust_omega_publisher_->publish(thrust_omega_msg_);
}

void PX4CommandNode::acknowledgeCallback(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg)
{
  if (msg->result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED)
    switch (msg->command) { // currently there're only two types of commands
    case px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE:
      acknowledged_mode_switch_ = true;
      break;
    case px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM:
      acknowledged_arm_ = true;
      RCLCPP_INFO(get_logger(), "Armed successfully");
      break;
    }
}

// normalize the thrust to the range [-1, 1]
// NOTE: positive is down, negative is up (I think)
double PX4CommandNode::normalize_thrust(double thrust)
{
  // TODO figure out the correct mass
  const double mass = agent_mass_;
  double T_des_normalized = (thrust + mass * g_) / max_thrust_; // convert from acceleration to force, the equilibrium T_normalized is ~0.74
  return T_des_normalized;                                      // normalize directly
}

int main(int argc, char** argv)
{
  setvbuf(stdout, NULL, _IONBF, BUFSIZ);
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PX4CommandNode>());
  rclcpp::shutdown();
  return 0;
}
