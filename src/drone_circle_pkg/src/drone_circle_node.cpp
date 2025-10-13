#include "drone_circle_node.h"

DroneCircleNode::DroneCircleNode()
: Node("drone_circle_node"),
  timer_counter_(0), // don't modify this
  arm_delay_(100),
  publish_frequency_(200),
  log_frequency_(1000),
  use_FUEL_(false),                 // change this to switch between fuel next_viewpoint control and MPC control
  acknowledged_mode_switch_(false), // don't modify this
  acknowledged_arm_(false)          // don't modify this
{
  using std::placeholders::_1;

  // NOTE: all avaliable topics from/to the Micro XRCE DDS client can be found at
  // https://github.com/PX4/PX4-Autopilot/blob/main/src/modules/uxrce_dds_client/dds_topics.yaml
  // NOTE: an example can be found at https://docs.px4.io/main/en/ros2/offboard_control.html and
  // contains a lot of useful information
  offboard_control_mode_publisher_ =
    create_publisher<px4_msgs::msg::OffboardControlMode>(
      "/fmu/in/offboard_control_mode", rclcpp::QoS(10));
  trajectory_setpoint_publisher_ =
    create_publisher<px4_msgs::msg::TrajectorySetpoint>(
      "/fmu/in/trajectory_setpoint", rclcpp::QoS(10));
  vehicle_command_publisher_ =
    create_publisher<px4_msgs::msg::VehicleCommand>(
      "/fmu/in/vehicle_command", rclcpp::QoS(10));
  thrust_omega_publisher_ =
    create_publisher<px4_msgs::msg::VehicleRatesSetpoint>(
      "/fmu/in/vehicle_rates_setpoint", rclcpp::QoS(10));

  // NOTE: we have to add DroneCircleNode:: before the function name because ISO
  // C++ bans people from taking addresses of unqualified functions for some reason
  if (use_FUEL_)
    // next_pos_and_yaw_sub_ = // directly from FUEL
    //   create_subscription<quadrotor_msgs::msg::NextPosAndYaw>(
    //     "/planning/next_pos_and_yaw", rclcpp::QoS(10),
    //     std::bind(&DroneCircleNode::nextPosAndYawCallback, this, _1));
    bspline_next_pos_and_yaw_sub_ = // directly from FUEL
      create_subscription<quadrotor_msgs::msg::PositionCommand>(
        "/position_cmd", rclcpp::QoS(10),
        std::bind(&DroneCircleNode::bsplineNextPosAndYawCallback, this, _1));
  else
    thrust_omega_sub_ = // from our own controller
      create_subscription<quadrotor_msgs::msg::ThrustAndOmega>(
        "/ctrl_cmd/thrust_omega", rclcpp::QoS(10),
        std::bind(&DroneCircleNode::thrustOmegaCallback, this, _1));
  acknowledge_sub_ = // acknowledgement from PX4
    create_subscription<px4_msgs::msg::VehicleCommandAck>(
      "/fmu/out/vehicle_command_ack", rclcpp::QoS(10).best_effort(), // dds_topics.yaml saved the day
      std::bind(&DroneCircleNode::acknowledgeCallback, this, _1));

  // this doesn't work if we use a normal function for unknown reasons
  auto timer_callback = [this]() -> void
  {
    if (timer_counter_ >= arm_delay_)
    {
      if (!acknowledged_mode_switch_) // continue doing it until PX4 says no
        // the 1 means that we're using a custom mode (at least MAVLink sees it as custom)
        // the 6 means to switch to offboard mode (defined by PX4)
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_DO_SET_MODE, 1, 6);
      else if (!acknowledged_arm_) // do this after successfully switching modes
        // arm the drone (set this to 0 for disarming)
        publish_vehicle_command(px4_msgs::msg::VehicleCommand::VEHICLE_CMD_COMPONENT_ARM_DISARM, 1);
    }
    publish_offboard_control_mode();
    timer_counter_++;
  };

  timer_ = create_wall_timer(publish_frequency_, timer_callback);

  RCLCPP_INFO(get_logger(), "Drone circle node instantiated");
}

// this needs to be published every 0.5s to assure PX4 that we're still alive;
// also tells PX4 what kind of signal we're sending
void DroneCircleNode::publish_offboard_control_mode()
{
  // PX4 will scan this list from top to bottom and use the first true value
  px4_msgs::msg::OffboardControlMode msg;
  msg.position = use_FUEL_; // position commands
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
// in the offboard_control.html example, the value 1 is given to target_system, target_component, source_system and source_component, but I'm can't find any documentation on this
void DroneCircleNode::publish_vehicle_command(unsigned int command, float param1, float param2)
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

void DroneCircleNode::nextPosAndYawCallback(const quadrotor_msgs::msg::NextPosAndYaw::SharedPtr msg)
{
  Eigen::Vector3d px4_pos = px4_ros_com::frame_transforms::enu_to_ned_local_frame(
    Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z));
  traj_setpoint_msg_.position[0] = px4_pos(0);
  traj_setpoint_msg_.position[1] = px4_pos(1);
  traj_setpoint_msg_.position[2] = px4_pos(2);
  traj_setpoint_msg_.yaw = M_PI / 2 - msg->yaw; // deriving this formula requires
                                                // good mental visualization skills
  RCLCPP_INFO_THROTTLE_THIS(
    log_frequency_,
    "Ref: (%.2f, %.2f, %.2f, %.2f)",
    traj_setpoint_msg_.position[0], traj_setpoint_msg_.position[1],
    traj_setpoint_msg_.position[2], traj_setpoint_msg_.yaw);

  traj_setpoint_msg_.timestamp = get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_publisher_->publish(traj_setpoint_msg_);
}

void DroneCircleNode::bsplineNextPosAndYawCallback(const quadrotor_msgs::msg::PositionCommand::SharedPtr msg)
{
  Eigen::Vector3d px4_pos = px4_ros_com::frame_transforms::enu_to_ned_local_frame(
    Eigen::Vector3d(msg->position.x, msg->position.y, msg->position.z));
  traj_setpoint_msg_.position[0] = px4_pos(0);
  traj_setpoint_msg_.position[1] = px4_pos(1);
  traj_setpoint_msg_.position[2] = px4_pos(2);
  traj_setpoint_msg_.yaw = M_PI / 2 - msg->yaw;

  RCLCPP_INFO_THROTTLE_THIS(
    log_frequency_,
    "Ref: (%.2f, %.2f, %.2f, %.2f)",
    traj_setpoint_msg_.position[0], traj_setpoint_msg_.position[1],
    traj_setpoint_msg_.position[2], traj_setpoint_msg_.yaw);

  traj_setpoint_msg_.timestamp = get_clock()->now().nanoseconds() / 1000;
  trajectory_setpoint_publisher_->publish(traj_setpoint_msg_);
}

void DroneCircleNode::thrustOmegaCallback(const quadrotor_msgs::msg::ThrustAndOmega::SharedPtr msg)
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

  // // take 2 (I just realized the result is the same as the above method)
  // // FRD_roll  = pi + FLU_roll
  // // FRD_pitch = pi - FLU_pitch
  // // FRD_yaw   = -FLU_yaw
  // thrust_omega_msg_.roll = msg->omega_x;
  // thrust_omega_msg_.pitch = -msg->omega_y;
  // thrust_omega_msg_.yaw = -msg->omega_z;
  // thrust_omega_msg_.thrust_body[0] = 0.0; // thrust is zero in the x-axis
  // thrust_omega_msg_.thrust_body[1] = 0.0; // thrust is zero in the y-axis
  // thrust_omega_msg_.thrust_body[2] = -normalize_thrust(msg->thrust);

  // take 3 -- do randomly change the sign until it works;
  thrust_omega_msg_.roll = msg->omega_x;
  thrust_omega_msg_.pitch = -msg->omega_y;
  thrust_omega_msg_.yaw = -msg->omega_z;
  thrust_omega_msg_.thrust_body[0] = 0.0; // thrust is zero in the x-axis
  thrust_omega_msg_.thrust_body[1] = 0.0; // thrust is zero in the y-axis
  thrust_omega_msg_.thrust_body[2] = -normalize_thrust(msg->thrust);

  // RCLCPP_INFO(
  //   get_logger(),
  //   "Control: (%.2f, %.2f, %.2f, %.2f)",
  //   thrust_omega_msg_.thrust_body[2], thrust_omega_msg_.roll,
  //   thrust_omega_msg_.pitch, thrust_omega_msg_.yaw);

  thrust_omega_msg_.timestamp = get_clock()->now().nanoseconds() / 1000;
  thrust_omega_publisher_->publish(thrust_omega_msg_);
}

void DroneCircleNode::acknowledgeCallback(const px4_msgs::msg::VehicleCommandAck::SharedPtr msg)
{
  if (msg->result == px4_msgs::msg::VehicleCommandAck::VEHICLE_CMD_RESULT_ACCEPTED)
    switch (msg->command) // currently there're only two types of commands
    {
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
double DroneCircleNode::normalize_thrust(double thrust)
{
  // TODO figure out the correct mass
  const double mass = 2.51821 + 0.061;                      // drone + camera
  const double T_max = 34.192;                              // max thrust taken from https://discuss.px4.io/t/36265
  double T_des_normalized = (thrust + mass * 9.81) / T_max; // convert from acceleration to force, the equalibrium T_normalized is -0.74.
  return T_des_normalized;                                  // normalize directly
}

int main(int argc, char** argv)
{
  setvbuf(stdout, NULL, _IONBF, BUFSIZ); // I think this disables buffering for stdout
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DroneCircleNode>());
  rclcpp::shutdown();
  return 0;
}
