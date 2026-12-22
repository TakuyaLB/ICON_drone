#include "px4_ctrl_ros2/PX4CtrlFSM.h"
#include <px4_msgs/msg/manual_control_setpoint.hpp>
#include <rclcpp/rclcpp.hpp>

class PX4CtrlNode : public rclcpp::Node
{
public:
  PX4CtrlNode() : Node("px4ctrl")
  {
    param_.config_from_node(shared_from_this());

    max_thrust_estimator_ = std::make_unique<MaxThrustEstimator>(param_.gra, param_.thr_map.hover_percentage);
    controller_ = std::make_unique<LinearControl>(param_, *max_thrust_estimator_);
    fsm_ = std::make_unique<PX4CtrlFSM>(shared_from_this(), param_, *controller_);

    rmw_qos_profile_t qos_profile = rmw_qos_profile_sensor_data;
    auto qos = rclcpp::QoS(rclcpp::QoSInitialization(qos_profile.history, 5), qos_profile);

    state_sub_ = create_subscription<px4_msgs::msg::VehicleStatus>(
      "/fmu/out/vehicle_status", qos,
      std::bind(&State_Data_t::feed, &fsm_->state_data, std::placeholders::_1));

    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "odom", 10,
      [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
        fsm_->odom_data.feed(msg, get_clock(), fsm_->param);
      });

    cmd_sub_ = create_subscription<quadrotor_msgs::msg::PositionCommand>(
      "cmd", 10,
      [this](const quadrotor_msgs::msg::PositionCommand::SharedPtr msg) {
        fsm_->cmd_data.feed(msg, get_clock());
      });

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
      "/fmu/out/vehicle_imu", qos,
      [this](const sensor_msgs::msg::Imu::SharedPtr msg) {
        fsm_->imu_data.feed(msg, get_clock());
      });

    if (!param_.takeoff_land.no_RC) {
      rc_sub_ = create_subscription<px4_msgs::msg::ManualControlSetpoint>(
        "/fmu/out/manual_control_setpoint", qos,
        [this](const px4_msgs::msg::ManualControlSetpoint::SharedPtr msg) {
          fsm_->rc_data.feed(msg, get_clock());
        });
    }

    bat_sub_ = create_subscription<sensor_msgs::msg::BatteryState>(
      "/fmu/out/battery_status", 10,
      [this](const sensor_msgs::msg::BatteryState::SharedPtr msg) {
        fsm_->bat_data.feed(msg, get_clock());
      });

    takeoff_land_sub_ = create_subscription<quadrotor_msgs::msg::TakeoffLand>(
      "takeoff_land", 10,
      [this](const quadrotor_msgs::msg::TakeoffLand::SharedPtr msg) {
        fsm_->takeoff_land_data.feed(msg, get_clock());
      });

    std::chrono::duration<double> period(1.0 / param_.ctrl_freq_max);
    timer_ = create_wall_timer(period, std::bind(&PX4CtrlFSM::process, fsm_.get()));

    RCLCPP_INFO(get_logger(), "[px4ctrl] Node successfully initialized.");
  }

private:
  Parameter_t param_;
  std::unique_ptr<MaxThrustEstimator> max_thrust_estimator_;
  std::unique_ptr<LinearControl> controller_;
  std::unique_ptr<PX4CtrlFSM> fsm_;

  rclcpp::Subscription<px4_msgs::msg::VehicleStatus>::SharedPtr state_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::PositionCommand>::SharedPtr cmd_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<px4_msgs::msg::ManualControlSetpoint>::SharedPtr rc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr bat_sub_;
  rclcpp::Subscription<quadrotor_msgs::msg::TakeoffLand>::SharedPtr takeoff_land_sub_;

  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char* argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PX4CtrlNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}