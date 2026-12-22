#ifndef __PX4CTRLPARAM_H
#define __PX4CTRLPARAM_H

#include <rclcpp/rclcpp.hpp>

class Parameter_t
{
public:
  struct Gain {
    double Kp0, Kp1, Kp2;
    double Kv0, Kv1, Kv2;
    double Kvi0, Kvi1, Kvi2;
    double Kvd0, Kvd1, Kvd2;
    double KAngR, KAngP, KAngY;
  };

  struct RotorDrag {
    double x, y, z;
    double k_thrust_horz;
  };

  struct MsgTimeout {
    double odom;
    double rc;
    double cmd;
    double imu;
    double bat;
  };

  struct ThrustMapping {
    bool print_val;
    double K1;
    double K2;
    double K3;
    bool accurate_thrust_model;
    double hover_percentage;
  };

  struct RCReverse {
    bool roll;
    bool pitch;
    bool yaw;
    bool throttle;
  };

  struct AutoTakeoffLand {
    bool enable;
    bool enable_auto_arm;
    bool no_RC;
    double height;
    double speed;
  };

  Gain gain;
  RotorDrag rt_drag;
  MsgTimeout msg_timeout;
  RCReverse rc_reverse;
  ThrustMapping thr_map;
  AutoTakeoffLand takeoff_land;

  int pose_solver;
  double mass;
  double gra;
  double max_angle;
  double ctrl_freq_max;
  double max_manual_vel;
  double low_voltage;

  bool indi_enabled{false};
  bool use_bodyrate_ctrl;
  bool is_gazebo_simulation;

  Parameter_t();
  void config_from_node(rclcpp::Node::SharedPtr node);

private:
  template <typename TName, typename TVal>
  void read_essential_param(rclcpp::Node::SharedPtr node, const TName& name, TVal& val)
  {
    node->declare_parameter<TVal>(std::string(name), val);
    if (!node->get_parameter(std::string(name), val)) {
      RCLCPP_ERROR(node->get_logger(), "Read param: %s failed.", std::string(name).c_str());
    }
  }
};

#endif