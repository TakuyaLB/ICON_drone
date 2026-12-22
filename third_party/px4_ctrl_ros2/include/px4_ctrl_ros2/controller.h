#ifndef __CONTROLLER_H
#define __CONTROLLER_H

#include <quadrotor_msgs/msg/px4ctrl_debug.hpp>
#include <rclcpp/rclcpp.hpp>

#include "input.h"
#include "indi_filter.h"
#include <Eigen/Dense>
#include <max_thrust_estimator/max_thrust_estimator.h>

struct Desired_State_t {
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  Eigen::Vector3d a;
  Eigen::Vector3d j;
  Eigen::Quaterniond q;
  double yaw;
  double yaw_rate;

  Desired_State_t()
  : p(Eigen::Vector3d::Zero()),
    v(Eigen::Vector3d::Zero()),
    a(Eigen::Vector3d::Zero()),
    j(Eigen::Vector3d::Zero()),
    q(Eigen::Quaterniond::Identity()),
    yaw(0.0),
    yaw_rate(0.0) {};

  Desired_State_t(Odom_Data_t& odom)
  : p(odom.p),
    v(Eigen::Vector3d::Zero()),
    a(Eigen::Vector3d::Zero()),
    j(Eigen::Vector3d::Zero()),
    q(odom.q),
    yaw(atan2(2 * (odom.q.x() * odom.q.y() + odom.q.w() * odom.q.z()), odom.q.w() * odom.q.w() + odom.q.x() * odom.q.x() - odom.q.y() * odom.q.y() - odom.q.z() * odom.q.z())),
    yaw_rate(0) {};
};

struct Controller_Output_t {
  Eigen::Quaterniond q;
  Eigen::Vector3d bodyrates;
  double thrust;
};

class LinearControl
{
public:
  LinearControl(Parameter_t&, MaxThrustEstimator& max_thrust_estimator);
  quadrotor_msgs::msg::Px4ctrlDebug calculateControl(const Desired_State_t& des,
                                                     const Odom_Data_t& odom,
                                                     const Imu_Data_t& imu,
                                                     Controller_Output_t& u,
                                                     rclcpp::Clock::SharedPtr clock);
  bool estimateThrustModel(const Eigen::Vector3d& est_a,
                           const Parameter_t& param,
                           rclcpp::Clock::SharedPtr clock);
  void resetThrustMapping(void);
  void resetIndi();
  double fromQuaternion2yaw(Eigen::Quaterniond q);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  Parameter_t param_;
  quadrotor_msgs::msg::Px4ctrlDebug debug_msg_;
  static constexpr double kMinNormalizedCollectiveThrust_ = 3.0;

  IndiFilter indi_;
  int64_t indi_last_ns_{0};
  MaxThrustEstimator& max_thrust_estimator_;
};

#endif