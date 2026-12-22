#include "px4_ctrl_ros2/controller.h"
#include <iostream>

using namespace std;

double LinearControl::fromQuaternion2yaw(Eigen::Quaterniond q)
{
  double yaw = atan2(2 * (q.x() * q.y() + q.w() * q.z()), q.w() * q.w() + q.x() * q.x() - q.y() * q.y() - q.z() * q.z());
  return yaw;
}

LinearControl::LinearControl(Parameter_t& param, MaxThrustEstimator& max_thrust_estimator)
: param_(param), max_thrust_estimator_(max_thrust_estimator)
{
}

quadrotor_msgs::msg::Px4ctrlDebug
LinearControl::calculateControl(const Desired_State_t& des,
                                const Odom_Data_t& odom,
                                const Imu_Data_t& imu,
                                Controller_Output_t& u,
                                rclcpp::Clock::SharedPtr clock)
{
  Eigen::Vector3d des_acc(0.0, 0.0, 0.0);
  Eigen::Vector3d Kp, Kv;
  Kp << param_.gain.Kp0, param_.gain.Kp1, param_.gain.Kp2;
  Kv << param_.gain.Kv0, param_.gain.Kv1, param_.gain.Kv2;
  des_acc = des.a + Kv.asDiagonal() * (des.v - odom.v) + Kp.asDiagonal() * (des.p - odom.p);
  des_acc += Eigen::Vector3d(0, 0, param_.gra);

  if (param_.indi_enabled) {
    const auto now = clock->now().nanoseconds();
    const double dt = indi_last_ns_ ? (now-indi_last_ns_) * 1e-9 : .01;
    indi_last_ns_ = now;
    const Eigen::Vector3d measured = odom.q * imu.a;
    auto value = indi_.update({des_acc.x(),des_acc.y(),des_acc.z()},
                              {measured.x(),measured.y(),measured.z()}, dt, param_.gra);
    des_acc = Eigen::Vector3d(value[0],value[1],value[2]);
  }
  u.thrust = max_thrust_estimator_.computeThrottle(des_acc(2));
  double roll, pitch, yaw_imu;
  double yaw_odom = fromQuaternion2yaw(odom.q);
  double sin = std::sin(yaw_odom);
  double cos = std::cos(yaw_odom);
  roll = (des_acc(0) * sin - des_acc(1) * cos) / param_.gra;
  pitch = (des_acc(0) * cos + des_acc(1) * sin) / param_.gra;
  yaw_imu = fromQuaternion2yaw(imu.q);

  Eigen::Quaterniond q = Eigen::AngleAxisd(des.yaw, Eigen::Vector3d::UnitZ()) * Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) * Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX());
  u.q = imu.q * odom.q.inverse() * q;

  debug_msg_.des_v_x = des.v(0);
  debug_msg_.des_v_y = des.v(1);
  debug_msg_.des_v_z = des.v(2);

  debug_msg_.des_a_x = des_acc(0);
  debug_msg_.des_a_y = des_acc(1);
  debug_msg_.des_a_z = des_acc(2);

  debug_msg_.des_q_x = u.q.x();
  debug_msg_.des_q_y = u.q.y();
  debug_msg_.des_q_z = u.q.z();
  debug_msg_.des_q_w = u.q.w();

  debug_msg_.des_thr = u.thrust;

  max_thrust_estimator_.recordSentThrottle(clock->now().nanoseconds(), u.thrust);
  return debug_msg_;
}

bool LinearControl::estimateThrustModel(
  const Eigen::Vector3d& est_a,
  const Parameter_t& param,
  rclcpp::Clock::SharedPtr clock)
{
  (void)param;
  return max_thrust_estimator_.update(clock->now().nanoseconds(), est_a(2));
}

void LinearControl::resetIndi()
{
  indi_.reset();
  indi_last_ns_ = 0;
}

void LinearControl::resetThrustMapping(void)
{
  resetIndi();
  max_thrust_estimator_.reset();
}