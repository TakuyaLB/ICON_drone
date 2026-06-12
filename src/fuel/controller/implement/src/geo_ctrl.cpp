#include "geo_ctrl.h"
#include <cmath>

GeoCtrl::GeoCtrl(const utilities::AllParams& params)
: mass_(params.sys_params.agent_mass),
  g_(params.sys_params.g),
  kx_(params.geo_ctrl_params.kx),
  kv_(params.geo_ctrl_params.kv),
  kR_(params.geo_ctrl_params.kR)
{
}

Eigen::VectorXd GeoCtrl::getCommand(const Eigen::VectorXd& current_state,
                                    const Eigen::VectorXd& ref_state) const
{
  // ── Extract state ──────────────────────────────────────────────────────────
  const Eigen::Vector3d pos = current_state.head<3>();
  const Eigen::Vector3d vel = current_state.segment<3>(3);
  const double roll = current_state(6);
  const double pitch = current_state(7);
  const double yaw = current_state(8);

  const Eigen::Vector3d des_pos = ref_state.head<3>();
  const double des_yaw = ref_state(8);

  // ── Outer loop: PD force + gravity (ported from SO3Control) ───────────────
  const Eigen::Vector3d f_pd = kx_.asDiagonal() * (des_pos - pos) + kv_.asDiagonal() * (-vel); // des_vel = 0 for hover
  const double mg = mass_ * g_;
  Eigen::Vector3d force = f_pd + mg * Eigen::Vector3d::UnitZ();

  // Prevent downward thrust (equivalent to SO3Control angle limiter at 90°):
  // if the combined force would point below horizontal, scale down the PD term
  // so that the total force is exactly horizontal (zero net z from PD).
  // Condition: force.z() = f_pd.z() + mg < 0  →  f_pd.z() < -mg
  if (force.z() < 0.0) {
    // SO3Control quadratic solution with c = cos(90°) = 0:
    //   s = -mg / f_pd(2)   (f_pd.z() is negative here, so s > 0)
    const double s = -mg / f_pd(2);
    force = s * f_pd + mg * Eigen::Vector3d::UnitZ(); // force.z() = s*f_pd(2)+mg = 0
  }

  // ── Desired attitude: align body-z with force, body-x with desired yaw ────
  const Eigen::Vector3d b3c = force.norm() > 1e-6 ? force.normalized()
                                                  : Eigen::Vector3d::UnitZ();
  const Eigen::Vector3d b1d(std::cos(des_yaw), std::sin(des_yaw), 0.0);
  const Eigen::Vector3d b2c = b3c.cross(b1d).normalized();
  const Eigen::Vector3d b1c = b2c.cross(b3c).normalized();
  Eigen::Matrix3d R_des;
  R_des << b1c, b2c, b3c;

  // ── Current rotation from RPY (ZYX / ENU-FLU convention) ─────────────────
  const Eigen::Matrix3d R_cur =
    (Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
     Eigen::AngleAxisd(pitch, Eigen::Vector3d::UnitY()) *
     Eigen::AngleAxisd(roll, Eigen::Vector3d::UnitX()))
      .toRotationMatrix();

  // ── Attitude error on SO(3) (Lee et al. 2010, Eq. 9) ─────────────────────
  // e_R = 0.5 * vee(R_des^T R_cur - R_cur^T R_des)
  // vee of skew-sym S: [S(2,1), S(0,2), S(1,0)]
  const Eigen::Matrix3d e_R_mat =
    0.5 * (R_des.transpose() * R_cur - R_cur.transpose() * R_des);
  const Eigen::Vector3d e_R(e_R_mat(2, 1), e_R_mat(0, 2), e_R_mat(1, 0));

  // ── Body-rate command (P control on attitude error) ───────────────────────
  // PX4's rate controller provides the inner-loop damping.
  const Eigen::Vector3d omega = -(kR_.asDiagonal() * e_R);

  // ── Thrust deviation (matches LQR / px4_command_node convention) ──────────
  // px4_command_node: T_normalized = (thrust_deviation + mass*g) / max_thrust
  // So thrust_deviation = force.norm() - mass*g
  const double thrust_deviation = force.norm() - mg;

  Eigen::VectorXd cmd(4);
  cmd << thrust_deviation, omega(0), omega(1), omega(2);
  return cmd;
}
