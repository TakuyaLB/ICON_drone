#include "lqr.h"

LQR::LQR(const utilities::AllParams& params)
: K_(params.MPC_params.K_matrices),
  equilib_yaw_interval_(params.sys_params.equilib_yaw_interval)
{
}

Eigen::VectorXd LQR::getLQRCommand(const Eigen::VectorXd& current_state,
                                   const Eigen::VectorXd& ref_state)
{
  size_t idx = yawToIdx(current_state[8]);
  Eigen::VectorXd ctrl_input = -K_[idx] * (current_state - ref_state);
  return ctrl_input;
}

// outputs an index into K_matrices_ based on the yaw angle
size_t LQR::yawToIdx(double yaw)
{
  if (yaw < 0) yaw += 2 * M_PI; // normalize the yaw to the range [0, 2pi]
  size_t idx = std::lround(yaw / equilib_yaw_interval_);
  if (idx == K_.size()) idx = 0; // in case yaw is near 2pi and was rounded up
  return idx;
}