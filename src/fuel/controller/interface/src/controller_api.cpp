#include "controller/controller_api.h"
#include "lqr.h"
#include "mpc_casadi.h"
#include "pid.h"

Controller::Controller(const utilities::AllParams& params,
                       const std::shared_ptr<VoxelMap> voxel_map_ptr,
                       const rclcpp::Logger& logger)
{
  // MPC_ptr_ = std::make_shared<MPC>(params, voxel_map_ptr);
  LQR_ptr_ = std::make_shared<LQR>(params);
  std::shared_ptr<DynamicSafetyMargin> DSM_ptr =
    std::make_shared<DynamicSafetyMargin>(params, voxel_map_ptr, logger);
  MPCCasadi_ptr_ = std::make_shared<MPCCasadi>(params, voxel_map_ptr, DSM_ptr, logger);
  // PID_ptr_ = std::make_shared<PID>(1.0, 0.1); // TODO tune the PD gains
}

std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector3d>, bool>
Controller::getMPCCommand(const Eigen::VectorXd& current_state,
                          const Eigen::VectorXd& ref_state)
{
  // normalize yaw to [-pi, pi]
  Eigen::VectorXd ref_state_normalized = ref_state;
  while (ref_state_normalized(8) < -M_PI)
    ref_state_normalized(8) += 2 * M_PI;
  while (ref_state_normalized(8) > M_PI)
    ref_state_normalized(8) -= 2 * M_PI;
  return MPCCasadi_ptr_->getMPCCommand(current_state, ref_state_normalized);
}

Eigen::VectorXd Controller::getLQRCommand(const Eigen::VectorXd& current_state,
                                          const Eigen::VectorXd& ref_state)
{
  return LQR_ptr_->getLQRCommand(current_state, ref_state);
}

// Eigen::VectorXd Controller::getPIDCommand(
//   const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state)
// {
//   return PID_ptr_->getPIDCommand(current_state, ref_state);
// }