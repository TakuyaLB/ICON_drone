#include "controller/controller_api.h"
#include "geo_ctrl.h"
#include "lqr.h"
#include "mpc_casadi.h"
#include "pid.h"

Controller::Controller(const utilities::AllParams& params,
                       const std::shared_ptr<VoxelMap> voxel_map_ptr,
                       const std::shared_ptr<DynamicSafetyMargin> dsm_ptr,
                       const rclcpp::Logger& logger)
{
  LQR_ptr_ = std::make_shared<LQR>(params);
  MPCCasadi_ptr_ = std::make_shared<MPCCasadi>(params, voxel_map_ptr, dsm_ptr, logger);
  GeoCtrl_ptr_ = std::make_shared<GeoCtrl>(params);
}

std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector4d>, utilities::SolveStatus>
Controller::getMPCCommand(const Eigen::VectorXd& current_state,
                          const Eigen::VectorXd& ref_state, double safety_margin,
                          double repulsion_weight)
{
  return MPCCasadi_ptr_->getMPCCommand(current_state, ref_state, safety_margin, repulsion_weight);
}

Eigen::VectorXd Controller::getLQRCommand(const Eigen::VectorXd& current_state,
                                          const Eigen::VectorXd& ref_state)
{
  return LQR_ptr_->getLQRCommand(current_state, ref_state);
}

Eigen::VectorXd Controller::getGeoCommand(const Eigen::VectorXd& current_state,
                                           const Eigen::VectorXd& ref_state)
{
  return GeoCtrl_ptr_->getCommand(current_state, ref_state);
}

// Eigen::VectorXd Controller::getPIDCommand(
//   const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state)
// {
//   return PID_ptr_->getPIDCommand(current_state, ref_state);
// }