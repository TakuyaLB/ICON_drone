#include "controller/controller_api.h"
#include "geo_ctrl.h"
#include "lqr.h"
#include "mpc_casadi.h"
#include "pid.h"
#include "utilities/common_functions.h"
#include <chrono>

Controller::Controller(const utilities::AllParams& params,
                       const std::shared_ptr<VoxelMap> voxel_map_ptr,
                       const std::shared_ptr<DynamicSafetyMargin> dsm_ptr,
                       const rclcpp::Logger& logger,
                       const rclcpp::Clock::SharedPtr& clock)
: logger_(logger),
  clock_(clock),
  log_throttle_ms_(1000.0 / params.tunning_params.ctrl_freq),
  timeout_ms_(params.tunning_params.timeout_controller_ms),
  build_budget_ms_(params.tunning_params.timeout_controller_build_ms)
{
  LQR_ptr_ = std::make_shared<LQR>(params);
  MPCCasadi_ptr_ = std::make_shared<MPCCasadi>(params, voxel_map_ptr, dsm_ptr, logger);
  GeoCtrl_ptr_ = std::make_shared<GeoCtrl>(params);
}

std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector4d>, bool, double>
Controller::getMPCCommand(const Eigen::VectorXd& current_state,
                          const Eigen::VectorXd& ref_state, double safety_margin,
                          double repulsion_weight)
{
  auto [cmd, predicted, result] =
    MPCCasadi_ptr_->getMPCCommand(current_state, ref_state, safety_margin, repulsion_weight);

  const double build_ms = MPCCasadi_ptr_->lastBuildMs();
  const double ipopt_ms = MPCCasadi_ptr_->lastSolveMs();
  const bool build_over = build_ms > build_budget_ms_;
  const bool ipopt_over = ipopt_ms > timeout_ms_;

  // if (result != utilities::PlanResult::Success || build_over || ipopt_over) // also check for build timeout
  if (result != utilities::PlanResult::Success || ipopt_over) {
    const bool solve_over = ipopt_over || result == utilities::PlanResult::Timeout;

    const char* reason;
    if (result == utilities::PlanResult::InternalError && !solve_over)
      reason = MPCCasadi_ptr_->lastStatus().c_str();
    else if (result != utilities::PlanResult::Success && !solve_over)
      reason = utilities::toString(result);
    else if (solve_over && build_over)
      reason = "build+ipopt timeout";
    else if (solve_over)
      reason = "ipopt timeout";
    else if (build_over)
      reason = "build timeout";
    RCLCPP_WARN_THROTTLE(logger_, *clock_, log_throttle_ms_,
                         "[Controller] FAIL: mpc %s | build %.1f/%.1f, ipopt %.1f/%.1f",
                         reason, build_ms, build_budget_ms_, ipopt_ms, timeout_ms_);
  }
  return {cmd, predicted, result == utilities::PlanResult::Success, build_ms + ipopt_ms};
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