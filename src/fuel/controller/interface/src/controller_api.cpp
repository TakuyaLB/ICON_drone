#include "controller/controller_api.h"
#include "geo_ctrl.h"
#include "lqr.h"
#include "mpc_casadi.h"
#include "pid.h"
#include "utilities/common_functions.h"
#include <algorithm>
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
  total_budget_ms_(params.tunning_params.timeout_controller_total_ms)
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
  const auto t_start = std::chrono::steady_clock::now();
  auto [cmd, predicted, result] =
    MPCCasadi_ptr_->getMPCCommand(current_state, ref_state, safety_margin, repulsion_weight);
  const double total_ms =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count() * 1000.0;

  const double build_ms = MPCCasadi_ptr_->lastBuildMs();
  const double prep_ms = MPCCasadi_ptr_->lastPrepMs();
  const double solve_ms = MPCCasadi_ptr_->lastSolveMs();
  const double post_ms = total_ms - build_ms - prep_ms - solve_ms;
  const bool total_over = total_ms > total_budget_ms_;
  const bool solve_over = solve_ms > timeout_ms_ || result == utilities::PlanResult::Timeout;

  const int iters = MPCCasadi_ptr_->lastIterCount();

  // accumulate every cycle, not just the ones that get logged
  timing_samples_++;
  sum_total_ms_ += total_ms;
  sum_build_ms_ += build_ms;
  sum_prep_ms_ += prep_ms;
  sum_solve_ms_ += solve_ms;
  sum_post_ms_ += post_ms;
  if (iters >= 0) {
    iter_samples_++;
    sum_iters_ += static_cast<unsigned long long>(iters);
    max_iters_ = std::max(max_iters_, iters);
  }
  const double n = static_cast<double>(timing_samples_);
  const double avg_iters = iter_samples_ > 0 ? static_cast<double>(sum_iters_) / static_cast<double>(iter_samples_) : -1.0;

  RCLCPP_DEBUG_THROTTLE(logger_, *clock_, log_throttle_ms_,
                        "[Controller] Debug: mpc | total %.1f/%.1f | build %.1f, prep %.2f, "
                        "solve %.1f/%.1f, post %.2f | %d iters",
                        total_ms, total_budget_ms_, build_ms, prep_ms, solve_ms, timeout_ms_, post_ms, iters);
  RCLCPP_DEBUG_THROTTLE(logger_, *clock_, log_throttle_ms_,
                        "[Controller] Debug: mpc avg over %llu | total %.2f | build %.2f, "
                        "prep %.2f, solve %.2f, post %.2f | iters %.1f avg, %d max",
                        timing_samples_, sum_total_ms_ / n, sum_build_ms_ / n, sum_prep_ms_ / n,
                        sum_solve_ms_ / n, sum_post_ms_ / n, avg_iters, max_iters_);

  if (result != utilities::PlanResult::Success || total_over || solve_over) {
    const char* reason;
    if (solve_over && total_over)
      reason = "solve+total timeout";
    else if (total_over)
      reason = "total timeout";
    else if (solve_over)
      reason = "solve timeout";
    else if (result == utilities::PlanResult::InternalError)
      reason = MPCCasadi_ptr_->lastStatus().c_str();
    else
      reason = utilities::toString(result);

    RCLCPP_WARN_THROTTLE(logger_, *clock_, log_throttle_ms_,
                         "[Controller] FAIL: mpc %s | %s, %d iters, %s | total %.1f/%.1f | build %.1f, prep %.2f, "
                         "solve %.1f/%.1f, post %.2f",
                         reason, MPCCasadi_ptr_->lastStatus().c_str(), MPCCasadi_ptr_->lastIterCount(),
                         result == utilities::PlanResult::Success ? "cmd used" : "HOVER",
                         total_ms, total_budget_ms_, build_ms, prep_ms, solve_ms,
                         timeout_ms_, post_ms);
  }
  return {cmd, predicted, result == utilities::PlanResult::Success, total_ms};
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