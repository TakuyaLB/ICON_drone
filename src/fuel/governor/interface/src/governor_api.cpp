#include "governor/governor_api.h"
#include "erg.h"
#include "pathfg.h"
#include "utilities/common_functions.h"
#include <chrono>
#include <iostream>

Governor::Governor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr,
                   const std::shared_ptr<DynamicSafetyMargin> dsm_ptr, const rclcpp::Logger& logger,
                   const rclcpp::Clock::SharedPtr& clock)
: logger_(logger),
  clock_(clock),
  log_throttle_ms_(1000.0 / params.tunning_params.ctrl_freq),
  timeout_ms_(params.tunning_params.timeout_governor_ms)
{
  pathFG_ptr_ = std::make_shared<PathFG>(params, voxel_map_ptr, dsm_ptr, logger);
}

std::tuple<utilities::PlanResult, double, Eigen::VectorXd, double> Governor::getGovernorRef(const std::vector<Eigen::VectorXd>& path, const Eigen::VectorXd& current_state, double prior_s, const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  const auto solve_start = std::chrono::steady_clock::now();
  auto [result, s, ref_state] = pathFG_ptr_->computePathFGRef(path, current_state, prior_s, dyna_obstacles);
  const double elapsed_ms =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - solve_start).count() * 1000.0;

  if (result != utilities::PlanResult::Success)
    RCLCPP_WARN_THROTTLE(logger_, *clock_, log_throttle_ms_,
                         "[Governor] FAIL: %s | %.1f/%.1f ms, using last valid reference", utilities::toString(result), elapsed_ms, timeout_ms_);
  return {result, s, ref_state, elapsed_ms};
}