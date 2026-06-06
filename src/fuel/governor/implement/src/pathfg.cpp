#include "pathfg.h"
#include <iostream>

PathFG::PathFG(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr,
               const std::shared_ptr<DynamicSafetyMargin> dsm_ptr, const rclcpp::Logger& logger)
: interpolation_factor_(params.governor_params.interpolation_factor),
  max_iter_PathFG_(params.governor_params.max_iter_PathFG),
  voxel_map_ptr_(voxel_map_ptr),
  lower_dsm_bound_PathFG_(params.governor_params.lower_dsm_bound_PathFG),
  upper_dsm_bound_PathFG_(params.governor_params.upper_dsm_bound_PathFG),
  timeout_ms_(params.tunning_params.timeout_governor_ms),
  dsm_ptr_(dsm_ptr),
  logger_(logger)
{
}

std::tuple<utilities::SolveStatus, double, Eigen::VectorXd> PathFG::computePathFGRef(const std::vector<Eigen::VectorXd>& path, const Eigen::VectorXd& current_state, const double prior_s, const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  double path_size = static_cast<double>(path.size());
  VectorXd ref_state = getRefState(path, path_size - 1); // the equilibrium state (position + yaw )at the reference

  // if the auxiliary reference is already the end of the path
  if (path_size - 1 - prior_s < 1e-2)
    return {utilities::SolveStatus::SUCCESS, prior_s, ref_state};

  // if the end of the path is already feasible
  double DSM_val = dsm_ptr_->getDSM(current_state, ref_state, dyna_obstacles);
  int dsm_feasibility = checkDSMFeasibility(DSM_val);

  if (dsm_feasibility == 0 || dsm_feasibility == 1)
    return {utilities::SolveStatus::SUCCESS, path_size - 1, ref_state};

  // interpolate the path to find a feasible auxiliary reference
  double lower_s = prior_s;
  double upper_s = path_size - 1;
  double s = upper_s;
  int iter = 0;

  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(static_cast<int64_t>(timeout_ms_));

  // bisection method
  while (dsm_feasibility != 0 && iter < max_iter_PathFG_) {
    if (std::chrono::steady_clock::now() >= deadline) {
      ref_state = getRefState(path, prior_s);
      return {utilities::SolveStatus::TIMEOUT, prior_s, ref_state};
    }

    if (dsm_feasibility == -1)
      upper_s = s;
    else
      lower_s = s;
    s = lower_s + interpolation_factor_ * (upper_s - lower_s);
    ref_state = getRefState(path, s);
    DSM_val = dsm_ptr_->getDSM(current_state, ref_state, dyna_obstacles);
    dsm_feasibility = checkDSMFeasibility(DSM_val);
    iter++;
  }

  return {utilities::SolveStatus::SUCCESS, s, ref_state};
}

int PathFG::checkDSMFeasibility(double DSM_val) const
{
  if (DSM_val < lower_dsm_bound_PathFG_)
    return -1;
  else if (DSM_val > upper_dsm_bound_PathFG_)
    return 1;
  else
    return 0;
}

Eigen::VectorXd PathFG::getRefState(const std::vector<Eigen::VectorXd>& path, const double s)
{
  const double s_clamped = std::max(0.0, std::min(s, static_cast<double>(path.size() - 1)));
  size_t lower_idx = static_cast<size_t>(std::floor(s_clamped));
  size_t upper_idx = static_cast<size_t>(std::ceil(s_clamped));

  // TODO double check path index, make sure it's using the currect point (matlab vector starts from 1)
  Eigen::VectorXd vector_delta = path[upper_idx] - path[lower_idx];
  Eigen::VectorXd interpolated = path[lower_idx] + (s - lower_idx) * vector_delta;

  return interpolated;
}
