#include "rrt_planner.h"

#include <algorithm>
#include <ompl/base/SpaceInformation.h>
#include <ompl/base/objectives/PathLengthOptimizationObjective.h>
#include <ompl/base/spaces/RealVectorStateSpace.h>
#include <ompl/geometric/SimpleSetup.h>
#include <ompl/geometric/planners/rrt/RRT.h>
#include <ompl/geometric/planners/rrt/RRTstar.h>
#include <ompl/util/Console.h>

namespace ob = ompl::base;
namespace og = ompl::geometric;

RRTPlanner::RRTPlanner(const utilities::AllParams& params,
                       const std::shared_ptr<VoxelMap> map,
                       const rclcpp::Logger& logger,
                       const rclcpp::Clock::SharedPtr& clock)
: map_(map),
  logger_(logger),
  clock_(clock)
{
  // Suppress OMPL info/debug/warn output — only errors will be printed
  ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);

  // read parameters
  agent_size_ = params.sys_params.agent_size;
  const auto& pp = params.path_planner_params;
  range_ = pp.rrt_range;
  goal_bias_ = pp.rrt_goal_bias;
  goal_radius_ = pp.path_planner_goal_tolerance;
  resolution_ = pp.rrt_resolution;
  max_solve_time_ = params.tunning_params.timeout_global_planner_ms / 1000.0; // convert ms → s
  safety_margin_ = params.sys_params.escape_margin;
  margin_gap_ = params.MPC_params.MPC_safety_margin_gap; // shared with the MPC so both relax from the same slack
  simplify_path_ = pp.rrt_simplify_path;
  dyna_obs_clearance_radius_ = pp.dyna_obs_clearance_radius; // reuse the existing dynamic obstacle radius
  log_throttle_ms_ = 1000.0 / params.tunning_params.ctrl_freq;
}

// --------------------------------------------------------------------------
// Main search
// --------------------------------------------------------------------------
utilities::PlanResult RRTPlanner::search(const Eigen::Vector3d& start_pt,
                                         const Eigen::Vector3d& end_pt,
                                         bool use_rrt_star,
                                         std::vector<Eigen::Vector3d>& path,
                                         const std::vector<Eigen::Vector3d>& dyna_obstacles,
                                         double max_solve_time_override,
                                         double margin_override)
{
  path.clear();
  dyna_obstacles_ = dyna_obstacles;
  const double solve_time = (max_solve_time_override > 0.0) ? max_solve_time_override : max_solve_time_;
  const double margin = (margin_override >= 0.0) ? margin_override : safety_margin_;

  // Refresh map bounds (the local map's origin/size changes every update)
  map_->getRegion(origin_, map_size_3d_);

  // ---- state space ----
  auto space = std::make_shared<ob::RealVectorStateSpace>(3);
  ob::RealVectorBounds bounds(3);
  for (int d = 0; d < 3; ++d) {
    bounds.setLow(d, origin_(d));
    bounds.setHigh(d, origin_(d) + map_size_3d_(d));
  }
  space->setBounds(bounds);

  // ---- simple setup ----
  og::SimpleSetup ss(space);

  // Collision checker with the margin ramped in from the start state.
  const double clearance_at_start = map_->getDistance(start_pt);
  ss.setStateValidityChecker(
    [this, margin, start_pt, clearance_at_start](const ob::State* state) -> bool {
      const auto* s = state->as<ob::RealVectorStateSpace::StateType>();
      Eigen::Vector3d pos((*s)[0], (*s)[1], (*s)[2]);
      const double travelled = (pos - start_pt).norm();
      const double required = std::min(margin, std::max(clearance_at_start - margin_gap_, travelled));
      return map_->isClear(pos, required, dyna_obstacles_, std::min(dyna_obs_clearance_radius_, required));
    });

  ss.getSpaceInformation()->setStateValidityCheckingResolution(
    resolution_ / space->getMaximumExtent());

  // ---- start / goal ----
  ob::ScopedState<> start(space);
  start[0] = start_pt[0];
  start[1] = start_pt[1];
  start[2] = start_pt[2];

  ob::ScopedState<> goal(space);
  goal[0] = end_pt[0];
  goal[1] = end_pt[1];
  goal[2] = end_pt[2];

  ss.setStartAndGoalStates(start, goal, goal_radius_);

  // ---- planner selection ----
  if (use_rrt_star) {
    auto planner = std::make_shared<og::RRTstar>(ss.getSpaceInformation());
    planner->setRange(range_);
    planner->setGoalBias(goal_bias_);
    ss.setPlanner(planner);

    // path-length optimisation objective (makes RRT* actually optimise)
    auto objective = std::make_shared<ob::PathLengthOptimizationObjective>(
      ss.getSpaceInformation());
    ss.getProblemDefinition()->setOptimizationObjective(objective);
  } else {
    auto planner = std::make_shared<og::RRT>(ss.getSpaceInformation());
    planner->setRange(range_);
    planner->setGoalBias(goal_bias_);
    ss.setPlanner(planner);
  }

  // ---- solve ----
  const auto status = static_cast<ob::PlannerStatus::StatusType>(ss.solve(solve_time));

  switch (status) {
  case ob::PlannerStatus::EXACT_SOLUTION:
    break; // reaches the goal — continue to path extraction below

  case ob::PlannerStatus::APPROXIMATE_SOLUTION:
    // The budget ran out before the tree connected to the goal.
    return utilities::PlanResult::Timeout;

  case ob::PlannerStatus::INFEASIBLE:
    return utilities::PlanResult::Unreachable;

  case ob::PlannerStatus::INVALID_GOAL:
    return utilities::PlanResult::InvalidGoal;

  case ob::PlannerStatus::INVALID_START:
    return utilities::PlanResult::InvalidStart;

  case ob::PlannerStatus::TIMEOUT:
    return utilities::PlanResult::Timeout;

  default: // UNKNOWN, UNRECOGNIZED_GOAL_TYPE, CRASH, ABORT
    return utilities::PlanResult::InternalError;
  }

  // optional path simplification (shortcutting + smoothing)
  if (simplify_path_)
    ss.simplifySolution();

  // Interpolate the path to map-resolution density.
  {
    og::PathGeometric& mutable_path = ss.getSolutionPath();
    double path_len = mutable_path.length();
    double map_res = map_->map_params_.resolution_;
    int n_states = std::max(2, static_cast<int>(std::ceil(path_len / map_res)) + 1);
    mutable_path.interpolate(n_states);
  }

  const og::PathGeometric& ompl_path = ss.getSolutionPath();

  // convert to Eigen
  path.reserve(ompl_path.getStateCount());
  for (size_t i = 0; i < ompl_path.getStateCount(); ++i) {
    const auto* s = ompl_path.getState(i)->as<ob::RealVectorStateSpace::StateType>();
    path.emplace_back((*s)[0], (*s)[1], (*s)[2]);
  }

  // OMPL sometimes returns goal→start; ensure start→goal order
  if (path.size() > 1) {
    if ((path.front() - end_pt).norm() < (path.front() - start_pt).norm())
      std::reverse(path.begin(), path.end());
  }

  // Finish AT the goal, not near it.
  if (!path.empty() && (path.back() - end_pt).norm() > 1e-6) {
    const Eigen::Vector3d from = path.back();
    const Eigen::Vector3d seg = end_pt - from;
    const int n = std::max(1, static_cast<int>(std::ceil(seg.norm() / resolution_)));
    bool clear = true;
    for (int k = 1; k <= n && clear; ++k)
      clear = map_->isClear(from + (static_cast<double>(k) / n) * seg, margin,
                            dyna_obstacles_, dyna_obs_clearance_radius_);
    if (clear) path.push_back(end_pt);
  }

  return utilities::PlanResult::Success;
}
