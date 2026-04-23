#include "rrt_planner.h"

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
                       const rclcpp::Logger& logger)
: map_(map),
  logger_(logger)
{
  // Suppress OMPL info/debug/warn output — only errors will be printed
  ompl::msg::setLogLevel(ompl::msg::LOG_ERROR);

  // read parameters
  agent_size_ = params.sys_params.agent_size;
  const auto& pp = params.path_planner_params;
  range_ = pp.rrt_range;
  goal_bias_ = pp.rrt_goal_bias;
  goal_radius_ = pp.rrt_goal_radius;
  resolution_ = pp.rrt_resolution;
  max_solve_time_ = params.tunning_params.timeout_global_planner_ms / 1000.0; // convert ms → s
  safety_margin_ = pp.rrt_safety_margin;
  simplify_path_ = pp.rrt_simplify_path;
  dyna_obs_clearance_radius_ = pp.dyna_obs_clearance_radius; // reuse the existing dynamic obstacle radius
}

// --------------------------------------------------------------------------
// State validity
// --------------------------------------------------------------------------
bool RRTPlanner::isStateValid(const Eigen::Vector3d& pos) const
{
  // // static obstacles — use the inflated occupancy grid
  // if (map_->getInflateOccupancy(pos) != 0)
  //   return false; // 0 = free, anything else = occupied / unknown

  // static obstacles — enforce additional safety margin via signed distance
  if (map_->getDistance(pos) < safety_margin_ + agent_size_ - 1e-3)
    return false;

  // dynamic obstacles - dynamic obs size + agent size + safety margin
  for (const auto& obs : dyna_obstacles_) {
    if ((pos - obs).norm() < dyna_obs_clearance_radius_ - 1e-3)
      return false;
  }

  return true;
}

// --------------------------------------------------------------------------
// Main search
// --------------------------------------------------------------------------
bool RRTPlanner::search(const Eigen::Vector3d& start_pt,
                        const Eigen::Vector3d& end_pt,
                        bool use_rrt_star,
                        std::vector<Eigen::Vector3d>& path,
                        const std::vector<Eigen::Vector3d>& dyna_obstacles,
                        double max_solve_time_override)
{
  path.clear();
  dyna_obstacles_ = dyna_obstacles;
  const double solve_time = (max_solve_time_override > 0.0) ? max_solve_time_override : max_solve_time_;

  // Refresh map bounds (the local map's origin/size changes every update)
  map_->getRegion(origin_, map_size_3d_);

  // Guard: if the map has zero extent (not yet populated), bail out
  if (map_size_3d_.minCoeff() < 1e-6) {
    RCLCPP_WARN(logger_, "[RRTPlanner] Map has zero extent (%.2f, %.2f, %.2f) – skipping planning",
                map_size_3d_.x(), map_size_3d_.y(), map_size_3d_.z());
    return false;
  }

  // Early-out: if the start position is invalid (occupied / unknown / out of
  // bounds) OMPL will throw "no valid initial states" and may cause undefined
  // behaviour.  Return gracefully instead.
  if (!isStateValid(start_pt)) {
    RCLCPP_WARN(logger_, "[RRTPlanner] Start position (%.2f, %.2f, %.2f) is not free – skipping planning",
                start_pt.x(), start_pt.y(), start_pt.z());
    return false;
  }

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

  // collision checker
  ss.setStateValidityChecker(
    [this](const ob::State* state) -> bool {
      const auto* s = state->as<ob::RealVectorStateSpace::StateType>();
      Eigen::Vector3d pos((*s)[0], (*s)[1], (*s)[2]);
      return isStateValid(pos);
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
  ob::PlannerStatus solved = ss.solve(solve_time);

  if (!solved) {
    RCLCPP_WARN(logger_, "[RRTPlanner] %s failed to find a path (%.3fs budget)",
                use_rrt_star ? "RRT*" : "RRT", solve_time);
    return false;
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

  RCLCPP_DEBUG(logger_, "[RRTPlanner] %s found path with %zu waypoints",
               use_rrt_star ? "RRT*" : "RRT", path.size());
  return true;
}
