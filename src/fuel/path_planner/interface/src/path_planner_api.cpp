#include "astar.h"
#include "potential_field.h"
#include "rrt_planner.h"
#include "utilities/common_functions.h"
#include <iostream>
#include <path_planner/path_planner_api.h>

// for the path planner functions, need to see how we are going to pass in the map

PathPlanner::PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger, const rclcpp::Clock::SharedPtr& clock, double max_solve_time_ms, const std::string& name)
: map_(map), logger_(logger), clock_(clock), name_(name), max_solve_time_ms_(max_solve_time_ms)
{
  params_ = params;
  astar_ptr_ = std::make_shared<Astar>(params, map, logger, clock);
  RCLCPP_INFO(logger, "[PathPlanner/%s] Astar initialized", name_.c_str());
  rrt_planner_ptr_ = std::make_shared<RRTPlanner>(params, map, logger, clock);
  RCLCPP_INFO(logger, "[PathPlanner/%s] RRTPlanner (RRT / RRT*) initialized", name_.c_str());
  potential_field_ptr_ = std::make_shared<PotentialField>(map, logger, params, clock);
  RCLCPP_INFO(logger, "[PathPlanner/%s] PotentialField initialized", name_.c_str());
  log_throttle_ms_ = 1000.0 / params.tunning_params.ctrl_freq;
  safety_margin_ = params.sys_params.escape_margin; // agent_size folded into obstacles_inflation
  dyna_obs_clearance_radius_ = params.path_planner_params.dyna_obs_clearance_radius;
}

utilities::PlanResult PathPlanner::getPath(const std::string& choice,
                                           const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                                           std::vector<Eigen::Vector3d>& path,
                                           const std::vector<Eigen::Vector3d>& dyna_obstacles,
                                           double margin_override)
{
  const auto solve_start = std::chrono::steady_clock::now();
  const utilities::PlanResult result =
    planInternal(choice, start_pt, end_pt, path, dyna_obstacles, margin_override);
  const double elapsed_ms =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - solve_start).count() * 1000.0;

  if (result == utilities::PlanResult::Success)
    return result;

  path.clear();

  if (result == utilities::PlanResult::MapNotReady) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, log_throttle_ms_,
                         "[PathPlanner/%s] %s: %s", name_.c_str(), choice.c_str(), utilities::toString(result));
    return result;
  }

  const auto now = std::chrono::steady_clock::now();
  if (std::chrono::duration<double, std::milli>(now - last_fail_log_time_).count() >= log_throttle_ms_) {
    last_fail_log_time_ = now;
    RCLCPP_WARN(logger_,
                "[PathPlanner/%s] FAIL: %s %s | %.1f/%.1f ms | start (%.2f, %.2f, %.2f) → goal (%.2f, %.2f, %.2f)",
                name_.c_str(), choice.c_str(), utilities::toString(result), elapsed_ms, max_solve_time_ms_,
                start_pt.x(), start_pt.y(), start_pt.z(),
                end_pt.x(), end_pt.y(), end_pt.z());
  }
  return result;
}

utilities::PlanResult PathPlanner::planInternal(const std::string& choice,
                                                const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt,
                                                std::vector<Eigen::Vector3d>& path,
                                                const std::vector<Eigen::Vector3d>& dyna_obstacles,
                                                double margin_override)
{
  path.clear();

  const double margin = (margin_override >= 0.0) ? margin_override : safety_margin_;

  Eigen::Vector3d origin, map_size;
  map_->getRegion(origin, map_size);
  if (map_size.minCoeff() < 1e-6) return utilities::PlanResult::MapNotReady;
  if (!map_->isClear(end_pt, margin, dyna_obstacles, dyna_obs_clearance_radius_))
    return utilities::PlanResult::InvalidGoal;

  // ---- dispatch ----
  const double max_solve_time = max_solve_time_ms_ / 1000.0; // convert ms to seconds

  if (choice == "astar")
    return astar_ptr_->search(start_pt, end_pt, dyna_obstacles, path, margin_override);

  if (choice == "potential_field")
    return potential_field_ptr_->calcNavField(start_pt, end_pt, path);

  if (choice != "rrt" && choice != "rrt_star")
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, log_throttle_ms_,
                          "[PathPlanner/%s] Unknown path_planner_choice: %s, falling back to RRT",
                          name_.c_str(), choice.c_str());

  return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/choice == "rrt_star",
                                  path, dyna_obstacles, max_solve_time, margin_override);
}

utilities::PlanResult PathPlanner::findEscapePath(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& goal_hint,
                                                  double stop_at_clearance, std::vector<Eigen::Vector3d>& path,
                                                  const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  path.clear();

  Eigen::Vector3d origin, map_size;
  map_->getRegion(origin, map_size);
  if (map_size.minCoeff() < 1e-6) return utilities::PlanResult::MapNotReady;

  // goal_hint is a heuristic direction, not a destination
  return astar_ptr_->search(start_pt, goal_hint, dyna_obstacles, path,
                            /*margin_override=*/0.0, stop_at_clearance);
}

int PathPlanner::getInflateOccupancy(const Eigen::Vector3d& pos)
{
  return map_->getInflateOccupancy(pos);
}

// namespace