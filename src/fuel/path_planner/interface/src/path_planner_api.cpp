#include "astar.h"
#include "potential_field.h"
#include "rrt_planner.h"
#include "utilities/common_functions.h"
#include <iostream>
#include <path_planner/path_planner_api.h>

// for the path planner functions, need to see how we are going to pass in the map

PathPlanner::PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger, const rclcpp::Clock::SharedPtr& clock, double max_solve_time_ms)
: map_(map), logger_(logger), clock_(clock), max_solve_time_ms_(max_solve_time_ms)
{
  params_ = params;
  astar_ptr_ = std::make_shared<Astar>(params, map, logger, clock);
  RCLCPP_INFO(logger, "Astar initialized");
  rrt_planner_ptr_ = std::make_shared<RRTPlanner>(params, map, logger, clock);
  RCLCPP_INFO(logger, "RRTPlanner (RRT / RRT*) initialized");
  potential_field_ptr_ = std::make_shared<PotentialField>(map, logger, params, clock);
  RCLCPP_INFO(logger, "PotentialField initialized");
  log_throttle_ms_ = 1000.0 / params.tunning_params.ctrl_freq;
  safety_margin_ = params.sys_params.static_safety_margin; // agent_size folded into obstacles_inflation
  dyna_obs_clearance_radius_ = params.path_planner_params.dyna_obs_clearance_radius;
}

utilities::PlanResult PathPlanner::getPath(const std::string& choice,
                                           const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                                           std::vector<Eigen::Vector3d>& path,
                                           const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  const auto solve_start = std::chrono::steady_clock::now();
  const utilities::PlanResult result =
    planInternal(choice, start_pt, end_pt, path, dyna_obstacles);
  const double elapsed_ms =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - solve_start).count() * 1000.0;

  if (result == utilities::PlanResult::Success)
    return result;

  path.clear();

  if (result == utilities::PlanResult::MapNotReady) {
    RCLCPP_INFO_THROTTLE(logger_, *clock_, log_throttle_ms_,
                         "[PathPlanner] %s: %s", choice.c_str(), utilities::toString(result));
    return result;
  }

  RCLCPP_WARN_THROTTLE(logger_, *clock_, log_throttle_ms_,
                       "[PathPlanner] FAIL: %s %s | %.1f/%.1f ms | start (%.2f, %.2f, %.2f) → goal (%.2f, %.2f, %.2f)",
                       choice.c_str(), utilities::toString(result), elapsed_ms, max_solve_time_ms_,
                       start_pt.x(), start_pt.y(), start_pt.z(),
                       end_pt.x(), end_pt.y(), end_pt.z());
  return result;
}

utilities::PlanResult PathPlanner::planInternal(const std::string& choice,
                                                const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt,
                                                std::vector<Eigen::Vector3d>& path,
                                                const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  path.clear();

  Eigen::Vector3d origin, map_size;
  map_->getRegion(origin, map_size);
  if (map_size.minCoeff() < 1e-6) return utilities::PlanResult::MapNotReady;
  if (!map_->isClear(end_pt, safety_margin_, dyna_obstacles, dyna_obs_clearance_radius_))
    return utilities::PlanResult::InvalidGoal;

  // ---- dispatch ----
  const double max_solve_time = max_solve_time_ms_ / 1000.0; // convert ms to seconds

  if (choice == "astar")
    return astar_ptr_->search(start_pt, end_pt, dyna_obstacles, path);

  if (choice == "potential_field")
    return potential_field_ptr_->calcNavField(start_pt, end_pt, path);

  if (choice != "rrt" && choice != "rrt_star")
    RCLCPP_ERROR_THROTTLE(logger_, *clock_, log_throttle_ms_,
                          "Unknown path_planner_choice: %s, falling back to RRT", choice.c_str());

  return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/choice == "rrt_star",
                                  path, dyna_obstacles, max_solve_time);
}

int PathPlanner::getInflateOccupancy(const Eigen::Vector3d& pos)
{
  return map_->getInflateOccupancy(pos);
}

// namespace