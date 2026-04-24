#include "astar.h"
#include "potential_field.h"
#include "rrt_planner.h"
#include <iostream>
#include <path_planner/path_planner_api.h>

// for the path planner functions, need to see how we are going to pass in the map

PathPlanner::PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger)
: map_(map), logger_(logger)
{
  params_ = params;
  astar_ptr_ = std::make_shared<Astar>(params, map, logger);
  RCLCPP_INFO(logger, "Astar initialized");
  rrt_planner_ptr_ = std::make_shared<RRTPlanner>(params, map, logger);
  RCLCPP_INFO(logger, "RRTPlanner (RRT / RRT*) initialized");
  potential_field_ptr_ = std::make_shared<PotentialField>(map, logger, params);
  RCLCPP_INFO(logger, "PotentialField initialized");
}

bool PathPlanner::getPath(const std::string& choice,
                          const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                          std::vector<Eigen::Vector3d>& path,
                          const std::vector<Eigen::Vector3d>& dyna_obstacles,
                          double max_solve_time_ms)
{
  double max_solve_time = max_solve_time_ms / 1000.0; // convert ms to seconds
  if (choice == "rrt") {
    return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/false, path, dyna_obstacles, max_solve_time);
  } else if (choice == "rrt_star") {
    return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/true, path, dyna_obstacles, max_solve_time);
  } else if (choice == "astar") {
    astar_ptr_->reset();
    if (astar_ptr_->search(start_pt, end_pt, std::vector<Eigen::Vector3d>(dyna_obstacles))) {
      path = astar_ptr_->getPath();
      return true;
    }
    return false;
  } else if (choice == "potential_field") {
    path.clear();
    return potential_field_ptr_->calcNavField(start_pt, end_pt, path);
  } else {
    RCLCPP_ERROR(logger_, "Unknown path_planner_choice: %s, falling back to RRT", choice.c_str());
    return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/false, path, dyna_obstacles, max_solve_time);
  }
}

int PathPlanner::getInflateOccupancy(const Eigen::Vector3d& pos)
{
  return map_->getInflateOccupancy(pos);
}

// namespace