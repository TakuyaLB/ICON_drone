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

bool PathPlanner::getRRTPath(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                             std::vector<Eigen::Vector3d>& path,
                             const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/false, path, dyna_obstacles);
}

bool PathPlanner::getRRTStarPath(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                                 std::vector<Eigen::Vector3d>& path,
                                 const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  return rrt_planner_ptr_->search(start_pt, end_pt, /*use_rrt_star=*/true, path, dyna_obstacles);
}

bool PathPlanner::getPotentialFieldPath(const Eigen::Vector3d start_pt,
                                        const Eigen::Vector3d end_pt,
                                        std::vector<Eigen::Vector3d>& path)
{
  path.clear();
  if (potential_field_ptr_->calcNavField(start_pt, end_pt, path)) {
    return true;
  }
  return false;
}

bool PathPlanner::getAstarPath(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, std::vector<Eigen::Vector3d>& path, std::vector<Eigen::Vector3d> dyna_obstacles)
{
  astar_ptr_->reset();
  if (astar_ptr_->search(start_pt, end_pt, dyna_obstacles)) {
    path = astar_ptr_->getPath();
    return true;
  }
  return false;
}

int PathPlanner::getInflateOccupancy(const Eigen::Vector3d& pos)
{
  return map_->getInflateOccupancy(pos);
}

// namespace