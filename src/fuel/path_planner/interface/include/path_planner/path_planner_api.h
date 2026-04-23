#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class Astar;
class RRTPlanner;
class PotentialField;

class PathPlanner
{
public:
  PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger);

  /// Unified entry point: dispatches to the planner selected by @p choice
  /// ("rrt", "rrt_star", "astar", "potential_field").
  /// @param max_solve_time_ms
  bool getPath(const std::string& choice,
               const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
               std::vector<Eigen::Vector3d>& path,
               const std::vector<Eigen::Vector3d>& dyna_obstacles = {},
               double max_solve_time_ms = -1.0);

  int getInflateOccupancy(const Eigen::Vector3d& pos);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  std::vector<Eigen::Vector3d> path_;
  std::shared_ptr<RRTPlanner> rrt_planner_ptr_; // new unified RRT / RRT* planner
  std::shared_ptr<Astar> astar_ptr_;
  std::shared_ptr<PotentialField> potential_field_ptr_;
  rclcpp::Logger logger_;
};
