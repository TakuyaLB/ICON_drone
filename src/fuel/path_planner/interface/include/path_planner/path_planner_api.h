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
  PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger, const rclcpp::Clock::SharedPtr& clock, double max_solve_time_ms);

  /// Unified entry point: dispatches to the planner selected by @p choice
  /// ("rrt", "rrt_star", "astar", "potential_field").
  /// @return why the search ended
  utilities::PlanResult getPath(const std::string& choice,
                                const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                                std::vector<Eigen::Vector3d>& path,
                                const std::vector<Eigen::Vector3d>& dyna_obstacles = {});

  int getInflateOccupancy(const Eigen::Vector3d& pos);

private:
  /// Pre-flight checks + dispatch. Wrapped by getPath(), which owns logging.
  utilities::PlanResult planInternal(const std::string& choice,
                                     const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt,
                                     std::vector<Eigen::Vector3d>& path,
                                     const std::vector<Eigen::Vector3d>& dyna_obstacles);

  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  std::vector<Eigen::Vector3d> path_;
  std::shared_ptr<RRTPlanner> rrt_planner_ptr_; // new unified RRT / RRT* planner
  std::shared_ptr<Astar> astar_ptr_;
  std::shared_ptr<PotentialField> potential_field_ptr_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;

  double safety_margin_;
  double dyna_obs_clearance_radius_;
  double max_solve_time_ms_;
};
