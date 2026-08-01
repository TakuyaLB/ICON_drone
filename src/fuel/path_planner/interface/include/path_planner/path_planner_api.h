#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <vector>

class Astar;
class RRTPlanner;
class PotentialField;

class PathPlanner
{
public:
  /// @param name
  PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger, const rclcpp::Clock::SharedPtr& clock, double max_solve_time_ms, const std::string& name);

  /// Unified entry point: dispatches to the planner selected by @p choice
  /// ("rrt", "rrt_star", "astar", "potential_field").
  /// @param margin_override  If >= 0, use this static-obstacle clearance instead of escape_margin for this call.
  /// @return why the search ended
  utilities::PlanResult getPath(const std::string& choice,
                                const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt,
                                std::vector<Eigen::Vector3d>& path,
                                const std::vector<Eigen::Vector3d>& dyna_obstacles = {},
                                double margin_override = -1.0);

  /// Escape-mode search: A* from @p start_pt toward @p goal_hint, stopping at the first cell whose
  /// ESDF clearance exceeds @p stop_at_clearance.
  /// @param margin  clearance the route must keep.
  /// @return
  utilities::PlanResult findEscapePath(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& goal_hint,
                                       double stop_at_clearance, double margin, std::vector<Eigen::Vector3d>& path,
                                       const std::vector<Eigen::Vector3d>& dyna_obstacles = {});

  int getInflateOccupancy(const Eigen::Vector3d& pos);

private:
  /// Pre-flight checks + dispatch. Wrapped by getPath(), which owns logging.
  utilities::PlanResult planInternal(const std::string& choice,
                                     const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt,
                                     std::vector<Eigen::Vector3d>& path,
                                     const std::vector<Eigen::Vector3d>& dyna_obstacles,
                                     double margin_override);

  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  std::vector<Eigen::Vector3d> path_;
  std::shared_ptr<RRTPlanner> rrt_planner_ptr_; // new unified RRT / RRT* planner
  std::shared_ptr<Astar> astar_ptr_;
  std::shared_ptr<PotentialField> potential_field_ptr_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;
  std::string name_;
  std::chrono::steady_clock::time_point last_fail_log_time_{};

  double safety_margin_;
  double dyna_obs_clearance_radius_;
  double max_solve_time_ms_;
};
