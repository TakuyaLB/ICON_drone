#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Eigen>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

/// Unified RRT / RRT* planner built on top of OMPL.
/// Use `search()` with `use_rrt_star = false` for plain RRT (fast, no
/// optimality guarantee) or `true` for RRT* (asymptotically optimal).
class RRTPlanner
{
public:
  RRTPlanner(const utilities::AllParams& params,
             const std::shared_ptr<VoxelMap> map,
             const rclcpp::Logger& logger, const rclcpp::Clock::SharedPtr& clock);

  /// Plan a collision-free path from @p start_pt to @p end_pt.
  /// @param use_rrt_star  If true, use RRT*; otherwise use plain RRT.
  /// @param dyna_obstacles  Optional list of dynamic obstacle positions to treat as occupied.
  /// @param max_solve_time_override
  /// @param margin_override  If >= 0, the static-obstacle clearance to use instead of safety_margin_ for this call (escape mode passes 0).
  /// @param[out] path  The resulting waypoint path (start → goal order), only written on Success.
  /// @return why the search ended
  utilities::PlanResult search(const Eigen::Vector3d& start_pt,
                               const Eigen::Vector3d& end_pt,
                               bool use_rrt_star,
                               std::vector<Eigen::Vector3d>& path,
                               const std::vector<Eigen::Vector3d>& dyna_obstacles = {},
                               double max_solve_time_override = -1.0,
                               double margin_override = -1.0);

private:
  /// OMPL state-validity checker that queries both the voxel map and any
  /// dynamic obstacles that were passed to the latest `search()` call.

  // map
  std::shared_ptr<VoxelMap> map_;
  Eigen::Vector3d origin_;
  Eigen::Vector3d map_size_3d_;

  // parameters (loaded from YAML via PathPlannerParams)
  double agent_size_;     // radius of the agent
  double range_;          // maximum extension step size (eta)
  double goal_bias_;      // probability of sampling the goal
  double goal_radius_;    // tolerance around the goal
  double resolution_;     // collision-checking resolution
  double max_solve_time_; // time limit for the planner (s)
  double safety_margin_;
  double margin_gap_;  // slack below the start clearance, so the start state is never self-rejecting
  bool simplify_path_; // whether to run OMPL path simplification

  // transient state set per search() call
  std::vector<Eigen::Vector3d> dyna_obstacles_;
  double dyna_obs_clearance_radius_;

  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;
};
