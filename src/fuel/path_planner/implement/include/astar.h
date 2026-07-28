#pragma once

#include "matrix_hash.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Eigen>
#include <boost/functional/hash.hpp>
#include <iostream>
#include <map>
#include <memory>
#include <queue>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <unordered_map>

class Node
{
public:
  Eigen::Vector3i index;
  Eigen::Vector3d position;
  double g_score, f_score;
  Node* parent;

  /* -------------------- */
  Node()
  {
    parent = NULL;
  }
  ~Node() {};
};
typedef Node* NodePtr;

class NodeComparator0
{
public:
  bool operator()(NodePtr node1, NodePtr node2)
  {
    return node1->f_score > node2->f_score;
  }
};

class Astar
{
public:
  Astar(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger, const rclcpp::Clock::SharedPtr& clock);
  ~Astar();
  void reset();

  /// @param margin_override  If >= 0, clearance to use instead of safety_margin_ (escape mode passes 0).
  /// @param stop_at_clearance  If >= 0, stop at the first expanded node whose ESDF clearance exceeds this instead of at end_pt, which then acts as a direction hint only.
  utilities::PlanResult search(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt, std::vector<Eigen::Vector3d> dyna_obstacles, std::vector<Eigen::Vector3d>& path, double margin_override = -1.0, double stop_at_clearance = -1.0);
  void setResolution(const double& res);
  static double pathLength(const std::vector<Eigen::Vector3d>& path);

  std::vector<Eigen::Vector3d> getPath();
  std::vector<Eigen::Vector3d> getVisited();
  double getEarlyTerminateCost();

  double lambda_heu_;
  double max_search_time_;

private:
  void backtrack(const NodePtr& end_node, const Eigen::Vector3d& end);
  void posToIndex(const Eigen::Vector3d& pt, Eigen::Vector3i& idx);
  double clearanceCost(const Eigen::Vector3d& pos, std::vector<Eigen::Vector3d> dyna_obstacles);
  double getDiagHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2);
  double getManhHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2);
  double getEuclHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2);

  // main data structure
  std::vector<NodePtr> path_node_pool_;
  int use_node_num_, iter_num_;
  std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator0> open_set_;
  std::unordered_map<Eigen::Vector3i, NodePtr, matrix_hash<Eigen::Vector3i>> open_set_map_;
  std::unordered_map<Eigen::Vector3i, int, matrix_hash<Eigen::Vector3i>> close_set_map_;
  std::vector<Eigen::Vector3d> path_nodes_;
  double early_terminate_cost_;

  // parameter
  double margin_;
  double agent_size_;
  int allocate_num_;
  double dyna_obs_clearance_radius_;
  double safety_margin_;
  double astar_clearance_weight_;
  double astar_clearance_cap_;
  double astar_clearance_decay_rate_;
  double tie_breaker_;
  double resolution_, inv_resolution_;
  Eigen::Vector3d map_size_3d_, origin_;
  std::shared_ptr<VoxelMap> map_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;
  int step_count = 0;
};
