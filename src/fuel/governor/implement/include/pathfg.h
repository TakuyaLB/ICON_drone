#pragma once

#include "dsm/dsm_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <chrono>
#include <iostream>
#include <rclcpp/rclcpp.hpp>
#include <vector>

using Eigen::MatrixXd;
using Eigen::VectorXd;

class PathFG
{
public:
  PathFG(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr,
         const std::shared_ptr<DynamicSafetyMargin> dsm_ptr, const rclcpp::Logger& logger);
  std::tuple<utilities::SolveStatus, double, Eigen::VectorXd> computePathFGRef(const std::vector<Eigen::VectorXd>& path, const Eigen::VectorXd& x, const double prior_s, const std::vector<Eigen::Vector3d>& dyna_obstacles);

private:
  int checkDSMFeasibility(double DSM_val) const;
  Eigen::VectorXd getRefState(const std::vector<Eigen::VectorXd>& path, const double s);

  std::shared_ptr<DynamicSafetyMargin> dsm_ptr_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  double interpolation_factor_;
  int max_iter_PathFG_;
  double lower_dsm_bound_PathFG_;
  double upper_dsm_bound_PathFG_;
  double timeout_ms_;
  rclcpp::Logger logger_;
};
