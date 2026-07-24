#pragma once
#include "dsm/dsm_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>

class PathFG;

class Governor
{
public:
  Governor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr,
           const std::shared_ptr<DynamicSafetyMargin> dsm_ptr, const rclcpp::Logger& logger,
           const rclcpp::Clock::SharedPtr& clock);
  std::tuple<utilities::PlanResult, double, Eigen::VectorXd, double> getGovernorRef(const std::vector<Eigen::VectorXd>& path, const Eigen::VectorXd& x, double prior_s, const std::vector<Eigen::Vector3d>& dyna_obstacles);

private:
  std::shared_ptr<PathFG> pathFG_ptr_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;
  double timeout_ms_;
};
