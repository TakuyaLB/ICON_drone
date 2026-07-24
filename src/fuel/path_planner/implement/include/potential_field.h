#ifndef POTENTIAL_FIELD_H
#define POTENTIAL_FIELD_H

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Eigen>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>

class PotentialField
{
public:
  PotentialField(const std::shared_ptr<VoxelMap> mapInput, const rclcpp::Logger& logger, const utilities::AllParams& params, const rclcpp::Clock::SharedPtr& clock);
  utilities::PlanResult calcNavField(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt, std::vector<Eigen::Vector3d>& path);
  Eigen::Vector3d calcRepConservative(const Eigen::Vector3d& cur_pt);
  Eigen::Vector3d calcRepNonConservative(const Eigen::Vector3d& cur_pt);
  Eigen::Vector3d calcAtt(const Eigen::Vector3d& cur_pt, const Eigen::Vector3d end_pt);

private:
  double smoothing_radius_;
  double influence_margin_;
  double static_safety_margin_;
  double circulation_gain_;
  double pf_step_size_;
  double goal_threshold_;
  int MAX_ITER_;
  double agent_size_;

  const std::shared_ptr<VoxelMap> map_;
  Eigen::Vector3d origin_;
  Eigen::Vector3d map_size_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;
  std::vector<Eigen::Vector3d> path_;
};
#endif