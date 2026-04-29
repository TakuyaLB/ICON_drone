#pragma once
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>

class DSM;

class DynamicSafetyMargin
{
public:
  DynamicSafetyMargin(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger);
  double getDSM(const Eigen::VectorXd& x, const Eigen::VectorXd& ref_state, const std::vector<Eigen::Vector3d>& dynamic_obstacles);
  double getLyapunovThreshold(const Eigen::VectorXd& x, const Eigen::VectorXd& ref_state);
  double getLyapunovValue(const Eigen::VectorXd& current_state,
                          const Eigen::VectorXd& ref_state) const;
  void setSFCData(const std::vector<utilities::SFCPolyhedron>& sfc_polys);
  int getBestSFCBoxIdx(const Eigen::Vector3d& ref_pos) const;

private:
  std::shared_ptr<DSM> dsm_ptr_;
};
