#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class SFC
{
public:
  SFC(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger);

  bool getSFCWithInterior(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys, const std::vector<Eigen::Vector3d>& path);

private:
  utilities::SFCParams sfc_params_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;

  void computePathBoundaries(const std::vector<Eigen::Vector3d>& path,
                             Eigen::Vector3d& lowCorner,
                             Eigen::Vector3d& highCorner,
                             double margin) const;
};
