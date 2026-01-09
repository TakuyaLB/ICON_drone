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

  bool getSFC(std::vector<Eigen::MatrixX4d>& hPolys, const std::vector<Eigen::Vector3d>& path);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;
};
