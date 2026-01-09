#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class SFC;

class SafeFlightCorridor
{
public:
  SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger);
  bool getSFC(std::vector<Eigen::MatrixX4d>& hPoly, const std::vector<Eigen::Vector3d>& path);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  std::shared_ptr<SFC> sfc_ptr_;
};
