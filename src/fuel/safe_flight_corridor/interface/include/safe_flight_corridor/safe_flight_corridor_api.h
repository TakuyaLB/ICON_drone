#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class SFC;

struct SFCPolyhedronWithInterior {
  Eigen::MatrixX4d hPoly;        // H-representation (half-planes)
  Eigen::Vector3d interiorPoint; // Precomputed interior point

  SFCPolyhedronWithInterior() = default;
  SFCPolyhedronWithInterior(const Eigen::MatrixX4d& h, const Eigen::Vector3d& interior)
  : hPoly(h), interiorPoint(interior) {}
};

class SafeFlightCorridor
{
public:
  SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger);
  bool getSFCWithInterior(std::vector<SFCPolyhedronWithInterior>& sfcPolys, const std::vector<Eigen::Vector3d>& path);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  std::shared_ptr<SFC> sfc_ptr_;
  rclcpp::Logger logger_;
};
