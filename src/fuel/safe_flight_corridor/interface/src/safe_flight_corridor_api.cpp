#include "safe_flight_corridor/safe_flight_corridor_api.h"
#include "sfc.h"
#include <iostream>

SafeFlightCorridor::SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger) : map_(map), params_(params), logger_(logger)
{
  sfc_ptr_ = std::make_shared<SFC>(params_, map_, logger);
}

bool SafeFlightCorridor::getSFCWithInterior(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys, const std::vector<Eigen::Vector3d>& path)
{
  // Call the integrated method directly
  return sfc_ptr_->getSFCWithInterior(sfcPolys, path);
}