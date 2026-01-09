#include "safe_flight_corridor/safe_flight_corridor_api.h"
#include "sfc.h"
#include <iostream>

// for the path planner functions, need to see how we are going to pass in the map

SafeFlightCorridor::SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger) : map_(map), params_(params)
{
  sfc_ptr_ = std::make_shared<SFC>(params_, map_, logger);
}

bool SafeFlightCorridor::getSFC(std::vector<Eigen::MatrixX4d>& hPolys, const std::vector<Eigen::Vector3d>& path)
{
  return sfc_ptr_->getSFC(hPolys, path);
}
