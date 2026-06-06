#include "safe_flight_corridor/safe_flight_corridor_api.h"
#include "sfc_box.h"
#include "sfc_polyh.h"
#include <iostream>

SafeFlightCorridor::SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger)
: params_(params), map_(map), logger_(logger)
{
  sfc_polyh_ = std::make_unique<SFCPolyH>(params, map, logger);
  sfc_box_ = std::make_unique<SFCBox>(params, map, logger);
}
SafeFlightCorridor::~SafeFlightCorridor() = default;

utilities::SolveStatus SafeFlightCorridor::getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
                                                  const std::vector<Eigen::Vector3d>& path,
                                                  const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  sfcPolys.clear();

  if (path.empty()) {
    RCLCPP_WARN(logger_, "SFC generation failed - empty path provided");
    return utilities::SolveStatus::FAILURE;
  }

  // Dispatch to the selected algorithm
  switch (params_.sfc_params.algorithm) {
  case utilities::SFCParams::SFCAlgorithm::POLYH:
    RCLCPP_DEBUG(logger_, "Using SFCPolyH algorithm");
    return sfc_polyh_->getSFC(sfcPolys, path);

  case utilities::SFCParams::SFCAlgorithm::BOX:
    RCLCPP_DEBUG(logger_, "Using SFCBox algorithm");
    return sfc_box_->getSFC(sfcPolys, path, dyna_obstacles);

  default:
    RCLCPP_WARN(logger_, "Unknown SFC algorithm, falling back to SFCPolyH");
    return sfc_polyh_->getSFC(sfcPolys, path);
  }
}