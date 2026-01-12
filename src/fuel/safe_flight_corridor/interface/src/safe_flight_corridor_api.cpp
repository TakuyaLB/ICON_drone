#include "safe_flight_corridor/safe_flight_corridor_api.h"
#include "sfc.h"
#include <iostream>

// for the path planner functions, need to see how we are going to pass in the map

SafeFlightCorridor::SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger) : map_(map), params_(params), logger_(logger)
{
  sfc_ptr_ = std::make_shared<SFC>(params_, map_, logger);
}

bool SafeFlightCorridor::getSFCWithInterior(std::vector<SFCPolyhedronWithInterior>& sfcPolys, const std::vector<Eigen::Vector3d>& path)
{
  std::vector<Eigen::MatrixX4d> hPolys;
  std::vector<Eigen::Vector3d> interior_points;

  if (!sfc_ptr_->getSFCWithInterior(hPolys, interior_points, path)) {
    RCLCPP_WARN(logger_, "SFC generation failed");
    return false;
  }

  if (hPolys.size() != interior_points.size()) {
    RCLCPP_WARN(logger_, "SFC generation failed - polyhedra count (%zu) doesn't match interior points count (%zu)", hPolys.size(), interior_points.size());
    return false;
  }

  sfcPolys.clear();
  sfcPolys.reserve(hPolys.size());
  for (size_t i = 0; i < hPolys.size(); ++i) {
    // Validate the H-representation matrix
    if (hPolys[i].rows() < 4 || hPolys[i].cols() != 4) {
      continue;
    }

    if (interior_points[i].allFinite() && hPolys[i].allFinite()) {
      sfcPolys.emplace_back(hPolys[i], interior_points[i]);
    } else {
      RCLCPP_WARN(logger_, "Invalid interior point or hPolys for polyhedron %zu", i);
    }
  }

  return true;
}