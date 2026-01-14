#include "sfc_box_bridge.h"
#include <algorithm>
#include <cmath>

BtrajSFCBridge::BtrajSFCBridge(const utilities::AllParams& params,
                               const std::shared_ptr<VoxelMap> map,
                               const rclcpp::Logger& logger)
: params_(params), map_(map), logger_(logger)
{
  initializeBtrajParams();
  btraj_generator_ = std::make_unique<sfc_box::BtrajSFCGenerator>(btraj_params_, map_);
}

void BtrajSFCBridge::initializeBtrajParams()
{
  // Convert ICON parameters to Btraj parameters
  btraj_params_.resolution = params_.path_planner_params.astar_resolution;
  btraj_params_.cloud_margin = params_.tunning_params.MPC_safety_margin;
  btraj_params_.cube_margin = params_.sfc_params.surface_point_margin;
  btraj_params_.max_inflate_iter = 100; // Default from Btraj
  btraj_params_.step_length = 2;        // Default from Btraj
  btraj_params_.is_proj_cube = false;   // 3D cubes
  btraj_params_.max_vel = 5.0;          // Default reasonable velocity [m/s]
  btraj_params_.max_acc = 3.0;          // Default reasonable acceleration [m/s^2]

  // Get map dimensions from voxel map
  Eigen::Vector3d map_size = map_->map_params_.map_max_boundary_ - map_->map_params_.map_min_boundary_;
  btraj_params_.x_size = map_size[0];
  btraj_params_.y_size = map_size[1];
  btraj_params_.z_size = map_size[2];

  RCLCPP_INFO(logger_, "Initialized Btraj SFC parameters:");
  RCLCPP_INFO(logger_, "  Resolution: %.3f m", btraj_params_.resolution);
  RCLCPP_INFO(logger_, "  Cloud margin: %.3f m", btraj_params_.cloud_margin);
  RCLCPP_INFO(logger_, "  Cube margin: %.3f m", btraj_params_.cube_margin);
  RCLCPP_INFO(logger_, "  Max inflate iterations: %d", btraj_params_.max_inflate_iter);
  RCLCPP_INFO(logger_, "  Map size: [%.1f, %.1f, %.1f] m",
              btraj_params_.x_size, btraj_params_.y_size, btraj_params_.z_size);
}

void BtrajSFCBridge::setBtrajParams(const sfc_box::SFCBoxParams& params)
{
  btraj_params_ = params;
  btraj_generator_ = std::make_unique<sfc_box::BtrajSFCGenerator>(btraj_params_, map_);
}

bool BtrajSFCBridge::getSFC(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys,
                            const std::vector<Eigen::Vector3d>& path)
{
  sfcPolys.clear();

  if (path.empty()) {
    RCLCPP_WARN(logger_, "Btraj SFC: Empty path provided");
    return false;
  }

  RCLCPP_INFO(logger_, "Generating Btraj SFC for path with %zu waypoints", path.size());

  // Generate Btraj cubes
  std::vector<sfc_box::Cube> cubes;
  bool success = btraj_generator_->generateSFC(path, cubes);

  if (!success || cubes.empty()) {
    RCLCPP_WARN(logger_, "Btraj SFC generation failed - no valid cubes generated");
    return false;
  }

  RCLCPP_INFO(logger_, "Generated %zu Btraj cubes", cubes.size());

  // Convert cubes to ICON polyhedron format
  convertCubesToPolyhedra(cubes, sfcPolys);

  // Validate and filter the polyhedra
  size_t valid_count = validateAndFilterPolyhedra(sfcPolys);

  RCLCPP_INFO(logger_, "Converted to %zu valid SFC polyhedra", valid_count);

  // Debug: Print details of first few polyhedra
  for (size_t i = 0; i < std::min(static_cast<size_t>(3), sfcPolys.size()); ++i) {
    RCLCPP_INFO(logger_, "Polyhedron %zu: %d constraints, interior [%.3f,%.3f,%.3f]",
                i, static_cast<int>(sfcPolys[i].hPoly.rows()),
                sfcPolys[i].interiorPoint[0], sfcPolys[i].interiorPoint[1], sfcPolys[i].interiorPoint[2]);
  }

  return valid_count > 0;
}

void BtrajSFCBridge::convertCubesToPolyhedra(const std::vector<sfc_box::Cube>& cubes,
                                             std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys)
{
  sfcPolys.clear();
  sfcPolys.reserve(cubes.size());

  for (const auto& cube : cubes) {
    if (!cube.valid) {
      continue;
    }

    // Convert cube to H-representation
    Eigen::MatrixX4d hPoly = cube.toHRepresentation();

    // Use cube center as interior point
    Eigen::Vector3d interiorPoint = cube.center;

    // Validate the H-representation
    if (hPoly.rows() >= 4 && hPoly.cols() == 4 &&
        hPoly.allFinite() && interiorPoint.allFinite()) {

      sfcPolys.emplace_back(hPoly, interiorPoint);

      RCLCPP_DEBUG(logger_, "Converted cube with center [%.3f, %.3f, %.3f] to polyhedron",
                   interiorPoint[0], interiorPoint[1], interiorPoint[2]);
    } else {
      RCLCPP_WARN(logger_, "Invalid cube conversion - skipping");
    }
  }
}

size_t BtrajSFCBridge::validateAndFilterPolyhedra(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys)
{
  std::vector<utilities::SFCPolyhedronWithInterior> validPolys;
  validPolys.reserve(sfcPolys.size());

  for (auto& poly : sfcPolys) {
    // Check for finite values
    if (!poly.hPoly.allFinite() || !poly.interiorPoint.allFinite()) {
      RCLCPP_DEBUG(logger_, "Filtering out polyhedron with non-finite values");
      continue;
    }

    // Check minimum dimensions
    if (poly.hPoly.rows() < 4 || poly.hPoly.cols() != 4) {
      RCLCPP_DEBUG(logger_, "Filtering out polyhedron with invalid dimensions: %ldx%ld",
                   poly.hPoly.rows(), poly.hPoly.cols());
      continue;
    }

    // Estimate volume (approximate using bounding box)
    // Find min/max coordinates from half-space representation
    double x_min = -1e6, x_max = 1e6, y_min = -1e6, y_max = 1e6, z_min = -1e6, z_max = 1e6;

    for (int i = 0; i < poly.hPoly.rows(); ++i) {
      double a = poly.hPoly(i, 0);
      double b = poly.hPoly(i, 1);
      double c = poly.hPoly(i, 2);
      double d = poly.hPoly(i, 3);

      // Handle axis-aligned constraints
      if (std::abs(a) > 0.9 && std::abs(b) < 0.1 && std::abs(c) < 0.1) {
        if (a > 0)
          x_max = std::min(x_max, d); // x <= d
        else
          x_min = std::max(x_min, -d); // -x <= d => x >= -d
      } else if (std::abs(b) > 0.9 && std::abs(a) < 0.1 && std::abs(c) < 0.1) {
        if (b > 0)
          y_max = std::min(y_max, d); // y <= d
        else
          y_min = std::max(y_min, -d); // -y <= d => y >= -d
      } else if (std::abs(c) > 0.9 && std::abs(a) < 0.1 && std::abs(b) < 0.1) {
        if (c > 0)
          z_max = std::min(z_max, d); // z <= d
        else
          z_min = std::max(z_min, -d); // -z <= d => z >= -d
      }
    }

    double volume = (x_max - x_min) * (y_max - y_min) * (z_max - z_min);

    // Filter by minimum volume if specified
    if (params_.sfc_params.min_polyhedron_volume > 0 &&
        volume < params_.sfc_params.min_polyhedron_volume) {
      RCLCPP_DEBUG(logger_, "Filtering out polyhedron with volume %.6f < %.6f",
                   volume, params_.sfc_params.min_polyhedron_volume);
      continue;
    }

    validPolys.push_back(std::move(poly));
  }

  // Apply maximum count limit if specified
  if (params_.sfc_params.max_polyhedra_count > 0 &&
      validPolys.size() > static_cast<size_t>(params_.sfc_params.max_polyhedra_count)) {
    RCLCPP_WARN(logger_, "Limiting polyhedra from %zu to %d",
                validPolys.size(), params_.sfc_params.max_polyhedra_count);
    validPolys.resize(params_.sfc_params.max_polyhedra_count);
  }

  sfcPolys = std::move(validPolys);
  return sfcPolys.size();
}
