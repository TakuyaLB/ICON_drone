#include "sfc.h"
#include "sfc_gen.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

// Algorithm adopted from paper: Fast Iterative Region Inflation for Computing Large 2-D/3-D Convex Regions of Obstacle-Free Space
SFC::SFC(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger)
: sfc_params_(params.sfc_params), voxel_map_ptr_(voxel_map_ptr), logger_(logger)
{
}

void SFC::computePathBoundaries(const std::vector<Eigen::Vector3d>& path,
                                Eigen::Vector3d& lowCorner,
                                Eigen::Vector3d& highCorner,
                                double margin) const
{
  if (path.empty()) {
    // Fallback to entire map if path is empty
    lowCorner = voxel_map_ptr_->map_params_.map_min_boundary_;
    highCorner = voxel_map_ptr_->map_params_.map_max_boundary_;
    return;
  }

  // Initialize with the first point
  lowCorner = path[0];
  highCorner = path[0];

  // Find min/max coordinates across all path points
  for (const auto& point : path) {
    lowCorner = lowCorner.cwiseMin(point);
    highCorner = highCorner.cwiseMax(point);
  }

  // Add margin/buffer around the path
  Eigen::Vector3d margin_vec(margin, margin, margin);
  lowCorner -= margin_vec;
  highCorner += margin_vec;
}

bool SFC::getSFCWithInterior(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys, const std::vector<Eigen::Vector3d>& path)
{
  // Clear output container
  sfcPolys.clear();

  // Eigen::Vector3d lowCorner = voxel_map_ptr_->map_params_.map_min_boundary_;
  // Eigen::Vector3d highCorner = voxel_map_ptr_->map_params_.map_max_boundary_;

  // Compute bounding box around the path with buffer instead of using entire map
  Eigen::Vector3d lowCorner, highCorner;
  computePathBoundaries(path, lowCorner, highCorner, sfc_params_.path_boundary_buffer);

  // Clamp boundaries to map limits to avoid going out of bounds
  lowCorner = lowCorner.cwiseMax(voxel_map_ptr_->map_params_.map_min_boundary_);
  highCorner = highCorner.cwiseMin(voxel_map_ptr_->map_params_.map_max_boundary_);

  std::vector<Eigen::Vector3d> points;
  voxel_map_ptr_->getSurfInBox(points, lowCorner, highCorner, sfc_params_.surface_point_margin);

  std::vector<Eigen::MatrixX4d> hPolys;
  std::vector<Eigen::Vector3d> interior_points;
  sfc_gen::convexCover(path,
                       points,
                       lowCorner,
                       highCorner,
                       sfc_params_.progress_value,
                       sfc_params_.range_value,
                       hPolys,
                       interior_points);
  if (sfc_params_.enable_shortcut) {
    sfc_gen::shortCut(hPolys, interior_points);
  }

  if (hPolys.empty() || interior_points.empty()) {
    RCLCPP_WARN(logger_, "SFC generation failed - no polyhedra generated");
    return false;
  }

  if (hPolys.size() != interior_points.size()) {
    RCLCPP_WARN(logger_, "SFC generation failed - polyhedra count (%zu) doesn't match interior points count (%zu)", hPolys.size(), interior_points.size());
    return false;
  }

  if (sfc_params_.max_polyhedra_count > 0 && hPolys.size() > static_cast<size_t>(sfc_params_.max_polyhedra_count)) {
    RCLCPP_WARN(logger_, "Too many polyhedra generated (%zu), limiting to %d", hPolys.size(), sfc_params_.max_polyhedra_count);
    hPolys.resize(sfc_params_.max_polyhedra_count);
    interior_points.resize(sfc_params_.max_polyhedra_count);
  }

  sfcPolys.reserve(hPolys.size());
  for (size_t i = 0; i < hPolys.size(); ++i) {
    // Validate the H-representation matrix
    if (hPolys[i].rows() < 4 || hPolys[i].cols() != 4) {
      RCLCPP_WARN(logger_, "Invalid H-matrix dimensions for polyhedron %zu: %ldx%ld", i, hPolys[i].rows(), hPolys[i].cols());
      continue;
    }

    if (interior_points[i].allFinite() && hPolys[i].allFinite()) {
      sfcPolys.emplace_back(hPolys[i], interior_points[i]);
    } else {
      RCLCPP_WARN(logger_, "Invalid interior point or hPolys for polyhedron %zu (non-finite values)", i);
    }
  }

  if (sfcPolys.empty()) {
    RCLCPP_WARN(logger_, "SFC generation failed - no valid polyhedra after validation");
    return false;
  }

  return true;
}
