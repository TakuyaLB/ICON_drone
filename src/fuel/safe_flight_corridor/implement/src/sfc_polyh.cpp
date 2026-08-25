#include "sfc_polyh.h"
#include "sfc_polyh_sfc_gen.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

SFCPolyH::SFCPolyH(const utilities::AllParams& params,
                   const std::shared_ptr<VoxelMap> voxel_map_ptr,
                   const rclcpp::Logger& logger)
: sfc_params_(params.sfc_params), voxel_map_ptr_(voxel_map_ptr), logger_(logger),
  timeout_ms_(params.tunning_params.timeout_sfc_ms)
{
  RCLCPP_INFO(logger_, "Initialized SFCPolyH (polyhedron-based algorithm)");
}

void SFCPolyH::computePathBoundaries(const std::vector<Eigen::Vector3d>& path,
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

utilities::SolveStatus SFCPolyH::getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
                                        const std::vector<Eigen::Vector3d>& path)
{
  // Clear output container
  sfcPolys.clear();

  if (path.empty()) {
    RCLCPP_DEBUG(logger_, "[SFC] FAIL: SFCPolyH empty path provided");
    return utilities::SolveStatus::FAILURE;
  }

  // Compute bounding box around the path with buffer
  Eigen::Vector3d lowCorner, highCorner;
  computePathBoundaries(path, lowCorner, highCorner, sfc_params_.path_boundary_buffer);

  // Clamp boundaries to map limits to avoid going out of bounds
  lowCorner = lowCorner.cwiseMax(voxel_map_ptr_->map_params_.map_min_boundary_);
  highCorner = highCorner.cwiseMin(voxel_map_ptr_->map_params_.map_max_boundary_);

  std::vector<Eigen::Vector3d> points;
  voxel_map_ptr_->getSurfInBox(points, lowCorner, highCorner, sfc_params_.surface_point_margin);

  const auto deadline = std::chrono::steady_clock::now() +
                        std::chrono::milliseconds(static_cast<int64_t>(timeout_ms_));
  bool timed_out = false;
  std::vector<Eigen::MatrixX4d> hPolys;
  std::vector<Eigen::Vector3d> interior_points;
  sfc_gen::convexCover(path, points, lowCorner, highCorner,
                       sfc_params_.progress_value, sfc_params_.range_value,
                       hPolys, interior_points, 1.0e-6, &timed_out, deadline);

  if (timed_out) {
    RCLCPP_DEBUG(logger_, "[SFC] FAIL: SFCPolyH timeout during convexCover");
    return utilities::SolveStatus::TIMEOUT;
  }

  if (sfc_params_.enable_shortcut) {
    sfc_gen::shortCut(hPolys, interior_points);
  }

  if (hPolys.empty() || interior_points.empty()) {
    RCLCPP_DEBUG(logger_, "[SFC] FAIL: SFCPolyH no polyhedra generated");
    return utilities::SolveStatus::FAILURE;
  }

  if (hPolys.size() != interior_points.size()) {
    RCLCPP_DEBUG(logger_, "[SFC] FAIL: SFCPolyH polyhedra count (%zu) doesn't match interior points count (%zu)",
                 hPolys.size(), interior_points.size());
    return utilities::SolveStatus::FAILURE;
  }

  if (sfc_params_.max_polyhedra_count > 0 && hPolys.size() > static_cast<size_t>(sfc_params_.max_polyhedra_count)) {
    RCLCPP_DEBUG(logger_, "Too many polyhedra generated (%zu), limiting to %d",
                 hPolys.size(), sfc_params_.max_polyhedra_count);
    hPolys.resize(sfc_params_.max_polyhedra_count);
    interior_points.resize(sfc_params_.max_polyhedra_count);
  }

  sfcPolys.reserve(hPolys.size());
  for (size_t i = 0; i < hPolys.size(); ++i) {
    // Validate the H-representation matrix
    if (hPolys[i].rows() < 4 || hPolys[i].cols() != 4) {
      RCLCPP_WARN(logger_, "Invalid H-matrix dimensions for polyhedron %zu: %ldx%ld",
                  i, hPolys[i].rows(), hPolys[i].cols());
      continue;
    }

    if (interior_points[i].allFinite() && hPolys[i].allFinite()) {
      sfcPolys.emplace_back(hPolys[i], interior_points[i]);
    } else {
      RCLCPP_WARN(logger_, "Polyhedron %zu contains non-finite values, skipping", i);
    }
  }

  if (sfcPolys.empty()) {
    RCLCPP_DEBUG(logger_, "[SFC] FAIL: SFCPolyH no valid polyhedra after filtering");
    return utilities::SolveStatus::FAILURE;
  }
  return utilities::SolveStatus::SUCCESS;
}
