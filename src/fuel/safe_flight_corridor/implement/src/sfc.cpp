#include "sfc.h"
#include "sfc_gen.hpp"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

SFC::SFC(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger)
: params_(params), voxel_map_ptr_(voxel_map_ptr), logger_(logger)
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

bool SFC::getSFCWithInterior(std::vector<Eigen::MatrixX4d>& hPolys, std::vector<Eigen::Vector3d>& interior_points, const std::vector<Eigen::Vector3d>& path)
{

  // Eigen::Vector3d lowCorner = voxel_map_ptr_->map_params_.map_min_boundary_;
  // Eigen::Vector3d highCorner = voxel_map_ptr_->map_params_.map_max_boundary_;

  // Compute bounding box around the path with buffer instead of using entire map
  Eigen::Vector3d lowCorner, highCorner;
  double buffer = 4.0;
  computePathBoundaries(path, lowCorner, highCorner, buffer);

  // Clamp boundaries to map limits to avoid going out of bounds
  lowCorner = lowCorner.cwiseMax(voxel_map_ptr_->map_params_.map_min_boundary_);
  highCorner = highCorner.cwiseMin(voxel_map_ptr_->map_params_.map_max_boundary_);

  std::vector<Eigen::Vector3d> points;
  voxel_map_ptr_->getSurfInBox(points, lowCorner, highCorner, 0.15);
  double progress = 5.0;
  double range = 3.0;

  sfc_gen::convexCover(path,
                       points,
                       lowCorner,
                       highCorner,
                       progress,
                       range,
                       hPolys,
                       interior_points);
  sfc_gen::shortCut(hPolys, interior_points);
  return true;
}
