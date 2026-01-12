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

bool SFC::getSFCWithInterior(std::vector<Eigen::MatrixX4d>& hPolys, std::vector<Eigen::Vector3d>& interior_points, const std::vector<Eigen::Vector3d>& path)
{

  Eigen::Vector3d lowCorner = voxel_map_ptr_->map_params_.map_min_boundary_;
  Eigen::Vector3d highCorner = voxel_map_ptr_->map_params_.map_max_boundary_;
  std::vector<Eigen::Vector3d> points;
  voxel_map_ptr_->getSurfInBox(points, lowCorner, highCorner, 0.15);
  double progress = 7.0;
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
