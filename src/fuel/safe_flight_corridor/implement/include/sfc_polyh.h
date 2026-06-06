#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

/**
 * @brief SFCPolyH - Polyhedron-based Safe Flight Corridor generator
 *
 * This is the original ICON SFC algorithm that generates convex polyhedra
 * using the Fast Iterative Region Inflation approach.
 */
class SFCPolyH
{
public:
  SFCPolyH(const utilities::AllParams& params,
           const std::shared_ptr<VoxelMap> voxel_map_ptr,
           const rclcpp::Logger& logger);

  /**
   * @brief Generate safe flight corridor using polyhedron-based algorithm
   * @param sfcPolys Output vector of SFC polyhedra with interior points
   * @param path Input waypoint path
   * @return true if successful, false otherwise
   */
  utilities::SolveStatus getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
                               const std::vector<Eigen::Vector3d>& path);

private:
  utilities::SFCParams sfc_params_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;
  double timeout_ms_;

  /**
   * @brief Compute path boundaries with buffer
   */
  void computePathBoundaries(const std::vector<Eigen::Vector3d>& path,
                             Eigen::Vector3d& lowCorner,
                             Eigen::Vector3d& highCorner,
                             double margin) const;
};
