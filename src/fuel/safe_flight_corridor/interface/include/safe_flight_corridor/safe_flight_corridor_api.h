#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class SFCPolyH;
class SFCBox;

/**
 * @brief SafeFlightCorridor API with integrated algorithm selection
 * Original algorithms publication: 1) Fast Iterative Region Inflation for Computing Large 2-D or 3-D Convex Regions of Obstacle-Free Space; 2) Online_Safe_Trajectory_Generation_for_Quadrotors_Using_Fast_Marching_Method_and_Bernstein_Basis_Polynomial
 * This class provides a unified API for Safe Flight Corridor generation,
 * supporting both polyhedron-based and box-based algorithms:
 * - SFCPolyH: Original polyhedron-based algorithm (convex polyhedra)
 * - SFCBox: Box-based algorithm (axis-aligned boxes)
 */
class SafeFlightCorridor
{
public:
  SafeFlightCorridor(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger);
  ~SafeFlightCorridor();

  /**
   * @brief Generate safe flight corridor using selected algorithm
   * @param sfcPolys Output vector of SFC polyhedra with interior points
   * @param path Input waypoint path
   * @return true if successful, false otherwise
   */
  utilities::SolveStatus getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
                                const std::vector<Eigen::Vector3d>& path,
                                const std::vector<Eigen::Vector3d>& dyna_obstacles = {});

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  rclcpp::Logger logger_;

  // Algorithm implementations
  std::unique_ptr<SFCPolyH> sfc_polyh_; // Polyhedron-based algorithm
  std::unique_ptr<SFCBox> sfc_box_;     // Box-based algorithm
};
