#pragma once

#include "sfc_box_generator.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

/**
 * @brief Bridge class to integrate SFCBox SFC algorithm with ICON's interface
 *
 * This class adapts the SFCBox cube-based corridor generation algorithm
 * to work with ICON's polyhedron-based SFC interface.
 */
class SFCBoxBridge
{
public:
  /**
   * @brief Constructor
   * @param params ICON system parameters
   * @param map Voxel map pointer
   * @param logger ROS2 logger
   */
  SFCBoxBridge(const utilities::AllParams& params,
               const std::shared_ptr<VoxelMap> map,
               const rclcpp::Logger& logger);

  /**
   * @brief Generate safe flight corridor using SFCBox algorithm
   * @param sfcPolys Output vector of SFC polyhedra with interior points
   * @param path Input waypoint path
   * @return true if successful, false otherwise
   */
  bool getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
              const std::vector<Eigen::Vector3d>& path);

  /**
   * @brief Get the SFCBox SFC parameters
   * @return Reference to SFCBox parameters
   */
  const sfc_box::SFCBoxParams& getSFCBoxParams() const { return sfc_box_params_; }

  /**
   * @brief Set custom SFCBox SFC parameters
   * @param params Custom SFCBox parameters
   */
  void setSFCBoxParams(const sfc_box::SFCBoxParams& params);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  rclcpp::Logger logger_;

  sfc_box::SFCBoxParams sfc_box_params_;
  std::unique_ptr<sfc_box::SFCBoxGenerator> sfc_box_generator_;

  /**
   * @brief Convert ICON parameters to SFCBox parameters
   */
  void initializeSFCBoxParams();

  /**
   * @brief Convert SFCBox cubes to ICON polyhedron format
   * @param cubes Input SFCBox cubes
   * @param sfcPolys Output ICON polyhedra
   */
  void convertCubesToPolyhedra(const std::vector<sfc_box::Cube>& cubes,
                               std::vector<utilities::SFCPolyhedron>& sfcPolys);

  /**
   * @brief Validate and filter generated polyhedra
   * @param sfcPolys Polyhedra to validate (modified in place)
   * @return Number of valid polyhedra after filtering
   */
  size_t validateAndFilterPolyhedra(std::vector<utilities::SFCPolyhedron>& sfcPolys);
};
