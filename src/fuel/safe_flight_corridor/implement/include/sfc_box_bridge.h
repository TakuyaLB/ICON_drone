#pragma once

#include "sfc_box_generator.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

/**
 * @brief Bridge class to integrate Btraj SFC algorithm with ICON's interface
 *
 * This class adapts the Btraj cube-based corridor generation algorithm
 * to work with ICON's polyhedron-based SFC interface.
 */
class BtrajSFCBridge
{
public:
  /**
   * @brief Constructor
   * @param params ICON system parameters
   * @param map Voxel map pointer
   * @param logger ROS2 logger
   */
  BtrajSFCBridge(const utilities::AllParams& params,
                 const std::shared_ptr<VoxelMap> map,
                 const rclcpp::Logger& logger);

  /**
   * @brief Generate safe flight corridor using Btraj algorithm
   * @param sfcPolys Output vector of SFC polyhedra with interior points
   * @param path Input waypoint path
   * @return true if successful, false otherwise
   */
  bool getSFC(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys,
              const std::vector<Eigen::Vector3d>& path);

  /**
   * @brief Get the Btraj SFC parameters
   * @return Reference to Btraj parameters
   */
  const sfc_box::SFCBoxParams& getBtrajParams() const { return btraj_params_; }

  /**
   * @brief Set custom Btraj SFC parameters
   * @param params Custom Btraj parameters
   */
  void setBtrajParams(const sfc_box::SFCBoxParams& params);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> map_;
  rclcpp::Logger logger_;

  sfc_box::SFCBoxParams btraj_params_;
  std::unique_ptr<sfc_box::BtrajSFCGenerator> btraj_generator_;

  /**
   * @brief Convert ICON parameters to Btraj parameters
   */
  void initializeBtrajParams();

  /**
   * @brief Convert Btraj cubes to ICON polyhedron format
   * @param cubes Input Btraj cubes
   * @param sfcPolys Output ICON polyhedra
   */
  void convertCubesToPolyhedra(const std::vector<sfc_box::Cube>& cubes,
                               std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys);

  /**
   * @brief Validate and filter generated polyhedra
   * @param sfcPolys Polyhedra to validate (modified in place)
   * @return Number of valid polyhedra after filtering
   */
  size_t validateAndFilterPolyhedra(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys);
};
