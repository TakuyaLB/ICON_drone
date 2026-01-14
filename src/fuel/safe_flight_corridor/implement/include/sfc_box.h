#pragma once

#include "sfc_box_bridge.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

/**
 * @brief SFCBox - Box-based Safe Flight Corridor generator
 *
 * This algorithm is based on the Btraj repository's cube inflation approach.
 * It generates axis-aligned box-shaped safe flight corridors using iterative
 * 6-directional face expansion until collision.
 */
class SFCBox
{
public:
  SFCBox(const utilities::AllParams& params,
         const std::shared_ptr<VoxelMap> voxel_map_ptr,
         const rclcpp::Logger& logger);

  /**
   * @brief Generate safe flight corridor using box-based algorithm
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
  const sfc_box::SFCBoxParams& getBtrajParams() const;

  /**
   * @brief Set custom Btraj SFC parameters
   * @param params Custom Btraj parameters
   */
  void setBtrajParams(const sfc_box::SFCBoxParams& params);

private:
  utilities::AllParams params_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;

  std::unique_ptr<BtrajSFCBridge> btraj_bridge_;

  /**
   * @brief Initialize Btraj parameters from ICON parameters
   */
  void initializeBtrajParams();
};
