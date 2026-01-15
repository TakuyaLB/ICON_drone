#pragma once

#include "sfc_box_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Dense>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <vector>

namespace sfc_box
{

  /**
   * @brief SFCBox-style Safe Flight Corridor generator
   * Implements the cube inflation algorithm from SFCBox repository
   */
  class SFCBoxGenerator
  {
  public:
    /**
     * @brief Constructor
     * @param params SFCBox SFC parameters
     * @param voxel_map_ptr Pointer to the voxel map
     * @param logger ROS2 logger for debugging and info messages
     */
    SFCBoxGenerator(const SFCBoxParams& params,
                    std::shared_ptr<VoxelMap> voxel_map_ptr,
                    const rclcpp::Logger& logger);

    /**
     * @brief Generate safe flight corridor cubes along a path
     * @param path Input waypoint path
     * @param cubes Output vector of inflated cubes
     * @return true if successful, false otherwise
     */
    bool generateSFC(const std::vector<Eigen::Vector3d>& path, std::vector<Cube>& cubes);

    /**
     * @brief Generate safe flight corridor cubes along a path with time allocation
     * @param path Input waypoint path
     * @param time_segments Time allocated for each path segment
     * @param cubes Output vector of inflated cubes
     * @return true if successful, false otherwise
     */
    bool generateSFC(const std::vector<Eigen::Vector3d>& path,
                     const std::vector<double>& time_segments,
                     std::vector<Cube>& cubes);

  private:
    SFCBoxParams params_;
    std::shared_ptr<VoxelMap> voxel_map_ptr_;
    rclcpp::Logger logger_;

    // Map boundaries and properties
    Eigen::Vector3d map_origin_;
    Eigen::Vector3d map_min_boundary_;
    Eigen::Vector3d map_max_boundary_;
    double inv_resolution_;
    int max_x_id_, max_y_id_, max_z_id_;

    /**
     * @brief Initialize map parameters from voxel map
     */
    void initializeMapParams();

    /**
     * @brief Generate initial cube around a point
     * @param pt Point around which to generate cube
     * @return Generated cube
     */
    Cube generateCube(const Eigen::Vector3d& pt);

    /**
     * @brief Inflate a cube iteratively until collision
     * @param cube Initial cube to inflate
     * @param lstcube Previous cube for containment check
     * @return Pair of (inflated cube, inflation success flag)
     */
    std::pair<Cube, bool> inflateCube(const Cube& cube, const Cube& lstcube);

    /**
     * @brief Check if cube1 contains cube2
     * @param cube1 Outer cube
     * @param cube2 Inner cube
     * @return true if cube1 contains cube2
     */
    bool isContains(const Cube& cube1, const Cube& cube2) const;

    /**
     * @brief Simplify corridor by removing redundant cubes
     * @param cubes Vector of cubes to simplify (modified in place)
     */
    void corridorSimplify(std::vector<Cube>& cubes);

    /**
     * @brief Check if a voxel coordinate is occupied
     * @param x, y, z Voxel grid coordinates
     * @return true if occupied, false if free
     */
    bool isOccupied(int x, int y, int z) const;

    /**
     * @brief Convert world coordinates to grid indices
     * @param pt World coordinate point
     * @return Grid index
     */
    Eigen::Vector3i worldToGrid(const Eigen::Vector3d& pt) const;

    /**
     * @brief Convert grid indices to world coordinates
     * @param index Grid indices
     * @return World coordinate point
     */
    Eigen::Vector3d gridToWorld(const Eigen::Vector3i& index) const;

    /**
     * @brief Clamp point to map boundaries
     * @param pt Point to clamp
     * @return Clamped point
     */
    Eigen::Vector3d clampToMap(const Eigen::Vector3d& pt) const;

    /**
     * @brief Allocate time to corridor segments
     * @param cubes Vector of cubes to assign time (modified in place)
     */
    void timeAllocation(std::vector<Cube>& cubes);
  };

} // namespace sfc_box
