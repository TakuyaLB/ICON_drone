#pragma once

#include "sfc_box_types.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Dense>
#include <chrono>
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
    // Result of inflateCube: SUCCESS = new box, ALREADY_COVERED = waypoint inside prior box (silent skip), OCCUPIED = seed is in obstacle (warn)
    enum class InflateResult { SUCCESS,
                               ALREADY_COVERED,
                               OCCUPIED };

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
     * @param dyna_obstacles Dynamic obstacle positions to treat as occupied
     * @return true if successful, false otherwise
     */
    utilities::SolveStatus generateSFC(const std::vector<Eigen::Vector3d>& path, std::vector<Cube>& cubes, const std::vector<Eigen::Vector3d>& dyna_obstacles = {}, double timeout_ms = 0.0);

    /**
     * @brief Generate safe flight corridor cubes along a path with time allocation
     * @param path Input waypoint path
     * @param time_segments Time allocated for each path segment
     * @param cubes Output vector of inflated cubes
     * @param dyna_obstacles Dynamic obstacle positions to treat as occupied
     * @return true if successful, false otherwise
     */
    bool generateSFC(const std::vector<Eigen::Vector3d>& path,
                     const std::vector<double>& time_segments,
                     std::vector<Cube>& cubes,
                     const std::vector<Eigen::Vector3d>& dyna_obstacles = {});

  private:
    SFCBoxParams params_;
    std::shared_ptr<VoxelMap> voxel_map_ptr_;
    rclcpp::Logger logger_;

    std::vector<Eigen::Vector3d> dyna_obstacles_;

    // Map boundaries and properties
    Eigen::Vector3d map_min_boundary_;
    Eigen::Vector3d map_max_boundary_;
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
    std::pair<Cube, InflateResult> inflateCube(const Cube& cube, const Cube& lstcube, bool lstcube_valid,
                                               const std::chrono::steady_clock::time_point& deadline);

    /**
     * @brief Inflate one axis-pair (±) of faces on the given vertex index matrix by up to
     *        step_length voxels per outer round.  Each helper modifies v in-place.
     */
    void inflateAxisPairX(Eigen::MatrixXi& v) const;
    void inflateAxisPairY(Eigen::MatrixXi& v) const;
    void inflateAxisPairZ(Eigen::MatrixXi& v) const;

    /**
     * @brief Run the full inflation loop for a given axis-pair ordering (0=X,1=Y,2=Z)
     *        and return the resulting cube.  Does NOT check containment vs lstcube.
     *        Breaks early if deadline is reached.
     */
    Cube inflateCubeWithOrder(const Eigen::MatrixXi& seed_idx,
                              const std::array<int, 3>& axis_order,
                              const std::chrono::steady_clock::time_point& deadline) const;

    /**
     * @brief Minimum signed distance from pt to the closest face of cube.
     *        Positive = inside, negative = outside.  Uses cube.box (AABB).
     */
    double pointMarginInCube(const Cube& cube, const Eigen::Vector3d& pt) const;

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
