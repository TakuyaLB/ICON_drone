#pragma once

#include <Eigen/Dense>
#include <utility>
#include <vector>

namespace sfc_box
{

  /**
   * @brief Cube structure representing a 3D cuboid in the safe flight corridor
   * Adapted from SFCBox implementation for ICON integration
   */
  struct Cube {
    // 8x3 matrix storing vertex coordinates: 8 vertices, each with (x,y,z)
    Eigen::MatrixXd vertex;

    // Center point of the cube
    Eigen::Vector3d center;

    // Validity flag - indicates if this cube should be kept
    bool valid;

    // Time allocated to this cube segment
    double t;

    // Bounding box representation for each axis: (min, max) pairs
    std::vector<std::pair<double, double>> box;

    /*
        Vertex layout:
               P4(3)----------P3(2)
               /|           /|              ^
              / |          / |              | z
            P1(0)---------|P2(1)|              |
             |  P8(7)-----|--P7(6)             |
             | /          | /               /--------> y
             |/           |/               /
            P5(4)----------P6(5)         / x
    */

    /**
     * @brief Constructor with vertex matrix and center
     */
    Cube(const Eigen::MatrixXd& vertex_, const Eigen::Vector3d& center_);

    /**
     * @brief Default constructor
     */
    Cube();

    /**
     * @brief Set vertex positions and adjust for resolution
     */
    void setVertex(const Eigen::MatrixXd& vertex_, double resolution_);

    /**
     * @brief Set bounding box from vertex positions
     */
    void setBox();

    /**
     * @brief Print cube information for debugging
     */
    void printBox() const;

    /**
     * @brief Convert cube to H-representation (half-space representation)
     * @return Matrix where each row represents a half-space: [a, b, c, d] for ax + by + cz <= d
     */
    Eigen::MatrixX4d toHRepresentation() const;

    /**
     * @brief Check if a point is inside the cube
     */
    bool contains(const Eigen::Vector3d& point) const;

    /**
     * @brief Get the volume of the cube
     */
    double getVolume() const;
  };

  /**
   * @brief Parameters for SFCBox-style SFC generation
   */
  struct SFCBoxParams {
    double resolution;                  // Grid resolution [m]
    double cloud_margin;                // Obstacle inflation margin [m]
    double cube_margin;                 // Cube safety margin [m]
    int max_inflate_iter;               // Maximum inflation outer rounds (safety cap)
    int step_length;                    // Inflation step length
    bool is_proj_cube;                  // Whether to project cubes to 2D
    double max_vel;                     // Maximum velocity [m/s]
    double max_acc;                     // Maximum acceleration [m/s^2]
    double obstacle_distance_threshold; // Minimum distance to static obstacles [m]
    double dyna_obs_clearance_radius;   // Minimum distance to dynamic obstacle centres [m]
    enum class InflationOrderingMode {
      SINGLE = 0,       // Single YXZ ordering — original SFCBox (fastest)
      THREE_CYCLIC = 1, // Three cyclic orderings: XYZ, YZX, ZXY
      ALL_SIX = 2       // All 6 axis permutations (slowest, most thorough)
    };
    InflationOrderingMode inflation_ordering_mode; // How many axis orderings to try per waypoint
  };

} // namespace sfc_box
