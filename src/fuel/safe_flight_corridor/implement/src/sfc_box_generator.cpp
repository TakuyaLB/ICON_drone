#include "sfc_box_generator.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <rclcpp/rclcpp.hpp>

namespace sfc_box
{

  SFCBoxGenerator::SFCBoxGenerator(const SFCBoxParams& params,
                                   std::shared_ptr<VoxelMap> voxel_map_ptr,
                                   const rclcpp::Logger& logger)
  : params_(params), voxel_map_ptr_(voxel_map_ptr), logger_(logger)
  {
    initializeMapParams();
  }

  void SFCBoxGenerator::initializeMapParams()
  {
    map_min_boundary_ = voxel_map_ptr_->map_params_.map_min_boundary_;
    map_max_boundary_ = voxel_map_ptr_->map_params_.map_max_boundary_;

    // Calculate maximum grid indices
    Eigen::Vector3d map_size = map_max_boundary_ - map_min_boundary_;
    double inv_res = voxel_map_ptr_->map_params_.resolution_inv_;
    max_x_id_ = static_cast<int>(map_size[0] * inv_res);
    max_y_id_ = static_cast<int>(map_size[1] * inv_res);
    max_z_id_ = static_cast<int>(map_size[2] * inv_res);
  }

  utilities::SolveStatus SFCBoxGenerator::generateSFC(const std::vector<Eigen::Vector3d>& path,
                                                      std::vector<Cube>& cubes,
                                                      const std::vector<Eigen::Vector3d>& dyna_obstacles,
                                                      double timeout_ms)
  {
    cubes.clear();
    dyna_obstacles_ = dyna_obstacles;

    initializeMapParams();

    const auto deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(static_cast<int64_t>(timeout_ms));

    Cube lstcube;
    bool lstcube_valid = false;

    for (size_t i = 0; i < path.size(); ++i) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        RCLCPP_DEBUG(logger_, "[SFC] FAIL: SFCBoxGenerator timeout at waypoint %zu/%zu", i, path.size());
        return utilities::SolveStatus::TIMEOUT;
      }

      // Give each remaining waypoint an equal slice of the remaining budget.
      const auto remaining_waypoints = static_cast<int64_t>(path.size() - i);
      const auto remaining_ms = std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now).count();
      const auto waypoint_deadline = now + std::chrono::milliseconds(remaining_ms / remaining_waypoints);

      Eigen::Vector3d pt = clampToMap(path[i]);

      // Generate initial cube around the point
      Cube cube = generateCube(pt);

      // Inflate the cube within this waypoint's time slice.
      auto result = inflateCube(cube, lstcube, lstcube_valid, waypoint_deadline);

      if (result.second == InflateResult::OCCUPIED) {
        RCLCPP_DEBUG(logger_, "SFCBoxGenerator: waypoint %zu [%.3f, %.3f, %.3f] is occupied — skipping",
                     i, pt[0], pt[1], pt[2]);
        continue;
      } else if (result.second == InflateResult::ALREADY_COVERED) {
        continue;
      }

      cube = result.first;
      lstcube = cube;
      lstcube_valid = true;
      cubes.push_back(cube);
    }

    // Allocate time to corridor segments
    timeAllocation(cubes);

    return cubes.empty() ? utilities::SolveStatus::FAILURE : utilities::SolveStatus::SUCCESS;
  }

  bool SFCBoxGenerator::generateSFC(const std::vector<Eigen::Vector3d>& path,
                                    const std::vector<double>& time_segments,
                                    std::vector<Cube>& cubes,
                                    const std::vector<Eigen::Vector3d>& dyna_obstacles)
  {
    cubes.clear();
    dyna_obstacles_ = dyna_obstacles;

    if (path.empty() || time_segments.size() != path.size()) {
      return false;
    }

    initializeMapParams(); // Refresh map bounds every call

    Cube lstcube;
    bool lstcube_valid = false;

    const auto no_deadline = std::chrono::steady_clock::time_point::max();

    for (size_t i = 0; i < path.size(); ++i) {
      Eigen::Vector3d pt = clampToMap(path[i]);

      // Generate initial cube around the point
      Cube cube = generateCube(pt);

      // Inflate the cube
      auto result = inflateCube(cube, lstcube, lstcube_valid, no_deadline);

      if (result.second == InflateResult::OCCUPIED) {
        RCLCPP_DEBUG(logger_, "SFCBoxGenerator: waypoint %zu is occupied — skipping", i);
        continue;
      } else if (result.second == InflateResult::ALREADY_COVERED) {
        continue; // silent skip
      }

      cube = result.first;
      cube.t = time_segments[i]; // Set allocated time
      lstcube = cube;
      lstcube_valid = true;
      cubes.push_back(cube);
    }

    return !cubes.empty();
  }

  Cube SFCBoxGenerator::generateCube(const Eigen::Vector3d& pt)
  {
    /*
     * Direct implementation from SFCBox generateCube function
     * Vertex layout:
               P4(3)----------P3(2)
               /|           /|              ^
              / |          / |              | z
            P1(0)---------|P2(1)|              |
             |  P8(7)-----|--P7(6)             |
             | /          | /               /--------> y
             |/           |/               /
            P5(4)----------P6(5)         / x
     */
    Cube cube;

    // Clamp point to map boundaries
    Eigen::Vector3d clamped_pt = clampToMap(pt);

    // Snap to voxel center via VoxelMap index conversion
    Eigen::Vector3i grid_index;
    voxel_map_ptr_->posToIndex(clamped_pt, grid_index);
    Eigen::Vector3d pc_coord;
    voxel_map_ptr_->indexToPos(grid_index, pc_coord);

    cube.center = pc_coord;
    double x_u = pc_coord[0]; // upper x
    double x_l = pc_coord[0]; // lower x (initially same)

    double y_u = pc_coord[1]; // upper y
    double y_l = pc_coord[1]; // lower y (initially same)

    double z_u = pc_coord[2]; // upper z
    double z_l = pc_coord[2]; // lower z (initially same)

    cube.vertex.resize(8, 3);

    cube.vertex.row(0) = Eigen::Vector3d(x_u, y_l, z_u); // P1
    cube.vertex.row(1) = Eigen::Vector3d(x_u, y_u, z_u); // P2
    cube.vertex.row(2) = Eigen::Vector3d(x_l, y_u, z_u); // P3
    cube.vertex.row(3) = Eigen::Vector3d(x_l, y_l, z_u); // P4

    cube.vertex.row(4) = Eigen::Vector3d(x_u, y_l, z_l); // P5
    cube.vertex.row(5) = Eigen::Vector3d(x_u, y_u, z_l); // P6
    cube.vertex.row(6) = Eigen::Vector3d(x_l, y_u, z_l); // P7
    cube.vertex.row(7) = Eigen::Vector3d(x_l, y_l, z_l); // P8

    cube.setBox();
    return cube;
  }

  std::pair<Cube, SFCBoxGenerator::InflateResult> SFCBoxGenerator::inflateCube(
    const Cube& cube, const Cube& lstcube, bool lstcube_valid,
    const std::chrono::steady_clock::time_point& deadline)
  {
    /*
     * Direct implementation from SFCBox inflateCube function
     * This is the core SFC algorithm - iteratively inflate cube faces until collision
     */
    Cube cubeMax = cube;

    // Convert vertex coordinates to grid indices
    Eigen::MatrixXi vertex_idx(8, 3);
    for (int i = 0; i < 8; ++i) {
      Eigen::Vector3d vertex_world = cubeMax.vertex.row(i);
      Eigen::Vector3i grid_idx;
      voxel_map_ptr_->posToIndex(vertex_world, grid_idx);
      vertex_idx.row(i) = grid_idx.transpose();

      if (isOccupied(grid_idx(0), grid_idx(1), grid_idx(2))) {
        RCLCPP_DEBUG(logger_, "SFCBoxGenerator: seed vertex %d is occupied — skipping cube", i);
        return std::make_pair(cubeMax, InflateResult::OCCUPIED);
      }
    }

    /*
               P4------------P3
               /|           /|              ^
              / |          / |              | z
            P1--|---------P2 |              |
             |  P8--------|--p7             |
             | /          | /               /--------> y
             |/           |/               /
            P5------------P6              / x
    */

    using Ord = std::array<int, 3>;
    static const std::vector<Ord> single_ordering = {{{1, 0, 2}}};                        // YXZ original
    static const std::vector<Ord> three_cyclic = {{{0, 1, 2}}, {{1, 2, 0}}, {{2, 0, 1}}}; // XYZ, YZX, ZXY
    static const std::vector<Ord> all_six = {{{0, 1, 2}}, {{0, 2, 1}}, {{1, 0, 2}}, {{1, 2, 0}}, {{2, 0, 1}}, {{2, 1, 0}}};

    const std::vector<Ord>& orderings =
      (params_.inflation_ordering_mode == SFCBoxParams::InflationOrderingMode::SINGLE) ? single_ordering : (params_.inflation_ordering_mode == SFCBoxParams::InflationOrderingMode::THREE_CYCLIC) ? three_cyclic
                                                                                                                                                                                                  : all_six;

    double best_margin = -std::numeric_limits<double>::max();

    for (const auto& order : orderings) {
      Cube candidate = inflateCubeWithOrder(vertex_idx, order, deadline);
      double margin = pointMarginInCube(candidate, cube.center);
      if (margin > best_margin) {
        best_margin = margin;
        cubeMax = candidate;
      }
    }

    // Containment check: if the best candidate is fully inside the previous box, skip it
    if (lstcube_valid && isContains(lstcube, cubeMax)) {
      return std::make_pair(cubeMax, InflateResult::ALREADY_COVERED);
    }

    return std::make_pair(cubeMax, InflateResult::SUCCESS);
  }

  Cube SFCBoxGenerator::inflateCubeWithOrder(const Eigen::MatrixXi& seed_idx,
                                             const std::array<int, 3>& axis_order,
                                             const std::chrono::steady_clock::time_point& deadline) const
  {
    Eigen::MatrixXi vertex_idx = seed_idx;
    Eigen::MatrixXi vertex_idx_lst = vertex_idx;

    for (int iter = 0; iter < params_.max_inflate_iter; ++iter) {
      if (std::chrono::steady_clock::now() >= deadline) break;

      for (int axis : axis_order) {
        if (axis == 0)
          inflateAxisPairX(vertex_idx);
        else if (axis == 1)
          inflateAxisPairY(vertex_idx);
        else
          inflateAxisPairZ(vertex_idx);
      }

      if (vertex_idx_lst == vertex_idx) {
        break;
      }

      vertex_idx_lst = vertex_idx;
    }

    // Convert grid indices back to world coordinates
    // Build the final Cube from converged vertex indices
    Eigen::MatrixXd vertex_coord(8, 3);
    for (int i = 0; i < 8; ++i) {
      int index_x = std::max(std::min(vertex_idx(i, 0), max_x_id_ - 1), 0);
      int index_y = std::max(std::min(vertex_idx(i, 1), max_y_id_ - 1), 0);
      int index_z = std::max(std::min(vertex_idx(i, 2), max_z_id_ - 1), 0);

      Eigen::Vector3i index(index_x, index_y, index_z);
      Eigen::Vector3d pos;
      voxel_map_ptr_->indexToPos(index, pos);
      vertex_coord.row(i) = pos;
    }

    Cube result;
    result.setVertex(vertex_coord, voxel_map_ptr_->map_params_.resolution_);
    return result;
  }

  double SFCBoxGenerator::pointMarginInCube(const Cube& cube, const Eigen::Vector3d& pt) const
  {
    // cube.box[axis] = (min, max) maintained by setBox() / setVertex()
    return std::min({pt[0] - cube.box[0].first, cube.box[0].second - pt[0],
                     pt[1] - cube.box[1].first, cube.box[1].second - pt[1],
                     pt[2] - cube.box[2].first, cube.box[2].second - pt[2]});
  }

  // ---------------------------------------------------------------------------
  // Per-axis-pair inflation helpers
  // Each helper inflates the ± faces of one axis by up to step_length voxels per outer round, stopping at the first occupied voxel.  vertex_idx is modified in-place.
  // ---------------------------------------------------------------------------

  void SFCBoxGenerator::inflateAxisPairY(Eigen::MatrixXi& vertex_idx) const
  {
    // Y- now is the left side : (p1 -- p4 -- p8 -- p5) face sweep
    bool collide = false;
    int y_lo = std::max(0, vertex_idx(0, 1) - params_.step_length);
    int id_x, id_y, id_z; // Declare loop variables outside scope

    for (id_y = vertex_idx(0, 1); id_y >= y_lo; --id_y) {
      if (collide) break;

      for (id_x = vertex_idx(0, 0); id_x >= vertex_idx(3, 0); --id_x) {
        if (collide) break;
        for (id_z = vertex_idx(0, 2); id_z >= vertex_idx(4, 2); --id_z) {
          if (isOccupied(id_x, id_y, id_z)) {
            collide = true;
            break;
          }
        }
      }
    }
    if (collide) {
      vertex_idx(0, 1) = vertex_idx(3, 1) = vertex_idx(7, 1) = vertex_idx(4, 1) = std::min(id_y + 2, vertex_idx(0, 1));
    } else {
      vertex_idx(0, 1) = vertex_idx(3, 1) = vertex_idx(7, 1) = vertex_idx(4, 1) = id_y + 1;
    }

    /*
     * Y+ face inflation (right side: P2-P3-P7-P6)
     */
    collide = false;
    int y_up = std::min(max_y_id_, vertex_idx(1, 1) + params_.step_length);

    for (id_y = vertex_idx(1, 1); id_y <= y_up; ++id_y) {
      if (collide) break;
      for (id_x = vertex_idx(1, 0); id_x >= vertex_idx(2, 0); --id_x) {
        if (collide) break;
        for (id_z = vertex_idx(1, 2); id_z >= vertex_idx(5, 2); --id_z) {
          if (isOccupied(id_x, id_y, id_z)) {
            collide = true;
            break;
          }
        }
      }
    }

    if (collide) {
      vertex_idx(1, 1) = vertex_idx(2, 1) = vertex_idx(6, 1) = vertex_idx(5, 1) = std::max(id_y - 2, vertex_idx(1, 1));
    } else {
      vertex_idx(1, 1) = vertex_idx(2, 1) = vertex_idx(6, 1) = vertex_idx(5, 1) = id_y - 1;
    }
  }

  void SFCBoxGenerator::inflateAxisPairX(Eigen::MatrixXi& vertex_idx) const
  {
    /*
     * X+ face inflation (front side: P1-P2-P6-P5)
     */
    int id_x, id_y, id_z;
    bool collide;

    int x_up = std::min(max_x_id_, vertex_idx(0, 0) + params_.step_length);
    collide = false;
    for (id_x = vertex_idx(0, 0); id_x <= x_up; ++id_x) {
      if (collide) break;
      for (id_y = vertex_idx(0, 1); id_y <= vertex_idx(1, 1); ++id_y) {
        if (collide) break;
        for (id_z = vertex_idx(0, 2); id_z >= vertex_idx(4, 2); --id_z) {
          if (isOccupied(id_x, id_y, id_z)) {
            collide = true;
            break;
          }
        }
      }
    }

    if (collide) {
      vertex_idx(0, 0) = vertex_idx(1, 0) = vertex_idx(5, 0) = vertex_idx(4, 0) = std::max(id_x - 2, vertex_idx(0, 0));
    } else {
      vertex_idx(0, 0) = vertex_idx(1, 0) = vertex_idx(5, 0) = vertex_idx(4, 0) = id_x - 1;
    }

    /*
     * X- face inflation (back side: P4-P3-P7-P8)
     */
    int x_lo = std::max(0, vertex_idx(3, 0) - params_.step_length);
    collide = false;
    for (id_x = vertex_idx(3, 0); id_x >= x_lo; --id_x) {
      if (collide) break;
      for (id_y = vertex_idx(3, 1); id_y <= vertex_idx(2, 1); ++id_y) {
        if (collide) break;
        for (id_z = vertex_idx(3, 2); id_z >= vertex_idx(7, 2); --id_z) {
          if (isOccupied(id_x, id_y, id_z)) {
            collide = true;
            break;
          }
        }
      }
    }
    if (collide) {
      vertex_idx(3, 0) = vertex_idx(2, 0) = vertex_idx(6, 0) = vertex_idx(7, 0) = std::min(id_x + 2, vertex_idx(3, 0));
    } else {
      vertex_idx(3, 0) = vertex_idx(2, 0) = vertex_idx(6, 0) = vertex_idx(7, 0) = id_x + 1;
    }
  }

  void SFCBoxGenerator::inflateAxisPairZ(Eigen::MatrixXi& vertex_idx) const
  {
    int id_x, id_y, id_z;
    bool collide;

    /*
     * Z+ face inflation (top side: P1-P2-P3-P4)
     */
    collide = false;
    int z_up = std::min(max_z_id_, vertex_idx(0, 2) + params_.step_length);

    for (id_z = vertex_idx(0, 2); id_z <= z_up; ++id_z) {
      if (collide) break;
      for (id_y = vertex_idx(0, 1); id_y <= vertex_idx(1, 1); ++id_y) {
        if (collide) break;
        for (id_x = vertex_idx(0, 0); id_x >= vertex_idx(3, 0); --id_x) {
          if (isOccupied(id_x, id_y, id_z)) {
            collide = true;
            break;
          }
        }
      }
    }
    if (collide) {
      vertex_idx(0, 2) = vertex_idx(1, 2) = vertex_idx(2, 2) = vertex_idx(3, 2) = std::max(id_z - 2, vertex_idx(0, 2));
    } else {
      vertex_idx(0, 2) = vertex_idx(1, 2) = vertex_idx(2, 2) = vertex_idx(3, 2) = id_z - 1;
    }

    /*
     * Z- face inflation (bottom side: P5-P6-P7-P8)
     */
    int z_lo = std::max(0, vertex_idx(4, 2) - params_.step_length);
    collide = false;
    for (id_z = vertex_idx(4, 2); id_z >= z_lo; --id_z) {
      if (collide) break;
      for (id_y = vertex_idx(4, 1); id_y <= vertex_idx(5, 1); ++id_y) {
        if (collide) break;
        for (id_x = vertex_idx(4, 0); id_x >= vertex_idx(7, 0); --id_x) {
          if (isOccupied(id_x, id_y, id_z)) {
            collide = true;
            break;
          }
        }
      }
    }

    if (collide) {
      vertex_idx(4, 2) = vertex_idx(5, 2) = vertex_idx(6, 2) = vertex_idx(7, 2) = std::min(id_z + 2, vertex_idx(4, 2));
    } else {
      vertex_idx(4, 2) = vertex_idx(5, 2) = vertex_idx(6, 2) = vertex_idx(7, 2) = id_z + 1;
    }
  }

  bool SFCBoxGenerator::isContains(const Cube& cube1, const Cube& cube2) const
  {
    // Direct implementation from SFCBox isContains function
    // Check if cube1 contains cube2 by comparing vertex positions
    return cube1.vertex(0, 0) >= cube2.vertex(0, 0) && cube1.vertex(0, 1) <= cube2.vertex(0, 1) && cube1.vertex(0, 2) >= cube2.vertex(0, 2) &&
           cube1.vertex(6, 0) <= cube2.vertex(6, 0) && cube1.vertex(6, 1) >= cube2.vertex(6, 1) && cube1.vertex(6, 2) <= cube2.vertex(6, 2);
  }

  void SFCBoxGenerator::corridorSimplify(std::vector<Cube>& cubes)
  {
    // Direct implementation from SFCBox corridorSimplify function
    std::vector<Cube> simplified_cubes;

    // Mark cubes as invalid if they are contained within others
    for (int j = static_cast<int>(cubes.size()) - 1; j >= 0; --j) {
      for (int k = j - 1; k >= 0; --k) {
        if (!cubes[k].valid) {
          continue;
        } else if (isContains(cubes[j], cubes[k])) {
          cubes[k].valid = false;
        }
      }
    }

    // Keep only valid cubes
    for (const auto& cube : cubes) {
      if (cube.valid) {
        simplified_cubes.push_back(cube);
      }
    }

    cubes = simplified_cubes;
  }

  bool SFCBoxGenerator::isOccupied(int x, int y, int z) const
  {
    Eigen::Vector3i grid_idx(x, y, z);
    Eigen::Vector3d pos;
    voxel_map_ptr_->indexToPos(grid_idx, pos);

    // Static obstacle check
    if (voxel_map_ptr_->getDistance(pos) < params_.obstacle_distance_threshold - 1e-3)
      return true;

    // Dynamic obstacle check
    for (const auto& obs : dyna_obstacles_) {
      if ((pos - obs).norm() < params_.dyna_obs_clearance_radius - 1e-3)
        return true;
    }

    return false;
  }

  Eigen::Vector3d SFCBoxGenerator::clampToMap(const Eigen::Vector3d& pt) const
  {
    const double res = voxel_map_ptr_->map_params_.resolution_;
    Eigen::Vector3d clamped = pt;
    clamped[0] = std::max(std::min(pt[0], map_max_boundary_[0] - res), map_min_boundary_[0] + res);
    clamped[1] = std::max(std::min(pt[1], map_max_boundary_[1] - res), map_min_boundary_[1] + res);
    clamped[2] = std::max(std::min(pt[2], map_max_boundary_[2] - res), map_min_boundary_[2] + res);
    return clamped;
  }

  void SFCBoxGenerator::timeAllocation(std::vector<Cube>& cubes)
  {
    if (cubes.empty()) return;

    std::vector<Eigen::Vector3d> points;
    for (const auto& cube : cubes) {
      points.push_back(cube.center);
    }

    double vel = params_.max_vel * 0.6; // Use 60% of max velocity for safety
    double acc = params_.max_acc * 0.6; // Use 60% of max acceleration for safety

    for (size_t k = 0; k < points.size() - 1; ++k) {
      Eigen::Vector3d p0 = points[k];
      Eigen::Vector3d p1 = points[k + 1];
      Eigen::Vector3d d = p1 - p0;
      Eigen::Vector3d v0 = Eigen::Vector3d::Zero(); // Assume zero initial velocity for simplicity

      double D = d.norm();
      double V0 = v0.dot(d / D);
      double aV0 = std::abs(V0);

      double acct = (vel - V0) / acc * ((vel > V0) ? 1 : -1);
      double accd = V0 * acct + (acc * acct * acct / 2) * ((vel > V0) ? 1 : -1);
      double dcct = vel / acc;
      double dccd = acc * dcct * dcct / 2;

      double dtxyz;
      if (D < aV0 * aV0 / (2 * acc)) {
        double t1 = (V0 < 0) ? 2.0 * aV0 / acc : 0.0;
        double t2 = aV0 / acc;
        dtxyz = t1 + t2;
      } else if (D < accd + dccd) {
        double t1 = (V0 < 0) ? 2.0 * aV0 / acc : 0.0;
        double t2 = (-aV0 + std::sqrt(aV0 * aV0 + acc * D - aV0 * aV0 / 2)) / acc;
        double t3 = (aV0 + acc * t2) / acc;
        dtxyz = t1 + t2 + t3;
      } else {
        double t1 = acct;
        double t2 = (D - accd - dccd) / vel;
        double t3 = dcct;
        dtxyz = t1 + t2 + t3;
      }

      cubes[k].t = dtxyz;
    }
  }

} // namespace sfc_box
