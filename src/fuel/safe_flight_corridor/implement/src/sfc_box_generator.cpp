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

    // Set map origin (assuming it's at minimum boundary)
    map_origin_ = map_min_boundary_;

    // Calculate inverse resolution for fast computation
    inv_resolution_ = 1.0 / params_.resolution;

    // Calculate maximum grid indices
    Eigen::Vector3d map_size = map_max_boundary_ - map_min_boundary_;
    max_x_id_ = static_cast<int>(map_size[0] * inv_resolution_);
    max_y_id_ = static_cast<int>(map_size[1] * inv_resolution_);
    max_z_id_ = static_cast<int>(map_size[2] * inv_resolution_);
  }

  bool SFCBoxGenerator::generateSFC(const std::vector<Eigen::Vector3d>& path, std::vector<Cube>& cubes)
  {
    cubes.clear();

    Cube lstcube;

    for (size_t i = 0; i < path.size(); ++i) {
      Eigen::Vector3d pt = clampToMap(path[i]);

      // Generate initial cube around the point
      Cube cube = generateCube(pt);

      // Inflate the cube
      auto result = inflateCube(cube, lstcube);

      if (!result.second) {
        RCLCPP_WARN(logger_, "SFCBoxGenerator: Inflation failed at waypoint %zu at [%.3f, %.3f, %.3f]",
                    i, pt[0], pt[1], pt[2]);
        continue; // Skip this point if inflation failed
      }

      cube = result.first;
      lstcube = cube;
      cubes.push_back(cube);
    }

    // Simplify the corridor by removing redundant cubes
    corridorSimplify(cubes);

    // Allocate time to corridor segments
    timeAllocation(cubes);

    return !cubes.empty();
  }

  bool SFCBoxGenerator::generateSFC(const std::vector<Eigen::Vector3d>& path,
                                    const std::vector<double>& time_segments,
                                    std::vector<Cube>& cubes)
  {
    cubes.clear();

    if (path.empty() || time_segments.size() != path.size()) {
      return false;
    }

    Cube lstcube;

    for (size_t i = 0; i < path.size(); ++i) {
      Eigen::Vector3d pt = clampToMap(path[i]);

      // Generate initial cube around the point
      Cube cube = generateCube(pt);

      // Inflate the cube
      auto result = inflateCube(cube, lstcube);

      if (!result.second) {
        RCLCPP_WARN(logger_, "SFCBoxGenerator: Inflation failed at waypoint %zu", i);
        continue; // Skip this point if inflation failed
      }

      cube = result.first;
      cube.t = time_segments[i]; // Set allocated time
      lstcube = cube;
      cubes.push_back(cube);
    }

    // Simplify the corridor by removing redundant cubes
    corridorSimplify(cubes);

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

    // Clamp point to map boundaries (equivalent to SFCBox's clamping)
    Eigen::Vector3d clamped_pt = clampToMap(pt);

    // Convert to grid coordinates and back (equivalent to SFCBox's LocationToGridIndex/GridIndexToLocation)
    Eigen::Vector3i grid_index = worldToGrid(clamped_pt);
    Eigen::Vector3d pc_coord = gridToWorld(grid_index);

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

  std::pair<Cube, bool> SFCBoxGenerator::inflateCube(const Cube& cube, const Cube& lstcube)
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
      Eigen::Vector3i grid_idx = worldToGrid(vertex_world);
      vertex_idx.row(i) = grid_idx.transpose();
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

    // Y- now is the left side : (p1 -- p4 -- p8 -- p5) face sweep
    // ############################################################################################################

    Eigen::MatrixXi vertex_idx_lst = vertex_idx;

    int iter = 0;
    while (iter < params_.max_inflate_iter) {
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
        vertex_idx(0, 1) = std::min(id_y + 2, vertex_idx(0, 1));
        vertex_idx(3, 1) = std::min(id_y + 2, vertex_idx(3, 1));
        vertex_idx(7, 1) = std::min(id_y + 2, vertex_idx(7, 1));
        vertex_idx(4, 1) = std::min(id_y + 2, vertex_idx(4, 1));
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
        vertex_idx(1, 1) = std::max(id_y - 2, vertex_idx(1, 1));
        vertex_idx(2, 1) = std::max(id_y - 2, vertex_idx(2, 1));
        vertex_idx(6, 1) = std::max(id_y - 2, vertex_idx(6, 1));
        vertex_idx(5, 1) = std::max(id_y - 2, vertex_idx(5, 1));
      } else {
        vertex_idx(1, 1) = vertex_idx(2, 1) = vertex_idx(6, 1) = vertex_idx(5, 1) = id_y - 1;
      }

      /*
       * X+ face inflation (front side: P1-P2-P6-P5)
       */
      int x_lo = std::max(0, vertex_idx(3, 0) - params_.step_length);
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
        vertex_idx(0, 0) = std::max(id_x - 2, vertex_idx(0, 0));
        vertex_idx(1, 0) = std::max(id_x - 2, vertex_idx(1, 0));
        vertex_idx(5, 0) = std::max(id_x - 2, vertex_idx(5, 0));
        vertex_idx(4, 0) = std::max(id_x - 2, vertex_idx(4, 0));
      } else {
        vertex_idx(0, 0) = vertex_idx(1, 0) = vertex_idx(5, 0) = vertex_idx(4, 0) = id_x - 1;
      }

      /*
       * X- face inflation (back side: P4-P3-P7-P8)
       */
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
        vertex_idx(3, 0) = std::min(id_x + 2, vertex_idx(3, 0));
        vertex_idx(2, 0) = std::min(id_x + 2, vertex_idx(2, 0));
        vertex_idx(6, 0) = std::min(id_x + 2, vertex_idx(6, 0));
        vertex_idx(7, 0) = std::min(id_x + 2, vertex_idx(7, 0));
      } else {
        vertex_idx(3, 0) = vertex_idx(2, 0) = vertex_idx(6, 0) = vertex_idx(7, 0) = id_x + 1;
      }

      /*
       * Z+ face inflation (top side: P1-P2-P3-P4)
       */
      collide = false;
      int z_lo = std::max(0, vertex_idx(4, 2) - params_.step_length);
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
        vertex_idx(0, 2) = std::max(id_z - 2, vertex_idx(0, 2));
        vertex_idx(1, 2) = std::max(id_z - 2, vertex_idx(1, 2));
        vertex_idx(2, 2) = std::max(id_z - 2, vertex_idx(2, 2));
        vertex_idx(3, 2) = std::max(id_z - 2, vertex_idx(3, 2));
      } else {
        vertex_idx(0, 2) = vertex_idx(1, 2) = vertex_idx(2, 2) = vertex_idx(3, 2) = id_z - 1;
      }

      /*
       * Z- face inflation (bottom side: P5-P6-P7-P8)
       */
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
        vertex_idx(4, 2) = std::min(id_z + 2, vertex_idx(4, 2));
        vertex_idx(5, 2) = std::min(id_z + 2, vertex_idx(5, 2));
        vertex_idx(6, 2) = std::min(id_z + 2, vertex_idx(6, 2));
        vertex_idx(7, 2) = std::min(id_z + 2, vertex_idx(7, 2));
      } else {
        vertex_idx(4, 2) = vertex_idx(5, 2) = vertex_idx(6, 2) = vertex_idx(7, 2) = id_z + 1;
      }

      // Check if inflation converged (no change in vertex positions)
      if (vertex_idx_lst == vertex_idx) {
        break;
      }

      vertex_idx_lst = vertex_idx;

      // Convert grid indices back to world coordinates
      Eigen::MatrixXd vertex_coord(8, 3);
      for (int i = 0; i < 8; ++i) {
        int index_x = std::max(std::min(vertex_idx(i, 0), max_x_id_ - 1), 0);
        int index_y = std::max(std::min(vertex_idx(i, 1), max_y_id_ - 1), 0);
        int index_z = std::max(std::min(vertex_idx(i, 2), max_z_id_ - 1), 0);

        Eigen::Vector3i index(index_x, index_y, index_z);
        Eigen::Vector3d pos = gridToWorld(index);
        vertex_coord.row(i) = pos;
      }

      cubeMax.setVertex(vertex_coord, params_.resolution);

      // Check if the new cube is contained within the last cube (SFCBox logic)
      if (isContains(lstcube, cubeMax)) {
        return std::make_pair(lstcube, false);
      }

      iter++;
    }

    return std::make_pair(cubeMax, true);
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
    // Convert grid coordinates to world coordinates
    Eigen::Vector3i grid_idx(x, y, z);
    Eigen::Vector3d world_pos = gridToWorld(grid_idx);

    // Check if the position is occupied in the voxel map
    // // Use getOccupancy instead of isOccupied, and check for OCCUPIED state
    // int occupancy = voxel_map_ptr_->getOccupancy(world_pos);
    // if (occupancy == VoxelMap::OCCUPIED || occupancy == VoxelMap::UNKNOWN) {
    //   return true;
    // } else {
    //   return false;
    // }

    // Use getDistance to determine occupancy
    double dist = voxel_map_ptr_->getDistance(world_pos);
    if (dist < params_.obstacle_distance_threshold + 1e-6) {
      return true;
    } else {
      return false;
    }
  }

  Eigen::Vector3i SFCBoxGenerator::worldToGrid(const Eigen::Vector3d& pt) const
  {
    Eigen::Vector3d relative_pos = pt - map_origin_;
    Eigen::Vector3i grid_idx;
    grid_idx[0] = static_cast<int>(std::floor(relative_pos[0] * inv_resolution_));
    grid_idx[1] = static_cast<int>(std::floor(relative_pos[1] * inv_resolution_));
    grid_idx[2] = static_cast<int>(std::floor(relative_pos[2] * inv_resolution_));
    return grid_idx;
  }

  Eigen::Vector3d SFCBoxGenerator::gridToWorld(const Eigen::Vector3i& index) const
  {
    Eigen::Vector3d world_pos;
    world_pos[0] = map_origin_[0] + (index[0] + 0.5) * params_.resolution;
    world_pos[1] = map_origin_[1] + (index[1] + 0.5) * params_.resolution;
    world_pos[2] = map_origin_[2] + (index[2] + 0.5) * params_.resolution;
    return world_pos;
  }

  Eigen::Vector3d SFCBoxGenerator::clampToMap(const Eigen::Vector3d& pt) const
  {
    Eigen::Vector3d clamped = pt;
    clamped[0] = std::max(std::min(pt[0], map_max_boundary_[0] - params_.resolution), map_min_boundary_[0] + params_.resolution);
    clamped[1] = std::max(std::min(pt[1], map_max_boundary_[1] - params_.resolution), map_min_boundary_[1] + params_.resolution);
    clamped[2] = std::max(std::min(pt[2], map_max_boundary_[2] - params_.resolution), map_min_boundary_[2] + params_.resolution);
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
