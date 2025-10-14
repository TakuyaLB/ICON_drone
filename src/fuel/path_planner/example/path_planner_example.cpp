// #include "path_planner/path_planner_api.h"
// #include "potential_field.h"
// #include "rrtstar.h"
// #include "utilities/voxel_map.h"
// #include <Eigen/Eigen>
// #include <astar2.h>
// #include <iostream>
// #include <memory>
// #include <rclcpp/rclcpp.hpp>
// #include <utilities/common_types.h>
// #include <vector>

// // necessary functions for potential Field ESDF
// template <typename F_get_val, typename F_set_val>
// void fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim, VoxelMapParam* mp_)
// {

//   int v[mp_->map_voxel_num_(dim)];
//   double z[mp_->map_voxel_num_(dim) + 1];

//   int k = start;
//   v[start] = start;
//   z[start] = -std::numeric_limits<double>::max();
//   z[start + 1] = std::numeric_limits<double>::max();

//   for (int q = start + 1; q <= end; q++)
//   {
//     k++;
//     double s;

//     do
//     {
//       k--;
//       s = ((f_get_val(q) + q * q) - (f_get_val(v[k]) + v[k] * v[k])) / (2 * q - 2 * v[k]);
//     } while (s <= z[k]);

//     k++;

//     v[k] = q;
//     z[k] = s;
//     z[k + 1] = std::numeric_limits<double>::max();
//   }

//   k = start;

//   for (int q = start; q <= end; q++)
//   {
//     while (z[k + 1] < q)
//       k++;
//     double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
//     f_set_val(q, val);
//   }
// }

// void updateESDF3d(VoxelMap* md_)
// {

//   VoxelMapParam* mp_ = &md_->map_params_;

//   Eigen::Vector3i min_esdf = md_->local_bound_min_;
//   Eigen::Vector3i max_esdf = md_->local_bound_max_;

//   if (mp_->optimistic_)
//   {
//     for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
//       for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
//       {
//         fillESDF(
//           [&](int z)
//           {
//             return md_->occupancy_buffer_inflate_[md_->toAddress(x, y, z)] == 1 ? 0 : std::numeric_limits<double>::max();
//           },
//           [&](int z, double val)
//           { md_->tmp_buffer1_[md_->toAddress(x, y, z)] = val; }, min_esdf[2],
//           max_esdf[2], 2, mp_);
//       }
//   }
//   else
//   {
//     for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
//       for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
//       {
//         fillESDF(
//           [&](int z)
//           {
//             int adr = md_->toAddress(x, y, z);
//             return (md_->occupancy_buffer_inflate_[adr] == 1 ||
//                     md_->occupancy_buffer_[adr] < mp_->clamp_min_log_ - 1e-3)
//                      ? 0
//                      : std::numeric_limits<double>::max();
//           },
//           [&](int z, double val)
//           { md_->tmp_buffer1_[md_->toAddress(x, y, z)] = val; }, min_esdf[2],
//           max_esdf[2], 2, mp_);
//       }
//   }

//   for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
//     for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
//     {
//       fillESDF(
//         [&](int y)
//         { return md_->tmp_buffer1_[md_->toAddress(x, y, z)]; },
//         [&](int y, double val)
//         { md_->tmp_buffer2_[md_->toAddress(x, y, z)] = val; }, min_esdf[1],
//         max_esdf[1], 1, mp_);
//     }
//   for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
//     for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
//     {
//       fillESDF(
//         [&](int x)
//         { return md_->tmp_buffer2_[md_->toAddress(x, y, z)]; },
//         [&](int x, double val)
//         {
//           md_->distance_buffer_[md_->toAddress(x, y, z)] = mp_->resolution_ * std::sqrt(val);
//         },
//         min_esdf[0], max_esdf[0], 0, mp_);
//     }

//   if (mp_->signed_dist_)
//   {
//     // Compute negative distance
//     for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
//       for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
//       {
//         fillESDF(
//           [&](int z)
//           {
//             return md_->occupancy_buffer_inflate_
//                          [x * mp_->map_voxel_num_(1) * mp_->map_voxel_num_(2) +
//                           y * mp_->map_voxel_num_(2) + z] == 0
//                      ? 0
//                      : std::numeric_limits<double>::max();
//           },
//           [&](int z, double val)
//           { md_->tmp_buffer1_[md_->toAddress(x, y, z)] = val; }, min_esdf[2],
//           max_esdf[2], 2, mp_);
//       }
//     for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
//       for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
//       {
//         fillESDF(
//           [&](int y)
//           { return md_->tmp_buffer1_[md_->toAddress(x, y, z)]; },
//           [&](int y, double val)
//           { md_->tmp_buffer2_[md_->toAddress(x, y, z)] = val; }, min_esdf[1],
//           max_esdf[1], 1, mp_);
//       }
//     for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
//       for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
//       {
//         fillESDF(
//           [&](int x)
//           { return md_->tmp_buffer2_[md_->toAddress(x, y, z)]; },
//           [&](int x, double val)
//           {
//             md_->distance_buffer_neg_[md_->toAddress(x, y, z)] = mp_->resolution_ * std::sqrt(val);
//           },
//           min_esdf[0], max_esdf[0], 0, mp_);
//       }
//     // Merge negative distance with positive
//     for (int x = min_esdf(0); x <= max_esdf(0); ++x)
//       for (int y = min_esdf(1); y <= max_esdf(1); ++y)
//         for (int z = min_esdf(2); z <= max_esdf(2); ++z)
//         {
//           int idx = md_->toAddress(x, y, z);
//           if (md_->distance_buffer_neg_[idx] > 0.0)
//             md_->distance_buffer_[idx] += (-md_->distance_buffer_neg_[idx] + mp_->resolution_);
//         }
//   }
// }

// int main()
// {
//   // test the potential field using a voxel map with unit resolution that is 10x10x10 in size
//   VoxelMap map;
//   map.map_params_.map_origin_ = Eigen::Vector3d(0, 0, 0);
//   map.map_params_.map_size_ = Eigen::Vector3d(10, 10, 10);
//   map.map_params_.resolution_ = 1.0;
//   map.map_params_.resolution_inv_ = 1.0;
//   map.map_params_.map_voxel_num_ = Eigen::Vector3i(10, 10, 10);
//   map.map_params_.signed_dist_ = true; // enable signed distance field
//   map.map_params_.map_min_boundary_ = Eigen::Vector3d(0, 0, 0);
//   map.map_params_.map_max_boundary_ = Eigen::Vector3d(10, 10, 10);
//   map.map_params_.box_min_ = Eigen::Vector3i(-1, -1, -1);
//   map.map_params_.box_max_ = Eigen::Vector3i(11, 11, 11);
//   map.map_params_.box_mind_ = Eigen::Vector3d(-1, -1, -1);
//   map.map_params_.box_maxd_ = Eigen::Vector3d(11, 11, 11);
//   map.map_params_.default_dist_ = 10.0;

//   // Initialize all buffers
//   int voxel_count = map.map_params_.map_voxel_num_(0) *
//                     map.map_params_.map_voxel_num_(1) *
//                     map.map_params_.map_voxel_num_(2);
//   map.occupancy_buffer_.resize(voxel_count, 0.0);
//   map.occupancy_buffer_inflate_.resize(voxel_count, 0);
//   map.distance_buffer_.resize(voxel_count, 0.0);
//   map.distance_buffer_neg_.resize(voxel_count, 0.0);
//   map.tmp_buffer1_.resize(voxel_count, 0.0);
//   map.tmp_buffer2_.resize(voxel_count, 0.0);
//   map.local_bound_min_ = Eigen::Vector3i(0, 0, 0);
//   map.local_bound_max_ = Eigen::Vector3i(9, 9, 9);

//   // create a 2x2x2 cube obstacle in the center of the map
//   for (int x = 4; x < 6; ++x)
//   {
//     for (int y = 4; y < 6; ++y)
//       for (int z = 4; z < 6; ++z)
//       {
//         Eigen::Vector3i idx(x, y, z);
//         if (map.isInMap(idx))
//         {
//           int address = map.toAddress(idx);
//           map.occupancy_buffer_[address] = 1.0;       // mark as occupied
//           map.occupancy_buffer_inflate_[address] = 1; // mark as inflated
//         }
//       }
//   }

//   // Set inflation parameters
//   map.map_params_.obstacles_inflation_ = 0; // example inflation radius
//   map.map_params_.local_bound_inflate_ = 0; // example local bound inflation
//   map.map_params_.local_map_margin_ = 1;    // example local map margin
//   map.map_params_.clamp_min_log_ = -2.0;    // example clamp min log
//   map.map_params_.clamp_max_log_ = 3.5;     // example clamp max log

//   // Set optimistic to false for testing
//   map.map_params_.optimistic_ = false;

//   // Set other parameters as needed
//   map.map_params_.p_hit_ = 0.7;
//   map.map_params_.p_miss_ = 0.4;
//   map.map_params_.p_min_ = 0.12;
//   map.map_params_.p_max_ = 0.97;
//   map.map_params_.p_occ_ = 0.65;
//   map.map_params_.prob_hit_log_ = std::log(map.map_params_.p_hit_ / (1 - map.map_params_.p_hit_));
//   map.map_params_.prob_miss_log_ = std::log(map.map_params_.p_miss_ / (1 - map.map_params_.p_miss_));
//   map.map_params_.min_occupancy_log_ = std::log(map.map_params_.p_occ_ / (1 - map.map_params_.p_occ_));
//   map.map_params_.max_ray_length_ = 5.0; // example max ray length
//   map.map_params_.default_dist_ = 10.0;  // example default distance
//   map.map_params_.unknown_flag_ = -1.0;  // example unknown flag

//   std::cout << "Testing VoxelMap ESDF update..." << std::endl;

//   // Update the ESDF
//   updateESDF3d(&map);

//   // Test the potential field with the voxel map
//   std::cout << "Testing PotentialField with VoxelMap..." << std::endl;

//   // Ensure the map is correctly initialized
//   if (map.map_params_.map_voxel_num_(0) != 10 || map.map_params_.map_voxel_num_(1) != 10 || map.map_params_.map_voxel_num_(2) != 10)
//   {
//     std::cerr << "VoxelMap initialization error!" << std::endl;
//     return -1;
//   }

//   // Check if the occupancy buffer is initialized correctly
//   if (map.occupancy_buffer_.size() != voxel_count || map.occupancy_buffer_inflate_.size() != voxel_count)
//   {
//     std::cerr << "Occupancy buffer initialization error!" << std::endl;
//     return -1;
//   }

//   // Check if the distance buffer is initialized correctly
//   if (map.distance_buffer_.size() != voxel_count || map.distance_buffer_neg_.size() != voxel_count)
//   {
//     std::cerr << "Distance buffer initialization error!" << std::endl;
//     return -1;
//   }

//   // Check if the tmp buffers are initialized correctly
//   if (map.tmp_buffer1_.size() != voxel_count || map.tmp_buffer2_.size() != voxel_count)
//   {
//     std::cerr << "Temporary buffer initialization error!" << std::endl;
//     return -1;
//   }

//   // Check if the local bounds are set correctly
//   if (map.local_bound_min_ != Eigen::Vector3i(0, 0, 0) || map.local_bound_max_ != Eigen::Vector3i(9, 9, 9))
//   {
//     std::cerr << "Local bounds initialization error!" << std::endl;
//     return -1;
//   }

//   // Check if the map parameters are set correctly
//   if (map.map_params_.map_origin_ != Eigen::Vector3d(0, 0, 0) || map.map_params_.map_size_ != Eigen::Vector3d(10, 10, 10))
//   {
//     std::cerr << "Map parameters initialization error!" << std::endl;
//     return -1;
//   }

//   // Check if the resolution is set correctly
//   if (map.map_params_.resolution_ != 1.0 || map.map_params_.resolution_inv_ != 1.0)
//   {
//     std::cerr << "Resolution initialization error!" << std::endl;
//     return -1;
//   }

//   // check if the obstacle is correctly set

//   std::cout << "VoxelMap initialization successful!" << std::endl;

//   utilities::AllParams params;
//   rclcpp::Logger logger = rclcpp::get_logger("path_planner_example");
//   auto voxel_map = std::make_shared<VoxelMap>(); // TODO the map is empty here, need to set it up
//   PathPlanner pathPlanner(params, voxel_map, logger);
//   // test out the potential field planner
//   std::cout
//     << "Testing PotentialField..." << std::endl;

//   // example parameters for repulsion
//   // pathPlanner.setPotentialFieldParams(0.20, 0.1, 2.0, 0.8, 0.3, 0.4);

//   // Calculate the navigation field from start to end point
//   Eigen::Vector3d start_pt(1, 1, 1);
//   Eigen::Vector3d end_pt(8, 8, 8);

//   std::vector<Eigen::Vector3d> path;
//   bool success = pathPlanner.getPotentialFieldPath(start_pt, end_pt, path);

//   if (success)
//   {
//     std::cout << "Path found! woohoo" << std::endl;

//     std::cout << "Path has " << path.size() << " waypoints. for real" << std::endl;
//     for (size_t i = 0; i < path.size(); i += 2)
//     {
//       std::cout << "Point: " << path[i].transpose() << std::endl;
//     }
//   }
//   else
//   {
//     std::cout << "No path found." << std::endl;
//   }

//   // Test out the rrtstar planner
//   std::cout << "Testing RRTstar..." << std::endl;
//   pathPlanner.setRRTStarParams(0.5, 0.05, 1.0); // example eta value

//   if (pathPlanner.getRRTPath(start_pt, end_pt, path))
//   {

//     std::cout << "\nPath found with " << path.size() << " waypoints!" << std::endl;

//     for (size_t i = 0; i < path.size(); i++)
//     {
//       const auto& point = path[i];
//       std::cout << "Point: " << point.transpose() << std::endl;

//       // Check occupancy

//       int occupancy = pathPlanner.getInflateOccupancy(point);
//       if (occupancy == 1)
//       {
//         std::cout << " -> OCCUPIED (ERROR!)";
//       }
//       else if (occupancy == 0)
//       {
//         std::cout << " -> free";
//       }
//       else
//       {
//         std::cout << " -> out of bounds (" << occupancy << ")";
//       }
//       std::cout << std::endl;
//     }

//     // Check final point distance to goal
//     Eigen::Vector3d final_point = path.back();
//     double distance_to_goal = (final_point - end_pt).norm();
//     std::cout << "\nFinal point distance to goal: " << distance_to_goal << std::endl;
//     std::cout << "Within goal radius (0.05)? " << (distance_to_goal <= 0.05 ? "YES" : "NO") << std::endl;
//   }
//   else
//   {
//     std::cout << "No path found." << std::endl;
//   }

//   // testing out the A* planner // i dont know how to use this?
//   std::cout << "Testing A*..." << std::endl;

//   pathPlanner.setAStarParams(1.0, 1.0); // example lambda heuristic and resolution
//   // find the path using A*
//   if (pathPlanner.getAstarPath(start_pt, end_pt, path))
//   {
//     std::cout << "\nA* Path found with " << path.size() << " waypoints!" << std::endl;

//     for (size_t i = 0; i < path.size(); i++)
//     {
//       const auto& point = path[i];
//       std::cout << "Point: " << point.transpose() << std::endl;

//       // Check occupancy
//       int occupancy = pathPlanner.getInflateOccupancy(point);
//       if (occupancy == 1)
//       {
//         std::cout << " -> OCCUPIED (ERROR!)";
//       }
//       else if (occupancy == 0)
//       {
//         std::cout << " -> free";
//       }
//       else
//       {
//         std::cout << " -> out of bounds (" << occupancy << ")";
//       }
//     }

//     // Check final point distance to goal
//     Eigen::Vector3d final_point = path.back();
//     double distance_to_goal = (final_point - end_pt).norm();
//     std::cout << "\nFinal point distance to goal: " << distance_to_goal << std::endl;
//     std::cout << "Within goal radius (0.05)? " << (distance_to_goal <= 0.05 ? "YES" : "NO") << std::endl;
//   }
//   else
//   {
//     std::cout << path.size() << std::endl;
//     std::cout << "No path found." << std::endl;
//   }

//   return 0;
// }