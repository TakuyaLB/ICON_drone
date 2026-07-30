#pragma once

#include <Eigen/Dense>
#include <Eigen/StdVector>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <mutex>
#include <queue>
#include <shared_mutex>
#include <tuple>

#include "common_types.h"

struct VoxelMapParam {
  Eigen::Vector3d map_origin_, map_size_;               // map_orgin_ is theoretically the same asmap_min_boundary_, and map_size_ is basically useless
  Eigen::Vector3d map_min_boundary_, map_max_boundary_; // the coordinates of the two corners of the map
  Eigen::Vector3i map_voxel_num_;                       // number of voxels in each dimension
  double resolution_, resolution_inv_;                  // the side length of a voxel and its inverse
  Eigen::Vector3i box_min_, box_max_;                   // maximum and minimum indices of a box in each dimension
  Eigen::Vector3d box_mind_, box_maxd_;                 // the coordinates of the two corners of the box

  double obstacles_inflation_;
  double virtual_ceil_height_, ground_height_;
  double default_dist_;

  bool optimistic_, signed_dist_;

  // map fusion
  double p_hit_, p_miss_, p_min_, p_max_, p_occ_;                                           // occupancy probability
  double prob_hit_log_, prob_miss_log_, clamp_min_log_, clamp_max_log_, min_occupancy_log_; // logit， below clamp_min_log_ is UNKNOWN, above min_occupancy_log_ is OCCUPIED, otherwise FREE
  double max_ray_length_;
  double local_bound_inflate_;
  int local_map_margin_;
  double unknown_flag_;

  int buffer_size_;
  Eigen::Vector3i min_esdf_;
  Eigen::Vector3i max_esdf_;

  Eigen::Vector3d local_map_size_;
};

class VoxelMap
{
public:
  VoxelMap(const rclcpp::Logger& logger, const utilities::TunningParams& tunning_params);
  ~VoxelMap() = default;

  enum OCCUPANCY {
    UNKNOWN = 0,
    FREE = 1,
    OCCUPIED = 2
  };

  bool isInMap(const Eigen::Vector3d& pos) const;
  bool isInMap(const Eigen::Vector3i& idx) const;

  bool isClear(const Eigen::Vector3d& pos, double margin, const std::vector<Eigen::Vector3d>& dyna_obstacles = {}, double dyna_clearance_radius = 0.0);

  bool isInBox(const Eigen::Vector3i& idx) const;
  bool isInBox(const Eigen::Vector3d& pos) const;

  int toAddress(const int& x, const int& y, const int& z) const;
  int toAddress(const Eigen::Vector3i& idx) const;

  void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx) const;
  void indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos) const;
  void boundIndex(Eigen::Vector3i& id) const;

  void getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size) const;

  double getResolution() const { return map_params_.resolution_; }
  Eigen::Vector3d getLocalMapSize() const { return map_params_.local_map_size_; }

  int getOccupancy(const Eigen::Vector3i& idx) const;
  int getOccupancy(const Eigen::Vector3d& pos) const;

  int getInflateOccupancy(const Eigen::Vector3i& idx);
  int getInflateOccupancy(const Eigen::Vector3d& pos);

  double getDistance(const Eigen::Vector3d& pos);
  double getDistance(const Eigen::Vector3i& idx);

  void getDistWithGrad(const Eigen::Vector3d& pos, Eigen::Vector3d& grad, double& dist_to_obs);

  void setMapData(std::vector<double>& occupancy_buffer,
                  std::vector<int8_t>& occupancy_buffer_inflate,
                  std::vector<double>& distance_buffer,
                  std::vector<double>& distance_buffer_neg);

  bool rowMajorToColumnMajor(std::vector<double>& col_major_vec) const;
  void setLocalMapData(const Eigen::Vector3d& origin,
                       const Eigen::Vector3i& voxel_num,
                       std::vector<double>& occupancy_buffer,
                       std::vector<int8_t>& occupancy_buffer_inflate,
                       std::vector<double>& distance_buffer,
                       std::vector<double>& distance_buffer_neg);
  bool getSDFGeometry(Eigen::Vector3i& dims_out, Eigen::Vector3d& first_voxel_centre_out) const;
  void updateMovingObstacles(std::vector<Eigen::Vector3d> positions);
  void updateOccupancyBuffer(std::vector<Eigen::Vector3d> positions);
  template <typename F_get_val, typename F_set_val>
  void fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim);
  void updateESDF3d();

  void getSurfInBox(std::vector<Eigen::Vector3d>& points,
                    const Eigen::Vector3d& box_min,
                    const Eigen::Vector3d& box_max,
                    double distance_threshold) const;

private:
  // Helper function to snap distance to nearest multiple of resolution
  double snapToResolution(double distance) const;

public:
  VoxelMapParam map_params_;             // TODO Oliver, please make this private by using getter/setter for access (also do this for the below member variables)
  std::vector<double> occupancy_buffer_; // gives the likelyhood of being occupied by an obstacle; too low of a value is treated as unknown
  std::vector<int8_t> occupancy_buffer_inflate_;
  std::vector<double> distance_buffer_;     // the signed distance field
  std::vector<double> distance_buffer_neg_; // the negative part of the signed distance field
  mutable std::shared_mutex mtx_;
  std::vector<double> tmp_buffer1_;
  std::vector<double> tmp_buffer2_;
  Eigen::Vector3i local_bound_min_, local_bound_max_;
  rclcpp::Logger logger_;
  Eigen::Vector3d dynamic_obs_inflation_;
};
