#pragma once

#include <Eigen/Dense>
#include <Eigen/StdVector>

#include <memory>
#include <mutex>
#include <queue>
#include <tuple>

struct VoxelMapParam
{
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
};

class VoxelMap
{
public:
  VoxelMap() = default;

  VoxelMap(VoxelMap&& other) noexcept
  : map_params_(std::move(other.map_params_)),
    occupancy_buffer_(std::move(other.occupancy_buffer_)),
    occupancy_buffer_inflate_(std::move(other.occupancy_buffer_inflate_)),
    distance_buffer_(std::move(other.distance_buffer_)),
    distance_buffer_neg_(std::move(other.distance_buffer_neg_)),
    tmp_buffer1_(std::move(other.tmp_buffer1_)),
    tmp_buffer2_(std::move(other.tmp_buffer2_)),
    local_bound_min_(std::move(other.local_bound_min_)),
    local_bound_max_(std::move(other.local_bound_max_))
  {
    // Note: mtx_ is default-constructed (can't move a mutex)
    // The moved-from object keeps its mutex in a valid state
  }

  // MOVE assignment operator (for completeness)
  VoxelMap& operator=(VoxelMap&& other) noexcept
  {
    if (this != &other)
    {
      // Lock both objects to ensure thread safety during move
      std::lock(mtx_, other.mtx_);
      std::lock_guard<std::mutex> lock1(mtx_, std::adopt_lock);
      std::lock_guard<std::mutex> lock2(other.mtx_, std::adopt_lock);

      // Move all the data members
      map_params_ = std::move(other.map_params_);
      occupancy_buffer_ = std::move(other.occupancy_buffer_);
      occupancy_buffer_inflate_ = std::move(other.occupancy_buffer_inflate_);
      distance_buffer_ = std::move(other.distance_buffer_);
      distance_buffer_neg_ = std::move(other.distance_buffer_neg_);
      tmp_buffer1_ = std::move(other.tmp_buffer1_);
      tmp_buffer2_ = std::move(other.tmp_buffer2_);
      local_bound_min_ = std::move(other.local_bound_min_);
      local_bound_max_ = std::move(other.local_bound_max_);
    }

    return *this;
  }

  // Destructor
  ~VoxelMap() = default;

  enum OCCUPANCY
  {
    UNKNOWN,
    FREE,
    OCCUPIED
  };

  bool isInMap(const Eigen::Vector3d& pos);
  bool isInMap(const Eigen::Vector3i& idx);

  bool isInBox(const Eigen::Vector3i& idx);
  bool isInBox(const Eigen::Vector3d& pos);

  int toAddress(const int& x, const int& y, const int& z);
  int toAddress(const Eigen::Vector3i& idx);

  void posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx);
  void indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos);

  void getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size);

  int getOccupancy(const Eigen::Vector3i& idx);
  int getOccupancy(const Eigen::Vector3d& pos);

  int getInflateOccupancy(const Eigen::Vector3i& idx);
  int getInflateOccupancy(const Eigen::Vector3d& pos);

  double getDistance(const Eigen::Vector3d& pos);
  double getDistance(const Eigen::Vector3i& idx);

  double getDistWithGrad(const Eigen::Vector3d& pos, Eigen::Vector3d& grad);

  void setOccupancyMap(std::vector<double>& map);
  void setSDFMap(std::vector<double>& map);

  std::vector<double>& getRawSDFMap();

public:
  VoxelMapParam map_params_;             // TODO Oliver, please make this private by using getter/setter for access (also do this for the below member variables)
  std::vector<double> occupancy_buffer_; // gives the likelyhood of being occupied by an obstacle; too low of a value is treated as unknown
  std::vector<int8_t> occupancy_buffer_inflate_;
  std::vector<double> distance_buffer_;     // the signed distance field
  std::vector<double> distance_buffer_neg_; // the negative part of the signed distance field
  std::mutex mtx_;
  std::vector<double> tmp_buffer1_;
  std::vector<double> tmp_buffer2_;
  Eigen::Vector3i local_bound_min_, local_bound_max_;
};
