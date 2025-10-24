#include "utilities/voxel_map.h"
#include <iostream>

// TODO move functions in here used by the local planners, and the functions those functions use
// TODO verify that getDistWithGrad is correct (take a look at the NOTEs) (update: the gradient can be computed analytically by CasADi, but requires switching from row-major to column-major)
// TODO convert the FUEL code to use column-major

VoxelMap::VoxelMap(const rclcpp::Logger& logger) : logger_(logger)
{
}

// check if pos is within map_min_boundary and map_max_boundary
bool VoxelMap::isInMap(const Eigen::Vector3d& pos)
{
  if (pos(0) < map_params_.map_min_boundary_(0) + 1e-4 ||
      pos(1) < map_params_.map_min_boundary_(1) + 1e-4 ||
      pos(2) < map_params_.map_min_boundary_(2) + 1e-4)
    return false;
  if (pos(0) > map_params_.map_max_boundary_(0) - 1e-4 ||
      pos(1) > map_params_.map_max_boundary_(1) - 1e-4 ||
      pos(2) > map_params_.map_max_boundary_(2) - 1e-4)
    return false;
  return true;
}

// check if each element of idx is nonnegative and less than the corresponding value in map_voxel_num
bool VoxelMap::isInMap(const Eigen::Vector3i& idx)
{
  if (idx(0) < 0 || idx(1) < 0 || idx(2) < 0)
    return false;
  if (idx(0) > map_params_.map_voxel_num_(0) - 1 ||
      idx(1) > map_params_.map_voxel_num_(1) - 1 ||
      idx(2) > map_params_.map_voxel_num_(2) - 1)
    return false;
  return true;
}

// check if each element of idx is between the corresponding values in box_min and box_max
bool VoxelMap::isInBox(const Eigen::Vector3i& idx)
{
  for (int i = 0; i < 3; i++)
    if (idx(i) < map_params_.box_min_(i) || idx(i) >= map_params_.box_max_(i))
      return false;
  return true;
}

// check if each element of pos is between the corresponding values in box_mind and box_maxd
bool VoxelMap::isInBox(const Eigen::Vector3d& pos)
{
  for (int i = 0; i < 3; i++)
    if (pos(i) <= map_params_.box_mind_(i) || pos(i) >= map_params_.box_maxd_(i))
      return false;
  return true;
}

// since the internal representation of the map is a 1D vector, this function converts a 3D index to a 1D index
int VoxelMap::toAddress(const int& x, const int& y, const int& z)
{
  return x * map_params_.map_voxel_num_(1) * map_params_.map_voxel_num_(2) + y * map_params_.map_voxel_num_(2) + z; // !!! row-major
  // return z * map_params_.map_voxel_num_(1) * map_params_.map_voxel_num_(0) + y * map_params_.map_voxel_num_(0) + x; // column-major (which CasADi needs for its interpolant)
}

// same as the above, but takes a fancy Eigen::Vector3i instead
int VoxelMap::toAddress(const Eigen::Vector3i& idx)
{
  return toAddress(idx(0), idx(1), idx(2));
}

// convert a 3D position to a 3D index in the map
void VoxelMap::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx)
{
  for (int i = 0; i < 3; i++)
    idx(i) = floor((pos(i) - map_params_.map_origin_(i)) * map_params_.resolution_inv_);
}

// convert a 3D index to a 3D position
void VoxelMap::indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos)
{
  for (int i = 0; i < 3; i++)
    pos(i) = (idx(i) + 0.5) * map_params_.resolution_ + map_params_.map_origin_(i);
}

// retrieve map_origin_ and map_size_
void VoxelMap::getRegion(Eigen::Vector3d& origin, Eigen::Vector3d& size)
{
  origin = map_params_.map_origin_, size = map_params_.map_size_;
}

// returns -1 if not in the map, UNKNOWN if occupancy is below clamp_min_log_, OCCUPIED if occupancy is above min_occupancy_log_, and FREE otherwise !!!
int VoxelMap::getOccupancy(const Eigen::Vector3i& idx)
{
  std::lock_guard<std::mutex> g(mtx_);
  if (!isInMap(idx))
    return -1;
  double occ = occupancy_buffer_[toAddress(idx)];
  if (occ < map_params_.clamp_min_log_ - 1e-3)
    return UNKNOWN;
  if (occ > map_params_.min_occupancy_log_) return OCCUPIED;
  return FREE;
}

// same as the above, but takes a 3D position instead
int VoxelMap::getOccupancy(const Eigen::Vector3d& pos)
{
  Eigen::Vector3i idx;
  posToIndex(pos, idx);
  return getOccupancy(idx);
}

// similar to getOccupancy, but with inflation
int VoxelMap::getInflateOccupancy(const Eigen::Vector3i& idx)
{
  if (!isInMap(idx))
  {
    Eigen::Vector3d pos;
    indexToPos(idx, pos);
    RCLCPP_INFO(logger_, "Checking inflated occupancy of a voxel outside the map, pos: [%f, %f, %f], idx: [%d, %d, %d]", pos(0), pos(1), pos(2), idx(0), idx(1), idx(2));
    return -1;
  }
  return int(occupancy_buffer_inflate_[toAddress(idx)]);
}

int VoxelMap::getInflateOccupancy(const Eigen::Vector3d& pos)
{
  Eigen::Vector3i idx;
  posToIndex(pos, idx);
  return getInflateOccupancy(idx);
}

// returns -1 if not in the map, otherwise returns the signed distance
double VoxelMap::getDistance(const Eigen::Vector3i& id)
{
  std::lock_guard<std::mutex> g(mtx_);
  if (!isInMap(id))
  {
    Eigen::Vector3d pos;
    indexToPos(id, pos);
    RCLCPP_INFO(logger_, "Checking getDistance of a voxel outside the map, pos: [%f, %f, %f], idx: [%d, %d, %d]", pos(0), pos(1), pos(2), id(0), id(1), id(2));
    return -1;
  }

  double dist = distance_buffer_[toAddress(id)];
  return dist;
}

// same as the above, but takes a 3D position instead
double VoxelMap::getDistance(const Eigen::Vector3d& pos)
{
  Eigen::Vector3i idx;
  posToIndex(pos, idx);
  return getDistance(idx);
}

// returns the signed distance field and assigns the gradient to grad using trilinear interpolation;
void VoxelMap::getDistWithGrad(const Eigen::Vector3d& pos, Eigen::Vector3d& grad, double& dist_to_obs)
{
  if (!isInMap(pos))
  {
    grad.setZero(); // if pos is out of the map, grad is set to zero and 0 is returned
    dist_to_obs = 0.0;
  }

  // trilinear interpolation
  Eigen::Vector3d pos_m = pos - 0.5 * map_params_.resolution_ * Eigen::Vector3d::Ones();
  Eigen::Vector3i idx;
  posToIndex(pos_m, idx);
  Eigen::Vector3d idx_pos, diff;
  indexToPos(idx, idx_pos);
  diff = (pos - idx_pos) * map_params_.resolution_inv_;

  // expand getDistance() so that the mutex won't be locked and unlocked repeatedly
  std::lock_guard<std::mutex> g(mtx_);
  double values[2][2][2];
  for (int x = 0; x < 2; x++)
    for (int y = 0; y < 2; y++)
      for (int z = 0; z < 2; z++)
      {
        Eigen::Vector3i current_idx = idx + Eigen::Vector3i(x, y, z);
        if (isInMap(current_idx))
          values[x][y][z] = distance_buffer_[toAddress(current_idx)];
        else
          values[x][y][z] = -1.0;
      }

  // interpolate along the x-axis
  double v00 = (1 - diff[0]) * values[0][0][0] + diff[0] * values[1][0][0];
  double v01 = (1 - diff[0]) * values[0][0][1] + diff[0] * values[1][0][1];
  double v10 = (1 - diff[0]) * values[0][1][0] + diff[0] * values[1][1][0];
  double v11 = (1 - diff[0]) * values[0][1][1] + diff[0] * values[1][1][1];
  // interpolate along the y-axis
  double v0 = (1 - diff[1]) * v00 + diff[1] * v10;
  double v1 = (1 - diff[1]) * v01 + diff[1] * v11;
  // interpolate along the z-axis
  dist_to_obs = (1 - diff[2]) * v0 + diff[2] * v1;

  // compute the z gradient with the values interpolated along the x- and y-axes (needs no interpolation)
  grad[2] = (v1 - v0) * map_params_.resolution_inv_;
  // compute the y gradient with values interpolated along the x-axis using linear interpolation along the z-axis
  grad[1] = ((1 - diff[2]) * (v10 - v00) + diff[2] * (v11 - v01)) * map_params_.resolution_inv_;
  // compute the x gradient with the uninterpolated values using bilinear interpolation along the y- and z-axes
  grad[0] = (1 - diff[2]) * (1 - diff[1]) * (values[1][0][0] - values[0][0][0]);
  grad[0] += (1 - diff[2]) * diff[1] * (values[1][1][0] - values[0][1][0]);
  grad[0] += diff[2] * (1 - diff[1]) * (values[1][0][1] - values[0][0][1]);
  grad[0] += diff[2] * diff[1] * (values[1][1][1] - values[0][1][1]);
  grad[0] *= map_params_.resolution_inv_;
}

void VoxelMap::setMapData(std::vector<double>& occupancy_buffer,
                          std::vector<int8_t>& occupancy_buffer_inflate,
                          std::vector<double>& distance_buffer,
                          std::vector<double>& distance_buffer_neg)
{
  std::lock_guard<std::mutex> g(mtx_);
  occupancy_buffer_ = std::move(occupancy_buffer);
  occupancy_buffer_inflate_ = std::move(occupancy_buffer_inflate);
  distance_buffer_ = std::move(distance_buffer);
  distance_buffer_neg_ = std::move(distance_buffer_neg);
}

std::vector<double>& VoxelMap::getRawSDFMap()
{
  std::lock_guard<std::mutex> g(mtx_);
  return distance_buffer_;
}

// row major:    first traverse the z axis, then y, then x
// column major: first traverse the x axis, then y, then z
std::vector<double> VoxelMap::rowMajorToColumnMajor(
  std::vector<double>& row_major_vec, std::shared_ptr<VoxelMap> voxel_map_ptr)
{
  std::vector<double> col_major_vec(row_major_vec.size());
  Eigen::Vector3i map_dims = voxel_map_ptr->map_params_.map_voxel_num_;
  for (int z = 0; z < map_dims(2); z++)
    for (int y = 0; y < map_dims(1); y++)
      for (int x = 0; x < map_dims(0); x++)
        col_major_vec[z * map_dims(1) * map_dims(0) + y * map_dims(0) + x] =
          row_major_vec[x * map_dims(1) * map_dims(2) + y * map_dims(2) + z];
  return col_major_vec;
}