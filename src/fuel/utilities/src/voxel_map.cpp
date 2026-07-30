#include "utilities/voxel_map.h"
#include <iostream>

// TODO move functions in here used by the local planners, and the functions those functions use
// TODO verify that getDistWithGrad is correct (take a look at the NOTEs) (update: the gradient can be computed analytically by CasADi, but requires switching from row-major to column-major)
// TODO convert the FUEL code to use column-major

VoxelMap::VoxelMap(const rclcpp::Logger& logger, const utilities::TunningParams& tunning_params) : logger_(logger), dynamic_obs_inflation_(tunning_params.dynamic_obs_inflation)
{
}

// check if pos is within map_min_boundary and map_max_boundary
bool VoxelMap::isInMap(const Eigen::Vector3d& pos) const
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
bool VoxelMap::isInMap(const Eigen::Vector3i& idx) const
{
  if (idx(0) < 0 || idx(1) < 0 || idx(2) < 0)
    return false;
  if (idx(0) > map_params_.map_voxel_num_(0) - 1 ||
      idx(1) > map_params_.map_voxel_num_(1) - 1 ||
      idx(2) > map_params_.map_voxel_num_(2) - 1)
    return false;
  return true;
}

bool VoxelMap::isClear(const Eigen::Vector3d& pos, double margin,
                       const std::vector<Eigen::Vector3d>& dyna_obstacles,
                       double dyna_clearance_radius)
{
  if (!isInMap(pos)) return false;
  if (getDistance(pos) <= margin + 1e-6) return false;

  for (const auto& obs : dyna_obstacles)
    if ((pos - obs).norm() < dyna_clearance_radius) return false;

  return true;
}

// check if each element of idx is between the corresponding values in box_min and box_max
bool VoxelMap::isInBox(const Eigen::Vector3i& idx) const
{
  for (int i = 0; i < 3; i++)
    if (idx(i) < map_params_.box_min_(i) || idx(i) >= map_params_.box_max_(i))
      return false;
  return true;
}

// check if each element of pos is between the corresponding values in box_mind and box_maxd
bool VoxelMap::isInBox(const Eigen::Vector3d& pos) const
{
  for (int i = 0; i < 3; i++)
    if (pos(i) <= map_params_.box_mind_(i) || pos(i) >= map_params_.box_maxd_(i))
      return false;
  return true;
}

// since the internal representation of the map is a 1D vector, this function converts a 3D index to a 1D index
int VoxelMap::toAddress(const int& x, const int& y, const int& z) const
{
  return x * map_params_.map_voxel_num_(1) * map_params_.map_voxel_num_(2) + y * map_params_.map_voxel_num_(2) + z; // !!! row-major
  // return z * map_params_.map_voxel_num_(1) * map_params_.map_voxel_num_(0) + y * map_params_.map_voxel_num_(0) + x; // column-major (which CasADi needs for its interpolant)
}

// same as the above, but takes a fancy Eigen::Vector3i instead
int VoxelMap::toAddress(const Eigen::Vector3i& idx) const
{
  return toAddress(idx(0), idx(1), idx(2));
}

// convert a 3D position to a 3D index in the map
void VoxelMap::posToIndex(const Eigen::Vector3d& pos, Eigen::Vector3i& idx) const
{
  for (int i = 0; i < 3; i++)
    idx(i) = floor((pos(i) - map_params_.map_origin_(i)) * map_params_.resolution_inv_);
}

// convert a 3D index to a 3D position
void VoxelMap::indexToPos(const Eigen::Vector3i& idx, Eigen::Vector3d& pos) const
{
  for (int i = 0; i < 3; i++)
    pos(i) = (idx(i) + 0.5) * map_params_.resolution_ + map_params_.map_origin_(i);
}

void VoxelMap::boundIndex(Eigen::Vector3i& id) const
{
  Eigen::Vector3i id1;
  id1(0) = std::max(std::min(id(0), map_params_.map_voxel_num_(0) - 1), 0);
  id1(1) = std::max(std::min(id(1), map_params_.map_voxel_num_(1) - 1), 0);
  id1(2) = std::max(std::min(id(2), map_params_.map_voxel_num_(2) - 1), 0);
  id = id1;
}

// retrieve map_origin_ and map_size_
void VoxelMap::getRegion(Eigen::Vector3d& origin, Eigen::Vector3d& size) const
{
  origin = map_params_.map_origin_, size = map_params_.map_size_;
}

// returns -1 if not in the map, UNKNOWN if occupancy is below clamp_min_log_, OCCUPIED if occupancy is above min_occupancy_log_, and FREE otherwise !!!
int VoxelMap::getOccupancy(const Eigen::Vector3i& idx) const
{
  std::shared_lock<std::shared_mutex> g(mtx_);
  if (!isInMap(idx))
    return -1;
  double occ = occupancy_buffer_[toAddress(idx)];
  if (occ < map_params_.clamp_min_log_ - 1e-3)
    return UNKNOWN;
  if (occ > map_params_.min_occupancy_log_) return OCCUPIED;
  return FREE;
}

// same as the above, but takes a 3D position instead
int VoxelMap::getOccupancy(const Eigen::Vector3d& pos) const
{
  Eigen::Vector3i idx;
  posToIndex(pos, idx);
  return getOccupancy(idx);
}

// similar to getOccupancy, but with inflation
int VoxelMap::getInflateOccupancy(const Eigen::Vector3i& idx)
{
  std::shared_lock<std::shared_mutex> g(mtx_);
  if (!isInMap(idx)) {
    Eigen::Vector3d pos;
    indexToPos(idx, pos);
    // RCLCPP_INFO(logger_, "Checking inflated occupancy of a voxel outside the map, pos: [%f, %f, %f], idx: [%d, %d, %d], map_dims:[%d, %d,%d]", pos(0), pos(1), pos(2), idx(0), idx(1), idx(2), map_params_.map_voxel_num_(0), map_params_.map_voxel_num_(1), map_params_.map_voxel_num_(2));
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
  std::shared_lock<std::shared_mutex> g(mtx_);
  if (!isInMap(id)) {
    Eigen::Vector3d pos;
    indexToPos(id, pos);
    // RCLCPP_INFO(logger_, "Checking getDistance of a voxel outside the map, pos: [%f, %f, %f], idx: [%d, %d, %d], map_dims: [%d, %d, %d]", pos(0), pos(1), pos(2), id(0), id(1), id(2), map_params_.map_voxel_num_(0), map_params_.map_voxel_num_(1), map_params_.map_voxel_num_(2));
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
  if (!isInMap(pos)) {
    grad.setZero(); // if pos is out of the map, grad is set to zero and 0 is returned
    dist_to_obs = 0.0;
    return;
  }

  // trilinear interpolation
  Eigen::Vector3d pos_m = pos - 0.5 * map_params_.resolution_ * Eigen::Vector3d::Ones();
  Eigen::Vector3i idx;
  posToIndex(pos_m, idx);
  Eigen::Vector3d idx_pos, diff;
  indexToPos(idx, idx_pos);
  diff = (pos - idx_pos) * map_params_.resolution_inv_;

  // expand getDistance() so that the mutex won't be locked and unlocked repeatedly
  std::shared_lock<std::shared_mutex> g(mtx_);
  double values[2][2][2];
  for (int x = 0; x < 2; x++)
    for (int y = 0; y < 2; y++)
      for (int z = 0; z < 2; z++) {
        Eigen::Vector3i current_idx = idx + Eigen::Vector3i(x, y, z);
        // clamp to edge, not getDistance()'s -1 sentinel: near a face idx+1 is out of the map, and blending -1 corrupts both the value and the gradient
        boundIndex(current_idx);
        values[x][y][z] = distance_buffer_[toAddress(current_idx)];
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
  std::unique_lock<std::shared_mutex> g(mtx_);
  occupancy_buffer_ = std::move(occupancy_buffer);
  occupancy_buffer_inflate_ = std::move(occupancy_buffer_inflate);
  distance_buffer_ = std::move(distance_buffer);
  distance_buffer_neg_ = std::move(distance_buffer_neg);
  tmp_buffer1_ = std::vector<double>(map_params_.buffer_size_, 0);
  tmp_buffer2_ = std::vector<double>(map_params_.buffer_size_, 0);
}

void VoxelMap::setLocalMapData(const Eigen::Vector3d& origin,
                               const Eigen::Vector3i& voxel_num,
                               std::vector<double>& occupancy_buffer,
                               std::vector<int8_t>& occupancy_buffer_inflate,
                               std::vector<double>& distance_buffer,
                               std::vector<double>& distance_buffer_neg)
{
  std::unique_lock<std::shared_mutex> g(mtx_);

  // Update sliding-window map params
  map_params_.map_origin_ = origin; // local map origin is the min voxel (not center voxel) of the map
  map_params_.map_voxel_num_ = voxel_num;
  map_params_.map_size_ = voxel_num.cast<double>() * map_params_.resolution_;
  map_params_.map_min_boundary_ = origin;
  map_params_.map_max_boundary_ = origin + map_params_.map_size_;
  map_params_.buffer_size_ = voxel_num(0) * voxel_num(1) * voxel_num(2);
  map_params_.min_esdf_ = Eigen::Vector3i::Zero();
  map_params_.max_esdf_ = voxel_num - Eigen::Vector3i::Ones();
  map_params_.box_min_ = Eigen::Vector3i::Zero();
  map_params_.box_max_ = voxel_num;
  map_params_.box_mind_ = map_params_.map_min_boundary_;
  map_params_.box_maxd_ = map_params_.map_max_boundary_;

  // Update buffers
  occupancy_buffer_ = std::move(occupancy_buffer);
  occupancy_buffer_inflate_ = std::move(occupancy_buffer_inflate);
  distance_buffer_ = std::move(distance_buffer);
  distance_buffer_neg_ = std::move(distance_buffer_neg);
  tmp_buffer1_ = std::vector<double>(map_params_.buffer_size_, 0);
  tmp_buffer2_ = std::vector<double>(map_params_.buffer_size_, 0);
}

bool VoxelMap::getSDFGeometry(Eigen::Vector3i& dims_out, Eigen::Vector3d& first_voxel_centre_out) const
{
  std::shared_lock<std::shared_mutex> g(mtx_);

  const Eigen::Vector3i& map_dims = map_params_.map_voxel_num_;
  for (int dim = 0; dim < 3; dim++) {
    if (map_dims(dim) < 2) {
      RCLCPP_WARN(logger_, "[VoxelMap] Local map degenerate (axis %d has %d voxels < 2) — SDF geometry unavailable", dim, map_dims(dim));
      return false;
    }
  }

  dims_out = map_dims;
  // via indexToPos so the first_voxel_centre_out has a single definition
  indexToPos(Eigen::Vector3i::Zero(), first_voxel_centre_out);
  return true;
}

bool VoxelMap::rowMajorToColumnMajor(std::vector<double>& col_major_vec) const
{
  std::shared_lock<std::shared_mutex> g(mtx_);

  const Eigen::Vector3i& map_dims = map_params_.map_voxel_num_;
  for (int dim = 0; dim < 3; dim++) {
    if (map_dims(dim) < 2) {
      RCLCPP_WARN(logger_, "[VoxelMap] Local map degenerate (axis %d has %d voxels < 2) — SDF unavailable", dim, map_dims(dim));
      return false;
    }
  }

  col_major_vec.resize(distance_buffer_.size());
  for (int z = 0; z < map_dims(2); z++)
    for (int y = 0; y < map_dims(1); y++)
      for (int x = 0; x < map_dims(0); x++)
        col_major_vec[z * map_dims(1) * map_dims(0) + y * map_dims(0) + x] =
          distance_buffer_[x * map_dims(1) * map_dims(2) + y * map_dims(2) + z];
  return true;
}

void VoxelMap::updateMovingObstacles(std::vector<Eigen::Vector3d> positions)
{
  updateOccupancyBuffer(positions);
  updateESDF3d();
}

void VoxelMap::updateOccupancyBuffer(std::vector<Eigen::Vector3d> positions)
{
  std::unique_lock<std::shared_mutex> g(mtx_);

  // for each moving obstacle, inflate its position in the occupancy buffer
  for (const auto& pos : positions) {
    Eigen::Vector3d position(pos[0], pos[1], pos[2]);
    Eigen::Vector3i idx;
    posToIndex(position, idx);

    Eigen::Vector3i inflation_range =
      (dynamic_obs_inflation_ * map_params_.resolution_inv_).array().ceil().cast<int>();

    for (int dx = -inflation_range(0); dx <= inflation_range(0); dx++)
      for (int dy = -inflation_range(1); dy <= inflation_range(1); dy++)
        for (int dz = -inflation_range(2); dz <= inflation_range(2); dz++) {
          Eigen::Vector3i current_idx = idx + Eigen::Vector3i(dx, dy, dz);
          if (isInMap(current_idx)) {
            occupancy_buffer_inflate_[toAddress(current_idx)] = 1; // mark as occupied
          }
        }

    // mark the original position as occupied
    Eigen::Vector3i inflation_range_net =
      (Eigen::Vector3d(0.15, 0.15, 1) * map_params_.resolution_inv_).array().ceil().cast<int>();
    for (int dx = -inflation_range_net(0); dx <= inflation_range_net(0); dx++)
      for (int dy = -inflation_range_net(1); dy <= inflation_range_net(1); dy++)
        for (int dz = -inflation_range_net(2); dz <= inflation_range_net(2); dz++) {
          Eigen::Vector3i current_idx = idx + Eigen::Vector3i(dx, dy, dz);
          if (isInMap(current_idx)) {
            occupancy_buffer_[toAddress(current_idx)] = map_params_.min_occupancy_log_ + 1e-3; // mark as occupied
          }
        }
  }
}

// this is based on the paper "Distance Transforms of Sampled Functions" by Felzenszwalb and Huttenlocher
void VoxelMap::updateESDF3d()
{
  std::unique_lock<std::shared_mutex> g(mtx_);

  for (int x = map_params_.min_esdf_[0]; x <= map_params_.max_esdf_[0]; x++)
    for (int y = map_params_.min_esdf_[1]; y <= map_params_.max_esdf_[1]; y++) {
      fillESDF(
        [&](int z) {
          // the following is the only part that's different from the other branch
          int adr = toAddress(x, y, z);
          bool in_inflated_obstacle = occupancy_buffer_inflate_[adr] == 1;
          bool in_unknown = occupancy_buffer_[adr] < map_params_.clamp_min_log_ - 1e-3;
          return (in_inflated_obstacle || in_unknown ? 0 : std::numeric_limits<double>::max());
        },
        [&](int z, double val) { tmp_buffer1_[toAddress(x, y, z)] = val; },
        map_params_.min_esdf_[2],
        map_params_.max_esdf_[2],
        2);
    }

  // repeat the same steps, but instead loop over x and z and use the buffer
  // that was computed by the above code (i.e., tmp_buffer1_)
  for (int x = map_params_.min_esdf_[0]; x <= map_params_.max_esdf_[0]; x++)
    for (int z = map_params_.min_esdf_[2]; z <= map_params_.max_esdf_[2]; z++)
      fillESDF(
        [&](int y) { return tmp_buffer1_[toAddress(x, y, z)]; },
        [&](int y, double val) { tmp_buffer2_[toAddress(x, y, z)] = val; },
        map_params_.min_esdf_[1],
        map_params_.max_esdf_[1],
        1);

  // same steps again, but loop over y and z and use tmp_buffer2_;
  // since we have been computing the squared distance measured in terms of the side length of
  // a voxel (the resolution), we also have to square root it and multiply it by the resolution
  for (int y = map_params_.min_esdf_[1]; y <= map_params_.max_esdf_[1]; y++)
    for (int z = map_params_.min_esdf_[2]; z <= map_params_.max_esdf_[2]; z++)
      fillESDF(
        [&](int x) { return tmp_buffer2_[toAddress(x, y, z)]; },
        [&](int x, double val) { distance_buffer_[toAddress(x, y, z)] = map_params_.resolution_ * std::sqrt(val); },
        map_params_.min_esdf_[0],
        map_params_.max_esdf_[0],
        0);

  // so far we have only been computing positive values;
  // if we want negative values, set signed_dist_;
  // we do it by treating the free space (everything that isn't an obstacle or unknown
  // territory) as "obstacles" and use the same method as we did for the positive distances

  // loop over x and y
  if (map_params_.signed_dist_) {
    for (int x = map_params_.min_esdf_[0]; x <= map_params_.max_esdf_[0]; x++)
      for (int y = map_params_.min_esdf_[1]; y <= map_params_.max_esdf_[1]; y++)
        fillESDF(
          [&](int z) {
            bool safe = occupancy_buffer_inflate_[toAddress(x, y, z)] == 0;
            return safe ? 0 : std::numeric_limits<double>::max();
          },
          [&](int z, double val) { tmp_buffer1_[toAddress(x, y, z)] = val; },
          map_params_.min_esdf_[2],
          map_params_.max_esdf_[2],
          2);

    // loop over x and z and use tmp_buffer1_
    for (int x = map_params_.min_esdf_[0]; x <= map_params_.max_esdf_[0]; x++)
      for (int z = map_params_.min_esdf_[2]; z <= map_params_.max_esdf_[2]; z++)
        fillESDF(
          [&](int y) { return tmp_buffer1_[toAddress(x, y, z)]; },
          [&](int y, double val) { tmp_buffer2_[toAddress(x, y, z)] = val; },
          map_params_.min_esdf_[1],
          map_params_.max_esdf_[1],
          1);

    // loop over y and z and use tmp_buffer2_
    for (int y = map_params_.min_esdf_[1]; y <= map_params_.max_esdf_[1]; y++)
      for (int z = map_params_.min_esdf_[2]; z <= map_params_.max_esdf_[2]; z++)
        fillESDF(
          [&](int x) { return tmp_buffer2_[toAddress(x, y, z)]; },
          [&](int x, double val) { distance_buffer_neg_[toAddress(x, y, z)] = map_params_.resolution_ * std::sqrt(val); },
          map_params_.min_esdf_[0],
          map_params_.max_esdf_[0],
          0);

    // merge the negative distances with the positive ones
    for (int x = map_params_.min_esdf_(0); x <= map_params_.max_esdf_(0); ++x)
      for (int y = map_params_.min_esdf_(1); y <= map_params_.max_esdf_(1); ++y)
        for (int z = map_params_.min_esdf_[2]; z <= map_params_.max_esdf_[2]; ++z) {
          int idx = toAddress(x, y, z);
          if (distance_buffer_neg_[idx] > 1e-3)
            distance_buffer_[idx] += -distance_buffer_neg_[idx] + map_params_.resolution_;
        }
  }
}

// f_get_val and f_set_val are lambda functions
template <typename F_get_val, typename F_set_val>
void VoxelMap::fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim)
{
  std::vector<int> v(map_params_.map_voxel_num_(dim));
  std::vector<double> z(map_params_.map_voxel_num_(dim) + 1);

  int k = start;
  v[start] = start;
  z[start] = -std::numeric_limits<double>::max();
  z[start + 1] = std::numeric_limits<double>::max();

  for (int q = start + 1; q <= end; q++) {
    k++;
    double s;

    do {
      k--;
      s = ((f_get_val(q) + q * q) - (f_get_val(v[k]) + v[k] * v[k])) / (2 * q - 2 * v[k]);
    } while (s <= z[k]);

    k++;

    v[k] = q;
    z[k] = s;
    z[k + 1] = std::numeric_limits<double>::max();
  }

  k = start;

  for (int q = start; q <= end; q++) {
    while (z[k + 1] < q)
      k++;
    double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
    f_set_val(q, val);
  }
}

void VoxelMap::getSurfInBox(std::vector<Eigen::Vector3d>& points,
                            const Eigen::Vector3d& box_min,
                            const Eigen::Vector3d& box_max,
                            double distance_threshold) const
{
  points.clear();
  points.reserve(500);

  // Snap distance to nearest multiple of resolution for consistency
  double snapped_distance = snapToResolution(distance_threshold);

  std::shared_lock<std::shared_mutex> g(mtx_);

  // Convert bounding box to voxel indices
  Eigen::Vector3i idx_min, idx_max;
  posToIndex(box_min, idx_min);
  posToIndex(box_max, idx_max);

  // Ensure indices are within map bounds
  for (int i = 0; i < 3; i++) {
    idx_min(i) = std::max(0, idx_min(i));
    idx_max(i) = std::min(map_params_.map_voxel_num_(i) - 1, idx_max(i));
  }

  // Iterate through voxels within the bounding box
  for (int x = idx_min(0); x <= idx_max(0); x++) {
    for (int y = idx_min(1); y <= idx_max(1); y++) {
      for (int z = idx_min(2); z <= idx_max(2); z++) {
        Eigen::Vector3i idx(x, y, z);
        int addr = toAddress(idx);

        // Check if distance matches the snapped threshold exactly
        double dist = distance_buffer_[addr];

        // Use exact match for discretized distance (within small epsilon for floating point)
        if (std::abs(dist - snapped_distance) < 1e-3) {
          Eigen::Vector3d pos;
          indexToPos(idx, pos);

          points.push_back(pos);
        }
      }
    }
  }
}

// Helper function to snap distance to nearest multiple of resolution
double VoxelMap::snapToResolution(double distance) const
{
  if (map_params_.resolution_ <= 0) {
    return distance; // Avoid division by zero
  }

  // Round to nearest multiple of resolution
  double multiple = std::round(distance / map_params_.resolution_);
  return multiple * map_params_.resolution_;
}