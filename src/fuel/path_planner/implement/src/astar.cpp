#include "astar.h"
#include <sstream>

using namespace std;
using namespace Eigen;

Astar::Astar(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger)
: logger_(logger)
{
  RCLCPP_INFO(logger_, "A* initialized");
  map_ = map;
  agent_size_ = params.sys_params.agent_size;
  resolution_ = params.path_planner_params.astar_resolution;
  lambda_heu_ = params.path_planner_params.astar_lambda_heu;
  max_search_time_ = params.path_planner_params.astar_max_search_time;
  allocate_num_ = params.path_planner_params.astar_allocate_num;
  dyna_obs_clearance_radius_ = params.path_planner_params.dyna_obs_clearance_radius;
  safety_margin_ = params.path_planner_params.astar_safety_margin;
  astar_clearance_weight_ = params.path_planner_params.astar_clearance_weight;
  astar_clearance_cap_ = params.path_planner_params.astar_clearance_cap;
  astar_clearance_decay_rate_ = params.path_planner_params.astar_clearance_decay_rate;

  tie_breaker_ = 1.0 + 1.0 / 1000;

  /* ---------- map params ---------- */
  this->inv_resolution_ = 1.0 / resolution_;
  origin_.setZero();
  map_size_3d_.setZero();

  path_node_pool_.resize(allocate_num_);
  for (int i = 0; i < allocate_num_; i++) {
    path_node_pool_[i] = new Node;
  }
  use_node_num_ = 0;
  iter_num_ = 0;
  early_terminate_cost_ = 0.0;
  cout << "Path_searching Astar2 init completed" << endl;
}

Astar::~Astar()
{
  for (int i = 0; i < allocate_num_; i++)
    delete path_node_pool_[i];
}

void Astar::setResolution(const double& res)
{
  resolution_ = res;
  this->inv_resolution_ = 1.0 / resolution_;
}

int Astar::search(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt, std::vector<Eigen::Vector3d> dyna_obstacles)
{
  // Refresh map bounds (the local map's origin/size changes every update)
  map_->getRegion(origin_, map_size_3d_);

  // Guard: if the map has zero extent (not yet populated), bail out
  if (map_size_3d_.minCoeff() < 1e-6) {
    RCLCPP_WARN(logger_, "[Astar] Map has zero extent (%.2f, %.2f, %.2f) – skipping planning",
                map_size_3d_.x(), map_size_3d_.y(), map_size_3d_.z());
    return NO_PATH;
  }

  // TODO: Check the dist before calling Astar.
  double dist = map_->getDistance(start_pt);
  if (dist < safety_margin_ + agent_size_ - 1e-6) {
    RCLCPP_INFO(logger_, "Astar fails - current position too close to obstacle: %.2f", dist);
    // return NO_PATH;
  }

  dist = map_->getDistance(end_pt);
  if (dist < safety_margin_ + agent_size_ - 1e-6) {
    RCLCPP_INFO(logger_, "Astar fails - target too close to obstacle: %.2f", dist);
    // return NO_PATH;
  }

  NodePtr cur_node = path_node_pool_[0];
  cur_node->parent = NULL;
  cur_node->position = start_pt;
  posToIndex(start_pt, cur_node->index);
  cur_node->g_score = 0.0;
  cur_node->f_score = lambda_heu_ * getDiagHeu(cur_node->position, end_pt);

  Eigen::Vector3i end_index;
  posToIndex(end_pt, end_index);

  open_set_.push(cur_node);
  open_set_map_.insert(make_pair(cur_node->index, cur_node));
  use_node_num_ += 1;

  const auto t1 = rclcpp::Clock(RCL_ROS_TIME).now();

  /* ---------- search loop ---------- */
  while (!open_set_.empty()) {
    cur_node = open_set_.top();
    bool reach_end = abs(cur_node->index(0) - end_index(0)) <= 1 &&
                     abs(cur_node->index(1) - end_index(1)) <= 1 && abs(cur_node->index(2) - end_index(2)) <= 1;
    if (reach_end) {
      backtrack(cur_node, end_pt);
      // RCLCPP_INFO(logger_, "Astar success, path size: %d", static_cast<int>(path_nodes_.size()));
      return REACH_END;
    }

    // Early termination if time up
    if ((rclcpp::Clock(RCL_ROS_TIME).now() - t1).seconds() > max_search_time_) {
      early_terminate_cost_ = cur_node->g_score + getDiagHeu(cur_node->position, end_pt);
      RCLCPP_INFO(logger_, "Astar failed, time up");
      return NO_PATH;
    }

    open_set_.pop();
    open_set_map_.erase(cur_node->index);
    close_set_map_.insert(make_pair(cur_node->index, 1));
    iter_num_ += 1;

    Eigen::Vector3d cur_pos = cur_node->position;
    Eigen::Vector3d nbr_pos;
    Eigen::Vector3d step;

    for (double dx = -resolution_; dx <= resolution_ + 1e-3; dx += resolution_)
      for (double dy = -resolution_; dy <= resolution_ + 1e-3; dy += resolution_)
        for (double dz = -resolution_; dz <= resolution_ + 1e-3; dz += resolution_) {
          step << dx, dy, dz;
          if (step.norm() < 1e-3)
            continue;
          nbr_pos = cur_pos + step;
          // Check safety using distance-based validation
          if (!isPositionValid(nbr_pos))
            continue;

          bool safe = true;
          Vector3d dir = nbr_pos - cur_pos;
          double len = dir.norm();
          dir.normalize();
          for (double l = 0.1; l < len; l += 0.1) {
            Vector3d ckpt = cur_pos + l * dir;
            if (!isPositionValid(ckpt)) {
              safe = false;
              break;
            }
          }
          if (!safe)
            continue;

          // Check not in close set
          Eigen::Vector3i nbr_idx;
          posToIndex(nbr_pos, nbr_idx);
          if (close_set_map_.find(nbr_idx) != close_set_map_.end())
            continue;

          NodePtr neighbor;
          double tmp_g_score = step.norm() + cur_node->g_score + clearanceCost(nbr_pos, dyna_obstacles);
          auto node_iter = open_set_map_.find(nbr_idx);
          if (node_iter == open_set_map_.end()) {
            neighbor = path_node_pool_[use_node_num_];
            use_node_num_ += 1;
            if (use_node_num_ == allocate_num_) {
              RCLCPP_INFO(logger_, "Astar failed, run out of node pool");
              return NO_PATH;
            }
            neighbor->index = nbr_idx;
            neighbor->position = nbr_pos;
          } else if (tmp_g_score < node_iter->second->g_score) {
            neighbor = node_iter->second;
          } else
            continue;

          neighbor->parent = cur_node;
          neighbor->g_score = tmp_g_score;
          neighbor->f_score = tmp_g_score + lambda_heu_ * getDiagHeu(nbr_pos, end_pt);
          open_set_.push(neighbor);
          open_set_map_[nbr_idx] = neighbor;
        }
  }
  // cout << "open set empty, no path!" << endl;
  // cout << "use node num: " << use_node_num_ << endl;
  // cout << "iter num: " << iter_num_ << endl;
  RCLCPP_INFO(logger_, "Astar failed, no path found");
  return NO_PATH;
}

double Astar::getEarlyTerminateCost()
{
  return early_terminate_cost_;
}

void Astar::reset()
{
  open_set_map_.clear();
  close_set_map_.clear();
  path_nodes_.clear();

  std::priority_queue<NodePtr, std::vector<NodePtr>, NodeComparator0> empty_queue;
  open_set_.swap(empty_queue);
  for (int i = 0; i < use_node_num_; i++) {
    path_node_pool_[i]->parent = NULL;
  }
  use_node_num_ = 0;
  iter_num_ = 0;
}

double Astar::pathLength(const vector<Eigen::Vector3d>& path)
{
  double length = 0.0;
  if (path.size() < 2)
    return length;
  for (int i = 0; i < path.size() - 1; ++i)
    length += (path[i + 1] - path[i]).norm();
  return length;
}

void Astar::backtrack(const NodePtr& end_node, const Eigen::Vector3d& end)
{
  path_nodes_.push_back(end);
  path_nodes_.push_back(end_node->position);
  NodePtr cur_node = end_node;
  while (cur_node->parent != NULL) {
    cur_node = cur_node->parent;
    path_nodes_.push_back(cur_node->position);
  }
  reverse(path_nodes_.begin(), path_nodes_.end());
}

std::vector<Eigen::Vector3d> Astar::getPath()
{
  return path_nodes_;
}

double Astar::clearanceCost(const Eigen::Vector3d& pos, std::vector<Eigen::Vector3d> dyna_obstacles)
{
  double cost = 0.0;

  // static obstacles
  double dist_static_obs = map_->getDistance(pos);
  cost += astar_clearance_weight_ * std::exp(-astar_clearance_decay_rate_ * dist_static_obs);

  // dynamic obstacles
  for (const auto& o : dyna_obstacles) {
    Eigen::Vector3d obs(o[0], o[1], o[2]);
    double d = (pos - obs).norm();

    if (d < dyna_obs_clearance_radius_) {
      cost += astar_clearance_weight_ * std::exp(-astar_clearance_decay_rate_ * d);
    }
  }

  return std::min(cost, astar_clearance_cap_);
}

double Astar::getDiagHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2)
{
  double dx = fabs(x1(0) - x2(0));
  double dy = fabs(x1(1) - x2(1));
  double dz = fabs(x1(2) - x2(2));
  double h;
  double diag = min(min(dx, dy), dz);
  dx -= diag;
  dy -= diag;
  dz -= diag;

  if (dx < 1e-4) {
    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dy, dz) + 1.0 * abs(dy - dz);
  }
  if (dy < 1e-4) {
    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dz) + 1.0 * abs(dx - dz);
  }
  if (dz < 1e-4) {
    h = 1.0 * sqrt(3.0) * diag + sqrt(2.0) * min(dx, dy) + 1.0 * abs(dx - dy);
  }
  return tie_breaker_ * h;
}

double Astar::getManhHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2)
{
  double dx = fabs(x1(0) - x2(0));
  double dy = fabs(x1(1) - x2(1));
  double dz = fabs(x1(2) - x2(2));
  return tie_breaker_ * (dx + dy + dz);
}

double Astar::getEuclHeu(const Eigen::Vector3d& x1, const Eigen::Vector3d& x2)
{
  return tie_breaker_ * (x2 - x1).norm();
}

std::vector<Eigen::Vector3d> Astar::getVisited()
{
  vector<Eigen::Vector3d> visited;
  for (int i = 0; i < use_node_num_; ++i)
    visited.push_back(path_node_pool_[i]->position);
  return visited;
}

void Astar::posToIndex(const Eigen::Vector3d& pt, Eigen::Vector3i& idx)
{
  idx = ((pt - origin_) * inv_resolution_).array().floor().cast<int>();
}

bool Astar::isPositionValid(const Eigen::Vector3d& pos)
{
  // Check if position is within map bounds
  if (!map_->isInBox(pos))
    return false;

  double dist = map_->getDistance(pos);
  if (dist < safety_margin_ + agent_size_ + 1e-6) {
    return false;
  } else {
    return true;
  }
}
