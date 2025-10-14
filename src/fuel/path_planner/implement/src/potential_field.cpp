#include "potential_field.h"

PotentialField::PotentialField(const std::shared_ptr<VoxelMap> mapInput, const rclcpp::Logger& logger, const utilities::AllParams& params)
: map_(mapInput),
  logger_(logger),
  influence_margin_(params.path_planner_params.pot_field_influence_margin),
  static_safety_margin_(params.path_planner_params.pot_field_static_safety_margin),
  circulation_gain_(params.path_planner_params.pot_field_circulation_gain),
  agent_size_(params.sys_params.agent_size),
  pf_step_size_(params.path_planner_params.pot_field_step_size),
  smoothing_radius_(params.path_planner_params.pot_field_smoothing_radius),
  goal_threshold_(params.tunning_params.target_reached_tolerance),
  MAX_ITER_(params.path_planner_params.pot_field_max_iter)
{
  mapInput->getRegion(origin_, map_size_);
}

bool PotentialField::calcNavField(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt, std::vector<Eigen::Vector3d>& path)
{
  path_.clear();

  Eigen::Vector3d cur_pt = start_pt;
  path_.push_back(cur_pt);
  int ite = 0;
  while ((cur_pt - end_pt).norm() > goal_threshold_)
  {
    Eigen::Vector3d attrction_field = calcAtt(cur_pt, end_pt);
    Eigen::Vector3d repulse_field_conservative = calcRepConservative(cur_pt);
    // repulse_field_conservative = Eigen::Vector3d::Zero(); // Disable conservative field for testing !!!
    Eigen::Vector3d repulse_field_non_conservative = calcRepNonConservative(cur_pt);
    // repulse_field_non_conservative = Eigen::Vector3d::Zero(); // Disable non-conservative field for testing !!!
    Eigen::Vector3d new_pt = cur_pt + pf_step_size_ * (attrction_field + repulse_field_conservative + repulse_field_non_conservative);

    // if (map_->getInflateOccupancy(new_pt) == 1)
    // {
    //   RCLCPP_INFO(logger_, "Collision detected at: [%f, %f, %f]", new_pt[0], new_pt[1], new_pt[2]);
    //   return false;
    // }

    path_.push_back(new_pt);
    cur_pt = new_pt;

    ++ite;

    if (ite >= MAX_ITER_)
    {
      RCLCPP_WARN(logger_, "Potential Field reached max iterations, failed to find path");
      return false;
    }
  }

  // RCLCPP_INFO(logger_, "getPotentialFieldPath succeeded with path size: %zu", path_.size());
  path = path_;
  return true;
}

Eigen::Vector3d PotentialField::calcAtt(const Eigen::Vector3d& cur_pt, const Eigen::Vector3d end_pt)
{
  return (end_pt - cur_pt) / std::max((end_pt - cur_pt).norm(), smoothing_radius_);
}

Eigen::Vector3d PotentialField::calcRepConservative(const Eigen::Vector3d& cur_pt)
{
  Eigen::Vector3d grad; // gradient of the sdf at cur_pt
  double sdf;           // distance to the nearest obstacle at cur_pt
  map_->getDistWithGrad(cur_pt, grad, sdf);
  double sdf_debug = map_->getDistance(cur_pt);

  // RCLCPP_INFO(logger_, "sdf: %.2f, sdf_debug: %.2f, grad: %.2f, %.2f, %.2f, at point: [%f, %f, %f]", sdf, sdf_debug, grad[0], grad[1], grad[2], cur_pt[0], cur_pt[1], cur_pt[2]);
  double dist_to_obs = sdf - agent_size_; // This is "ζoj - agent_size_"

  if (dist_to_obs > influence_margin_)
  {
    // RCLCPP_INFO(logger_, "distance to obstacle larger than influence margin at: [%f, %f, %f]", cur_pt[0], cur_pt[1], cur_pt[2]);
    return Eigen::Vector3d::Zero(); // if outside the influence margin or inside the obstacle, no repulsive force
  }
  if (dist_to_obs < 0)
  {
    return Eigen::Vector3d::Zero(); // if outside the influence margin or inside the obstacle, no repulsive force
  }

  double numerator = influence_margin_ - dist_to_obs;             // ζoj - Cj(pvi)
  double denominator = influence_margin_ - static_safety_margin_; // ζoj - δoj
  if (grad.norm() < 1e-6 || denominator < 1e-6)
  {
    return Eigen::Vector3d::Zero();
  }

  return std::max(numerator / denominator, 0.0) * (grad) / grad.norm();
}

Eigen::Vector3d PotentialField::calcRepNonConservative(const Eigen::Vector3d& cur_pt)
{
  Eigen::Vector3d grad;
  double sdf;
  map_->getDistWithGrad(cur_pt, grad, sdf);
  double dist_to_obs = sdf - agent_size_;

  if (dist_to_obs > influence_margin_ || dist_to_obs < 0)
  {
    return Eigen::Vector3d::Zero();
  }

  Eigen::Vector3d circulation;
  circulation[0] = grad[1] - grad[2];  // y - z
  circulation[1] = -grad[0] + grad[2]; // -x + z
  circulation[2] = grad[0] - grad[1];  // x - y

  if (!circulation.allFinite() || circulation.norm() < 1e-6)
  {
    return Eigen::Vector3d::Zero();
  }

  return circulation_gain_ * circulation / std::max(circulation.norm(), smoothing_radius_);
}
