#include "potential_field.h"

bool PotentialField::calcNavField(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt)
{
  path_.clear();

  Eigen::Vector3d cur_pt = start_pt;
  path_.push_back(cur_pt);
  int ite = 0;
  while ((cur_pt - end_pt).norm() > goal_threshold_)
  {
    Eigen::Vector3d attrction_field = calcAtt(cur_pt, end_pt);

    // RCLCPP_INFO(logger_, "Iteration: %d, Current Position: [%f, %f, %f], Attraction Field: [%f, %f, %f]",
    //             ite, cur_pt[0], cur_pt[1], cur_pt[2], attrction_field[0], attrction_field[1], attrction_field[2]);
    Eigen::Vector3d repulse_field_conservative = calcRepConservative(cur_pt);
    Eigen::Vector3d repulse_field_non_conservative = calcRepNonConservative(cur_pt);
    // RCLCPP_INFO(logger_, "  Repulsive Field Conservative: [%f, %f, %f], Non-Conservative: [%f, %f, %f]",
    //             repulse_field_conservative[0], repulse_field_conservative[1], repulse_field_conservative[2],
    //             repulse_field_non_conservative[0], repulse_field_non_conservative[1], repulse_field_non_conservative[2]);

    Eigen::Vector3d new_pt = cur_pt + pf_step_size_ * (attrction_field + repulse_field_conservative + repulse_field_non_conservative);

    // RCLCPP_INFO(logger_, "  New Position: [%f, %f, %f]",
    //             new_pt[0], new_pt[1], new_pt[2]);

    if (map_->getInflateOccupancy(new_pt) == 1)
    {
      RCLCPP_INFO(logger_, "Collision detected at: [%f, %f, %f]", new_pt[0], new_pt[1], new_pt[2]); // TODO when running use_FUEL = true, this will be triggered.

      return false; // Collision detected
    }

    path_.push_back(new_pt);
    cur_pt = new_pt;

    ++ite;

    if (ite >= MAX_ITER_)
    {
      RCLCPP_INFO(logger_, "getPotentialFieldPath failed");
      return false;
    }
  }
  // RCLCPP_INFO(logger_, "getPotentialFieldPath succeeded with path size: %zu", path_.size());
  return true;
}

void PotentialField::setRepulseVars(double influence_margin, double static_safety_margin, double collision_radius, double circulation_gain)
{
  influence_margin_ = influence_margin;
  static_safety_margin_ = static_safety_margin;
  collision_radius_ = collision_radius;
  circulation_gain_ = circulation_gain;
}

void PotentialField::setSmoothingRadius(double smoothing_radius)
{
  smoothing_radius_ = smoothing_radius;
}

void PotentialField::setGoalThreshold(double goal_threshold)
{
  goal_threshold_ = goal_threshold;
}

void PotentialField::setPfStepSize(double pf_step_size)
{
  pf_step_size_ = pf_step_size;
}

const std::vector<Eigen::Vector3d>& PotentialField::getPath()
{
  return path_;
}

Eigen::Vector3d PotentialField::calcRepConservative(const Eigen::Vector3d& cur_pt)
{
  Eigen::Vector3d grad;
  double signed_distance = map_->getDistWithGrad(cur_pt, grad); // This is ζoj
  Eigen::Vector3d repulse_walls = Eigen::Vector3d::Zero();

  double distance_to_obstacle = signed_distance - collision_radius_;

  // Only apply repulsion if within influence range and outside collision zone
  if (distance_to_obstacle < influence_margin_ && distance_to_obstacle > 0)
  {
    double grad_norm = grad.norm();
    if (grad_norm < 1e-6)
    {
      return Eigen::Vector3d::Zero();
    }

    // Calculate the scaling factor from your formula
    double numerator = influence_margin_ - (signed_distance - collision_radius_); // ζoj - Cj(pvi)
    double denominator = influence_margin_ - static_safety_margin_;               // ζoj - δoj

    // Check for division by zero (shouldn't happen given our conditions, but safety check)
    if (std::abs(denominator) < 1e-6)
    {
      return Eigen::Vector3d::Zero();
    }

    // Apply the max(., 0) operation
    double scaling_factor = std::max(numerator / denominator, 0.0);
    repulse_walls = scaling_factor * (grad) / grad_norm; // Normalize the gradient to ensure it has unit length
  }

  return repulse_walls;
}

Eigen::Vector3d PotentialField::calcRepNonConservative(const Eigen::Vector3d& cur_pt)
{
  Eigen::Vector3d grad;
  double signed_distance = map_->getDistWithGrad(cur_pt, grad);

  double distance_to_obstacle = signed_distance - collision_radius_;

  if (distance_to_obstacle < influence_margin_ && distance_to_obstacle > 0)
  {
    double grad_norm = grad.norm();

    // Check for zero or invalid gradient
    if (grad_norm < 1e-6 || !std::isfinite(grad_norm))
    {
      std::cout << "  Invalid gradient norm: " << grad_norm << std::endl;
      return Eigen::Vector3d::Zero();
    }

    // Check for NaN in gradient components
    if (!std::isfinite(grad[0]) || !std::isfinite(grad[1]) || !std::isfinite(grad[2]))
    {
      std::cout << "  NaN detected in gradient!" << std::endl;
      return Eigen::Vector3d::Zero();
    }

    // Apply circulation matrix with safety checks
    Eigen::Vector3d circulation;
    circulation[0] = grad[1] - grad[2];  // y - z
    circulation[1] = -grad[0] + grad[2]; // -x + z
    circulation[2] = grad[0] - grad[1];  // x - y
    circulation = circulation / circulation.norm();

    // Check for NaN in circulation
    if (!std::isfinite(circulation[0]) || !std::isfinite(circulation[1]) || !std::isfinite(circulation[2]))
    {
      std::cout << "  NaN detected in circulation calculation!" << std::endl;
      return Eigen::Vector3d::Zero();
    }

    // Check circulation gain
    if (!std::isfinite(circulation_gain_) || circulation_gain_ < 0)
    {
      std::cout << "  Invalid circulation gain: " << circulation_gain_ << std::endl;
      return Eigen::Vector3d::Zero();
    }

    Eigen::Vector3d result = circulation_gain_ * circulation;

    // Final NaN check
    if (!std::isfinite(result[0]) || !std::isfinite(result[1]) || !std::isfinite(result[2]))
    {
      std::cout << "  NaN detected in final result!" << std::endl;
      return Eigen::Vector3d::Zero();
    }

    // std::cout << "  Non-Conservative Repulsive field: " << result.transpose() << std::endl;

    return result;
  }

  return Eigen::Vector3d::Zero();
}

Eigen::Vector3d PotentialField::calcAtt(const Eigen::Vector3d& cur_pt, const Eigen::Vector3d end_pt)
{
  return (end_pt - cur_pt) / std::max((end_pt - cur_pt).norm(), smoothing_radius_);
}