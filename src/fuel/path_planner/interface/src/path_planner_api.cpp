#include "astar2.h"
#include "potential_field.h"
#include "rrtstar.h"
#include <iostream>
#include <path_planner/path_planner_api.h>

// for the path planner functions, need to see how we are going to pass in the map

PathPlanner::PathPlanner(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> map, const rclcpp::Logger& logger) : map_(map)
{
  params_ = params;
  astar_ptr_ = std::make_shared<Astar>(map);
  RCLCPP_INFO(logger, "Astar initialized");
  rrtstar_ptr_ = std::make_shared<RRTstar>(map);
  RCLCPP_INFO(logger, "RRTstar initialized");
  potential_field_ptr_ = std::make_shared<PotentialField>(map, logger);
  RCLCPP_INFO(logger, "PotentialField initialized");
  // TODO: load params in yaml_loader.
  setPotentialFieldParams(0.05, 0.1, 2.0, 0.8, 0.3, 0.4);
}

bool PathPlanner::getRRTPath(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, std::vector<Eigen::Vector3d>& path)
{
  path.clear(); // Clear the path vector before searching
  if (rrtstar_ptr_->search(start_pt, end_pt) == 1)
  {
    path = rrtstar_ptr_->shortestPath_;
    std::cout << "getRRTPath succeed with path size: " << path.size() << std::endl;
    return true;
  }
  std::cout << "getRRTPath failed" << std::endl;
  return false;
}
bool PathPlanner::getPotentialFieldPath(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, std::vector<Eigen::Vector3d>& path)
{
  path.clear(); // Clear the path vector before searching
  if (potential_field_ptr_->calcNavField(start_pt, end_pt) == 1)
  {
    path = potential_field_ptr_->path_;
    return true;
  }
  return false;
}

bool PathPlanner::getAstarPath(const Eigen::Vector3d start_pt, const Eigen::Vector3d end_pt, std::vector<Eigen::Vector3d>& path)
{
  path.clear(); // Clear the path vector before searching
  if (astar_ptr_->search(start_pt, end_pt) == 1)
  {
    path = astar_ptr_->getPath();
    return true;
  }
  return false;
}
void PathPlanner::setRRTStarParams(double eta, double goal_radius, double resolution)
{
  // rrtstar_ptr_->g_ = g;
  // rrtstar_ptr_->eta_ = eta;
  rrtstar_ptr_->tuneConstants(eta);
  rrtstar_ptr_->setGoalRadius(goal_radius);
  rrtstar_ptr_->setResolution(resolution);
}

void PathPlanner::setPotentialFieldParams(double stepSize, double smoothing_radius, double influence_margin, double static_safety_margin, double collision_radius, double circulation_gain)
{
  potential_field_ptr_->setPfStepSize(stepSize);
  potential_field_ptr_->setRepulseVars(influence_margin, static_safety_margin, collision_radius, circulation_gain);
  potential_field_ptr_->setSmoothingRadius(smoothing_radius);
  potential_field_ptr_->setGoalThreshold(0.10); // Set a default goal threshold, can be adjusted
}

void PathPlanner::setAStarParams(double lambda_heu, double resolution)
{
  astar_ptr_->setLambdaHeu(lambda_heu);
  astar_ptr_->setResolution(resolution);
}
// namespace