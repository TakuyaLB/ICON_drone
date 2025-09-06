#ifndef POTENTIAL_FIELD_H
#define POTENTIAL_FIELD_H

#include "utilities/voxel_map.h"
#include <Eigen/Eigen>
#include <iostream>
#include <memory>
#include <rclcpp/rclcpp.hpp>

class PotentialField
{
public:
  std::vector<Eigen::Vector3d> path_; // TODO: make it private by using getter/setter for access
  // enum{REACH_END = 1, NO_PATH = 2};

  PotentialField(const std::shared_ptr<VoxelMap> mapInput, const rclcpp::Logger& logger) : map_(mapInput), logger_(logger)
  {
    mapInput->getRegion(origin_, map_size_3d_);
  }

  bool calcNavField(const Eigen::Vector3d& start_pt, const Eigen::Vector3d& end_pt);

  void setRepulseVars(double influence_margin, double static_safety_margin, double collision_radius, double circulation_gain);

  void setSmoothingRadius(double smoothing_radius);
  void setGoalThreshold(double goal_threshold);
  void setPfStepSize(double pf_step_size);

  const std::vector<Eigen::Vector3d>& getPath();

  Eigen::Vector3d calcRepConservative(const Eigen::Vector3d& cur_pt);

  Eigen::Vector3d calcRepNonConservative(const Eigen::Vector3d& cur_pt);

  Eigen::Vector3d calcAtt(const Eigen::Vector3d& cur_pt, const Eigen::Vector3d end_pt);

private:
  double smoothing_radius_ = 1; // dont set to 0
  double influence_margin_ = 0.2;
  double static_safety_margin_ = 0.04;
  double circulation_gain_;
  double collision_radius_;
  double pf_step_size_;
  double goal_threshold_;
  int MAX_ITER_ = 1000;

  // EDTEnvironment::Ptr edt_env_;

  const std::shared_ptr<VoxelMap> map_;
  Eigen::Vector3d origin_, map_size_3d_; // do we need this?
  rclcpp::Logger logger_;
};
#endif