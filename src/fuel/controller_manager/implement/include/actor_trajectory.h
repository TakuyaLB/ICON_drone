#pragma once
#include <array>
#include <eigen3/Eigen/Core>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class ActorTrajectory
{
public:
  ActorTrajectory();
  std::vector<Eigen::Vector3d> getCurrentPositions(double time);
  bool anyActiveActor(); // return true if there is any active actor at the current time

private:
  std::vector<std::vector<std::pair<double, Eigen::Vector3d>>> trajectories_;
};
