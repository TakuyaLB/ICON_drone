#pragma once
// Parameters are loaded from the ROS2 parameter server — use loadParamsFromROS2().

#include "common_types.h"
#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <unsupported/Eigen/MatrixFunctions>

namespace utilities
{
  AllParams loadParamsFromROS2(rclcpp::Node* node);

  void loadTunningParams(AllParams& params, rclcpp::Node* node);
  void loadSysParams(AllParams& params, rclcpp::Node* node);
  void loadConstraints(AllParams& params, rclcpp::Node* node);
  void loadMPCParams(AllParams& params, rclcpp::Node* node);
  void computeMPCParams(AllParams& params);
  std::pair<Eigen::MatrixXd, Eigen::MatrixXd>
  solveLQR(const Eigen::MatrixXd& A,
           const Eigen::MatrixXd& B,
           const Eigen::MatrixXd& Q,
           const Eigen::MatrixXd& R,
           int state_dim,
           double tolerance = 1e-6,
           int max_iter = 1000);
  void loadGovernorParams(AllParams& params, rclcpp::Node* node);
  void loadPathPlannerParams(AllParams& params, rclcpp::Node* node);
  void loadSFCParams(AllParams& params, rclcpp::Node* node);
  void loadGeoCtrlParams(AllParams& params, rclcpp::Node* node);
  void loadMapVisParams(AllParams& params, rclcpp::Node* node);

} // namespace utilities
