#pragma once

#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <vector>

class DSM
{
public:
  DSM(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger);

  double getDSM(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state, const std::vector<Eigen::Vector3d>& dynamic_obstacles);
  double getLyapunovThreshold(const Eigen::VectorXd& current_state,
                              const Eigen::VectorXd& ref_state);
  double getLyapunovValue(const Eigen::VectorXd& current_state,
                          const Eigen::VectorXd& ref_state) const;

  void setSFCData(const std::vector<utilities::SFCPolyhedron>& sfc_polys);
  int getBestSFCBoxIdx(const Eigen::Vector3d& ref_pos) const;

private:
  double thrustThreshold() const;
  double obstacleThreshold(const std::vector<Eigen::Vector3d>& dynamic_obstacles) const;
  double angularRateThreshold() const;
  double mapBoundaryThreshold();
  double sfcThreshold() const;
  double minMarginInBox(const Eigen::MatrixX4d& hPoly, const Eigen::Vector3d& pt) const;
  std::vector<std::pair<Eigen::VectorXd, double>> buildBoxPolyhedral(const Eigen::Vector3d& lower_corner,
                                                                     const Eigen::Vector3d& upper_corner);
  double lyapunovThreshold(const double& d, const Eigen::VectorXd& c) const;
  void selectGains(double yaw);

  // params
  double agent_size_;
  Eigen::VectorXd ctrl_input_max_;
  Eigen::VectorXd ctrl_input_min_;
  Eigen::VectorXd state_min_; // [x, y, z, x_dot, y_dot, z_dot, roll, pitch, yaw]
  Eigen::VectorXd state_max_;
  double scale_factor_thrust_;
  double scale_factor_obstacle_;
  double scale_factor_angular_rate_;
  std::vector<Eigen::MatrixXd> K_matrices_;
  std::vector<Eigen::MatrixXd> P_matrices_;
  std::vector<Eigen::MatrixXd> P_matrices_inv_;
  double equilib_yaw_interval_;
  Eigen::MatrixXd K_matrix_; // gains for the currently selected bin
  Eigen::MatrixXd P_matrix_;
  Eigen::MatrixXd P_matrix_inv_;
  double dynamic_obstacle_size_;
  std::vector<Eigen::Vector3d> dynamic_obstacles_;
  std::vector<utilities::SFCPolyhedron> sfc_polys_;

  // DSM variables
  double lyapunov_val_;           // lyapunov value of the state with respect to reference
  Eigen::VectorXd current_state_; // position, position_dot, roll, pitch, yaw
  Eigen::VectorXd ref_state_;     // reference for position, position_dot, roll, pitch, yaw

  // map
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;
  mutable std::shared_mutex mtx_;
};
