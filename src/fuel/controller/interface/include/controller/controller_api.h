#pragma once
#include "dsm/dsm_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>

class MPC;
class MPCCasadi;
class LQR;
class GeoCtrl;

class Controller
{
public:
  Controller(const utilities::AllParams& params,
             const std::shared_ptr<VoxelMap> voxel_map_ptr,
             const std::shared_ptr<DynamicSafetyMargin> dsm_ptr,
             const rclcpp::Logger& logger,
             const rclcpp::Clock::SharedPtr& clock);
  std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector4d>, bool, double>
  getMPCCommand(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state, double safety_margin,
                double repulsion_weight);
  Eigen::VectorXd getLQRCommand(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state);
  // Geometric SE(3) controller — robust to large tilts
  Eigen::VectorXd getGeoCommand(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state);

private:
  std::shared_ptr<MPCCasadi> MPCCasadi_ptr_;
  std::shared_ptr<LQR> LQR_ptr_;
  std::shared_ptr<GeoCtrl> GeoCtrl_ptr_;
  rclcpp::Logger logger_;
  rclcpp::Clock::SharedPtr clock_;
  double log_throttle_ms_;
  double timeout_ms_;
  double total_budget_ms_;
  unsigned long long timing_samples_ = 0;
  double sum_total_ms_ = 0.0;
  double sum_build_ms_ = 0.0;
  double sum_prep_ms_ = 0.0;
  double sum_solve_ms_ = 0.0;
  double sum_post_ms_ = 0.0;
  unsigned long long iter_samples_ = 0;
  unsigned long long sum_iters_ = 0;
  int max_iters_ = 0;
};
