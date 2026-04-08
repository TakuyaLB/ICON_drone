#pragma once
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"
#include <Eigen/Core>
#include <memory>
#include <rclcpp/rclcpp.hpp>

class MPC;
class MPCCasadi;
class LQR;
// class PID;

class Controller
{
public:
  Controller(const utilities::AllParams& params,
             const std::shared_ptr<VoxelMap> voxel_map_ptr,
             const rclcpp::Logger& logger);
  std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector4d>, bool>
  getMPCCommand(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state, double safety_margin,
                double repulsion_weight);
  Eigen::VectorXd getLQRCommand(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state);
  // Eigen::VectorXd getPIDCommand(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state);

private:
  // std::shared_ptr<MPC> MPC_ptr_;
  std::shared_ptr<MPCCasadi> MPCCasadi_ptr_;
  std::shared_ptr<LQR> LQR_ptr_;
  // std::shared_ptr<PID> PID_ptr_;
};
