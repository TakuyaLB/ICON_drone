#pragma once

#include <casadi/casadi.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "dsm/dsm_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"

class MPCCasadi
{
public:
  MPCCasadi(const utilities::AllParams& params,
            const std::shared_ptr<VoxelMap> voxel_map_ptr,
            const std::shared_ptr<DynamicSafetyMargin> DSM_ptr,
            const rclcpp::Logger& logger);
  Eigen::VectorXd getMPCCommand(const Eigen::VectorXd& current_state,
                                const Eigen::VectorXd& ref_state);

private:
  casadi::DM eigenToCasadi(const Eigen::MatrixXd& eigen_matrix);
  Eigen::VectorXd casadiToEigen(casadi::DM& casadi_vector);
  casadi::DM POSS(const casadi::DM& current_state, const casadi::DM& ref_state);

private:
  // parameters that remain constant after the constructor
  casadi::DM A_;
  casadi::DM B_;
  casadi::DM Q_;
  casadi::DM R_;
  casadi::DM P_;
  casadi::DM K_;
  int N_;
  int state_dim_;
  int ctrl_input_dim_;
  int state_ctrl_input_dim_;
  int decision_var_dim_;
  int num_constraints_;
  double zero_threshold_;
  int constraint_vec_size_;
  std::shared_ptr<DynamicSafetyMargin> DSM_ptr_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;
  std::vector<std::vector<double>> SDF_layout_;
  casadi::Dict solver_options_;

  // CasADi symbolics
  casadi::SX predicted_states_;
  casadi::SX constraints_;

  // non-constant variables
  casadi::SXDict MPC_NLP_;
  casadi::DMDict solver_args_;
  casadi::DM prev_decision_var_;
};
