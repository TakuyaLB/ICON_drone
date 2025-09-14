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
  casadi::DM eigenToCasadi(Eigen::MatrixXd eigen_matrix);
  Eigen::VectorXd casadiToEigen(casadi::DM casadi_vector);

private:
  // constant parameters
  casadi::DM A_;
  casadi::DM B_;
  casadi::DM Q_;
  casadi::DM R_;
  casadi::DM P_;
  int N_;
  int state_dim_;
  int state_ctrl_input_dim_;
  double zero_threshold_;
  int constraint_vec_size_;
  std::shared_ptr<DynamicSafetyMargin> DSM_ptr_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  std::vector<std::vector<double>> grid_layout_;
  casadi::Function solver_;

  // CasADi symbols
  casadi::SX predicted_states_;
  casadi::SX predicted_ctrl_inputs_;
  casadi::SX decision_var_;
  casadi::SX cost_;
  casadi::SX constraints_;

  // changing member variables
  casadi::DM decision_var_init_;
  casadi::DMDict solver_args_;

  // std::cout and std::ofstream sometimes doesn't work
  rclcpp::Logger logger_;
};
