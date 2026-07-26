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
  std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector4d>, utilities::PlanResult>
  getMPCCommand(const Eigen::VectorXd& current_state,
                const Eigen::VectorXd& ref_state, double safety_margin,
                double repulsion_weight);

  double lastBuildMs() const { return last_build_ms_; }
  double lastSolveMs() const { return last_solve_ms_; }
  const std::string& lastStatus() const { return last_status_; }

private:
  casadi::DM eigenToCasadi(const Eigen::MatrixXd& eigen_matrix);
  Eigen::VectorXd casadiToEigen(const casadi::DM& casadi_vector);
  void initSys(const utilities::AllParams& params);
  void initConstr(const casadi::SX& current_state, const casadi::SX& ref_state);
  void initSolverArgs(const utilities::AllParams& params);
  void initNLPAndSolverOptions(const casadi::SX& current_state,
                               const casadi::SX& ref_state,
                               double MPC_max_time);
  casadi::SX getDecisionVar();
  casadi::SX getStageCost(const casadi::SX& ref_state);
  casadi::SX getTerminalCost(size_t sys_matrix_idx);
  casadi::Function getSDFMap();
  casadi::SX getRepulsionCost(casadi::Function SDF);
  void setObstacleAvoidanceConstr(casadi::Function SDF);
  void setStateSpaceConstr(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state);
  void setTerminalConstr(const Eigen::VectorXd& current_state,
                         const Eigen::VectorXd& ref_state,
                         const casadi::DM& ref_state_casadi,
                         size_t sys_matrix_idx);
  size_t selectSystemMatrices(double yaw);
  casadi::DM POSS(const casadi::DM& current_state, const casadi::DM& ref_state);

private:
  // parameters that remain constant after the constructor
  casadi::DMVector A_, B_;
  casadi::DMVector P_, K_;
  casadi::DM Q_, R_;
  int N_;
  int state_dim_, ctrl_input_dim_, state_ctrl_input_dim_, decision_var_dim_;
  int num_constraints_;
  int constraint_vec_size_;
  int SSC_start_idx_, TSC_idx_;
  double zero_threshold_;
  double equilib_yaw_interval_;
  double agent_size_, MPC_safety_margin_ = 0.0;
  double last_build_ms_ = 0.0, last_solve_ms_ = 0.0;
  std::string last_status_;
  double repulsion_weight_, repulsion_threshold_, repulsion_alpha_;
  std::shared_ptr<DynamicSafetyMargin> DSM_ptr_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;
  std::vector<std::vector<double>> SDF_layout_;
  casadi::Dict solver_options_;

  // CasADi symbolics
  casadi::SX predicted_states_, predicted_ctrl_inputs_, constraints_;

  // non-constant variables
  casadi::SXDict MPC_NLP_;
  casadi::SX ref_state_sym_; // symbolic reference, kept so the terminal cost can be rebuilt per cycle
  casadi::SX stage_cost_;    // yaw-independent stage sum, computed once in the constructor
  casadi::DMDict solver_args_;
  casadi::DM prev_optimal_solution_;
};
