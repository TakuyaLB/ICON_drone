#pragma once

#include <casadi/casadi.hpp>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>

#include "dsm/dsm_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"

// sqpmethod exposes no wall-clock option, only max_iter. nlpsol's iteration_callback is checked between iterations and aborts the solve with "User_Requested_Stop" when it returns nonzero. Bounds the solve to budget + one iteration; it cannot interrupt a single long inner QP.
class SolveTimeLimit : public casadi::Callback
{
public:
  explicit SolveTimeLimit(double budget_ms) : budget_ms_(budget_ms) { construct("solve_time_limit"); }
  void arm() { start_ = std::chrono::steady_clock::now(); }

  casadi_int get_n_in() override { return casadi::nlpsol_n_out(); }
  casadi_int get_n_out() override { return 1; }
  // nlpsol skips empty input sparsities in its signature check, so none need to be declared
  casadi::Sparsity get_sparsity_in(casadi_int) override { return casadi::Sparsity(0, 0); }
  casadi::Sparsity get_sparsity_out(casadi_int) override { return casadi::Sparsity::scalar(); }

  std::vector<casadi::DM> eval(const std::vector<casadi::DM>&) const override
  {
    const double ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count() * 1000.0;
    return {ms > budget_ms_ ? 1.0 : 0.0};
  }

private:
  double budget_ms_;
  std::chrono::steady_clock::time_point start_;
};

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
  double lastPrepMs() const { return last_prep_ms_; }
  double lastSolveMs() const { return last_solve_ms_; }
  const std::string& lastStatus() const { return last_status_; }
  int lastIterCount() const { return last_iter_count_; } // -1 if the solver did not report one
  int solverBuildCount() const { return solver_build_count_; }

private:
  casadi::DM eigenToCasadi(const Eigen::MatrixXd& eigen_matrix);
  Eigen::VectorXd casadiToEigen(const casadi::DM& casadi_vector);
  void initSys(const utilities::AllParams& params);
  void initSolverArgs(const utilities::AllParams& params);
  void initSolverOptions(double MPC_max_time);
  utilities::PlanResult classifySolveStatus(const std::string& return_status);
  casadi::SX getDecisionVar();
  casadi::SX getStageCost(const casadi::SX& ref_state);
  void buildSolver(const std::vector<int>& SDF_dims);
  void buildSolverFromMapParams();
  bool ensureSolver();
  casadi::DM packParams(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state,
                        const casadi::DM& current_state_casadi,
                        const casadi::DM& ref_state_casadi,
                        double lyapunov_threshold, size_t terminal_idx,
                        const std::vector<double>& SDF_coeffs);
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
  double zero_threshold_;
  double equilib_yaw_interval_;
  double agent_size_, MPC_safety_margin_ = 0.0;
  double last_build_ms_ = 0.0, last_prep_ms_ = 0.0, last_solve_ms_ = 0.0;
  int solver_build_count_ = 0;
  int last_iter_count_ = -1;
  std::string last_status_;
  double repulsion_weight_, repulsion_threshold_, repulsion_alpha_;
  std::shared_ptr<DynamicSafetyMargin> DSM_ptr_;
  std::shared_ptr<VoxelMap> voxel_map_ptr_;
  rclcpp::Logger logger_;
  rclcpp::Clock clock_{RCL_STEADY_TIME};
  std::string solver_plugin_; // "ipopt" or "sqpmethod"; picks the nlpsol plugin in buildSolver
  int sqp_max_iter_;          // iteration cap for sqpmethod, which has no wall-clock limit
  int qp_max_iter_;           // iteration cap for the inner QP solver
  bool sqp_verbose_;          // per-iteration trace; diagnostic only, costs ms in the loop
  casadi::Dict solver_options_;
  std::shared_ptr<SolveTimeLimit> solve_time_limit_; // sqpmethod only; must outlive solver_

  // CasADi symbolics
  casadi::SX predicted_states_, predicted_ctrl_inputs_;

  casadi::Function solver_;
  bool solver_built_ = false;
  std::vector<int> SDF_dims_;   // grid dimensions the current solver was built for
  int SDF_coeff_count_ = 0;     // product of SDF_dims_
  double SDF_resolution_ = 0.0; // voxel side length, for the position -> grid-index map
  // World position of interpolant grid node (0,0,0) = the CENTRE of the local map's first voxel. Deliberately NOT called an origin: the map's origin (VoxelMap::map_origin_, local_origin in GetLocalMapData.srv) is the min-XYZ *corner* of that same voxel, half a resolution away.
  Eigen::Vector3d SDF_first_voxel_centre_ = Eigen::Vector3d::Zero();

  casadi::DMDict solver_args_;
  casadi::DM prev_optimal_solution_;
};
