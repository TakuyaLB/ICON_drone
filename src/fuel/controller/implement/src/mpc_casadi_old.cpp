#include "mpc_casadi.h"

MPCCasadi::MPCCasadi(const utilities::AllParams& params,
                     const std::shared_ptr<VoxelMap> voxel_map_ptr,
                     const std::shared_ptr<DynamicSafetyMargin> DSM_ptr,
                     const rclcpp::Logger& logger)
: A_(eigenToCasadi(params.sys_params.A_matrix)),
  B_(eigenToCasadi(params.sys_params.B_matrix)),
  Q_(eigenToCasadi(params.MPC_params.Q_matrix)),
  R_(eigenToCasadi(params.MPC_params.R_matrix)),
  P_(eigenToCasadi(params.MPC_params.P_matrix)),
  N_(params.MPC_params.N),
  state_dim_(params.sys_params.state_dim),
  state_ctrl_input_dim_(params.sys_params.state_ctrl_input_dim),
  zero_threshold_(params.tunning_params.zero_threshold),
  constraint_vec_size_(2 * (N_ + 1)),
  DSM_ptr_(DSM_ptr),
  voxel_map_ptr_(voxel_map_ptr),
  grid_layout_(3), // 3D grid for the SDF (modified later)
  predicted_states_(casadi::SX::sym("xi", params.sys_params.state_dim, N_ + 1)),
  predicted_ctrl_inputs_(casadi::SX::sym("mu", params.sys_params.ctrl_input_dim, N_)),
  cost_(casadi::SX::zeros(1, 1)),                                         // initialize the cost to 0
  decision_var_init_(eigenToCasadi(params.MPC_params.decision_var_init)), // stores the optimal solution from the previous timestep
  logger_(logger)
{
  // decision variable
  // format: [xi_0, mu_0, xi_1, mu_1,..., xi_N]
  std::vector<casadi::SX> decision_var_vec;
  decision_var_vec.reserve(2 * N_ + 1); // N + 1 states, N control inputs
  for (int i = 0; i < N_; i++)
  {
    // non-terminal predicted states and predicted control inputs
    decision_var_vec.push_back(predicted_states_(casadi::Slice(), i));
    decision_var_vec.push_back(predicted_ctrl_inputs_(casadi::Slice(), i));
  }
  decision_var_vec.push_back(predicted_states_(casadi::Slice(), N_)); // teref_state_rminal state
  decision_var_ = casadi::SX::vertcat(decision_var_vec);              // concatenate

  // specify the grid layout (computed from the provided voxel map)
  // format: {{x_1,..., x_L}, {y_1,..., y_M}, {z_1,..., z_N}} (nested vector)
  for (int dim = 0; dim < 3; dim++)
    for (int i = 0; i < voxel_map_ptr_->map_params_.map_voxel_num_(dim); i++)
    {
      double pos = voxel_map_ptr_->map_params_.map_min_boundary_(dim) +
                   i * voxel_map_ptr_->map_params_.resolution_;
      grid_layout_[dim].push_back(pos);
    }

  // bounds on the decision variable
  casadi::DM decision_var_lower_bound = eigenToCasadi(params.MPC_params.decision_var_lower_bound);
  casadi::DM decision_var_upper_bound = eigenToCasadi(params.MPC_params.decision_var_upper_bound);

  // bounds on the constraints
  casadi::DM constraints_lower_bound = casadi::DM::zeros(params.constraints.num_constraints);
  casadi::DM constraints_upper_bound = casadi::DM::zeros(params.constraints.num_constraints);
  constraints_upper_bound(casadi::Slice(0, N_ + 1)) = 2e10; // for the obstacle and terminal set constraints (note that any number greater than 10^10 is treated as infinity by IPOPT)

  // arguments to the solver
  // only the initial guess changes every timestep
  solver_args_["x0"] = decision_var_init_;
  solver_args_["lbx"] = decision_var_lower_bound;
  solver_args_["ubx"] = decision_var_upper_bound;
  solver_args_["lbg"] = constraints_lower_bound;
  solver_args_["ubg"] = constraints_upper_bound;
}

casadi::DM MPCCasadi::eigenToCasadi(Eigen::MatrixXd eigen_matrix)
{
  casadi::DM casadi_matrix(eigen_matrix.rows(), eigen_matrix.cols());
  for (int i = 0; i < eigen_matrix.rows(); i++)
    for (int j = 0; j < eigen_matrix.cols(); j++)
      if (std::abs(eigen_matrix(i, j)) >= zero_threshold_)
        casadi_matrix(i, j) = eigen_matrix(i, j); // CasADi uses a sparse matrix format
  return casadi_matrix;
}

Eigen::VectorXd MPCCasadi::casadiToEigen(casadi::DM casadi_vector)
{
  Eigen::VectorXd eigen_vector = Eigen::Map<Eigen::VectorXd>(
    casadi_vector.nonzeros().data(), casadi_vector.rows());
  return eigen_vector;
}

Eigen::VectorXd MPCCasadi::getMPCCommand(const Eigen::VectorXd& current_state,
                                         const Eigen::VectorXd& ref_state)
{
  // TODO remove as much stuff as possible from this function and into the constructor (especially the constraints)
  // TODO try using Fatrop as the solver; you can do this by simply changing "ipopt" to "fatrop" (the constraint structure may need to be changed to meet the requirements of Fatrop)
  // TODO reminder that some of the TODOs in mpc.cpp applies here too
  // TODO try using casadi::MX for the symbolics instead of casadi::SX
  // NOTE: the decision variable cannot be a vertical concatenation (casadi::vconcat) of casadi::MX symbolic since CasADi sees it as being "not purely symbolic"

  casadi::DM ref_state_casadi = eigenToCasadi(ref_state);
  casadi::DM current_state_casadi = eigenToCasadi(current_state);

  // cost function
  cost_ = casadi::SX::zeros(1, 1);
  for (int i = 0; i < N_; i++)
  {
    casadi::SX predicted_state = predicted_states_(casadi::Slice(), i);
    casadi::SX state_err = predicted_state - casadi::SX(ref_state_casadi);
    casadi::SX ctrl_input_err = predicted_ctrl_inputs_(casadi::Slice(), i);
    cost_ += casadi::SX::mtimes({state_err.T(), Q_, state_err}) +
             casadi::SX::mtimes({ctrl_input_err.T(), R_, ctrl_input_err});
  }
  casadi::SX terminal_state = predicted_states_(casadi::Slice(), N_);
  casadi::SX terminal_state_err = terminal_state - casadi::SX(ref_state_casadi);
  cost_ += casadi::SX::mtimes({terminal_state_err.T(), P_, terminal_state_err});

  // --- CONSTRAINTS ---
  // format: [SDF/obstacles, terminal set, initial condition, state-space model]
  std::vector<casadi::SX> constraint_vec;
  constraint_vec.reserve(constraint_vec_size_);

  // obstacle avoidance constraints via an SDF
  // NOTE: the last two arguments to casadi::interpolant must be numerical values (not symbols)
  casadi::Function SDF = casadi::interpolant("SDF", "linear", grid_layout_, voxel_map_ptr_->getRawSDFMap());
  for (int i = 0; i < N_; i++)
  {
    casadi::SX pos = predicted_states_(casadi::Slice(0, 3), i);
    constraint_vec.push_back(SDF(pos)[0]); // SDF(pos) returns a std::vector<casadi::SX>
  }

  // terminal set constraint
  // double lyapunov_threshold = DSM_ptr_->getLyapunovThreshold(current_state, ref_state); // TODO this is currently erroring
  double lyapunov_threshold = 1e4;
  casadi::SX lyapunov_value = casadi::SX::mtimes({terminal_state_err.T(), P_, terminal_state_err});
  constraint_vec.push_back(lyapunov_threshold - lyapunov_value);

  // initial condition
  casadi::SX initial_state = predicted_states_(casadi::Slice(), 0);
  constraint_vec.push_back(initial_state - casadi::SX(current_state_casadi));

  // state-space model constraint
  for (int i = 0; i < N_; i++)
  {
    casadi::SX next_predicted_state =
      casadi::SX::mtimes(A_, predicted_states_(casadi::Slice(), i)) +
      casadi::SX::mtimes(B_, predicted_ctrl_inputs_(casadi::Slice(), i));
    constraint_vec.push_back(predicted_states_(casadi::Slice(), i + 1) - next_predicted_state);
  }

  constraints_ = casadi::SX::vertcat(constraint_vec);

  // the NLP and solver
  casadi::SXDict MPC_NLP = {{"x", decision_var_}, {"f", cost_}, {"g", constraints_}};
  casadi::Dict solver_options;
  solver_options["ipopt.print_level"] = 0;
  solver_options["print_time"] = false;
  casadi::Function solver_ = casadi::nlpsol("solver", "ipopt", MPC_NLP, solver_options);

  // TODO POSS the initial guess

  // do the actual optimization
  casadi::DMDict solver_output = solver_(solver_args_);
  casadi::DM optimal_solution = solver_output["x"];

  // save the optimal solution for the next timestep
  decision_var_init_ = optimal_solution;

  // extract the optimal control input
  casadi::DM optimal_ctrl_input = optimal_solution(casadi::Slice(state_dim_, state_ctrl_input_dim_));

  // and that's it!
  return casadiToEigen(optimal_ctrl_input);
}
