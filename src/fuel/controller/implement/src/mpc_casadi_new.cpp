#include "mpc_casadi.h"

// kind of ironic that the constructor is the largest function in this class
MPCCasadi::MPCCasadi(const utilities::AllParams& params,
                     const std::shared_ptr<VoxelMap> voxel_map_ptr,
                     const std::shared_ptr<DynamicSafetyMargin> DSM_ptr,
                     const rclcpp::Logger& logger)
: A_(eigenToCasadi(params.sys_params.A_matrix)),
  B_(eigenToCasadi(params.sys_params.B_matrix)),
  Q_(eigenToCasadi(params.MPC_params.Q_matrix)),
  R_(eigenToCasadi(params.MPC_params.R_matrix)),
  P_(eigenToCasadi(params.MPC_params.P_matrix)),
  K_(eigenToCasadi(params.MPC_params.K_matrix)),
  N_(params.MPC_params.N),
  state_dim_(params.sys_params.state_dim),
  ctrl_input_dim_(params.sys_params.ctrl_input_dim),
  state_ctrl_input_dim_(params.sys_params.state_ctrl_input_dim),
  decision_var_dim_(params.MPC_params.decision_var_dim),
  num_constraints_(params.constraints.num_constraints),
  zero_threshold_(params.zero_threshold),
  constraint_vec_size_(N_ + 3),
  DSM_ptr_(DSM_ptr),
  voxel_map_ptr_(voxel_map_ptr),
  logger_(logger), // std::cout and std::ofstream sometimes doesn't work
  SDF_layout_(3),
  predicted_states_(casadi::SX::sym("xi", state_dim_, N_ + 1)),
  prev_decision_var_(eigenToCasadi(params.MPC_params.decision_var_init)) // stores the optimal solution from the previous timestep
{
  // decision variable
  // format: [xi_0, mu_0, xi_1, mu_1,..., xi_N]
  casadi::SX predicted_ctrl_inputs = casadi::SX::sym("mu", ctrl_input_dim_, N_);
  std::vector<casadi::SX> decision_var_vec;
  decision_var_vec.reserve(2 * N_ + 1); // N + 1 states, N control inputs
  for (int i = 0; i < N_; i++)
  {
    // non-terminal predicted states and predicted control inputs
    decision_var_vec.push_back(predicted_states_(casadi::Slice(), i));
    decision_var_vec.push_back(predicted_ctrl_inputs(casadi::Slice(), i));
  }
  decision_var_vec.push_back(predicted_states_(casadi::Slice(), N_)); // terminal state
  casadi::SX decision_var = casadi::SX::vertcat(decision_var_vec);

  // cost function
  casadi::SX current_state = casadi::SX::sym("x", state_dim_);
  casadi::SX ref_state = casadi::SX::sym("xr", state_dim_);
  casadi::SX cost = 0.0;
  for (int i = 0; i < N_; i++)
  {
    casadi::SX predicted_state = predicted_states_(casadi::Slice(), i);
    casadi::SX state_err = predicted_state - ref_state;
    casadi::SX ctrl_input_err = predicted_ctrl_inputs(casadi::Slice(), i);
    cost += casadi::SX::mtimes({state_err.T(), Q_, state_err}) +
            casadi::SX::mtimes({ctrl_input_err.T(), R_, ctrl_input_err});
  }
  casadi::SX terminal_state = predicted_states_(casadi::Slice(), N_);
  casadi::SX terminal_state_err = terminal_state - ref_state;
  cost += casadi::SX::mtimes({terminal_state_err.T(), P_, terminal_state_err});

  // --- CONSTRAINTS ---
  // format: [SDF/obstacles, terminal set, initial condition, state-space model]
  std::vector<casadi::SX> constraint_vec;
  constraint_vec.reserve(constraint_vec_size_);

  // specify the grid layout (computed from the provided voxel map)
  // format: {{x_1,..., x_L}, {y_1,..., y_M}, {z_1,..., z_N}} (nested vector)
  Eigen::Vector3i SDF_dims = voxel_map_ptr_->map_params_.map_voxel_num_;
  for (int dim = 0; dim < 3; dim++)
  {
    SDF_layout_[dim].reserve(SDF_dims(dim));
    for (int i = 0; i < SDF_dims(dim); i++)
    {
      double pos = voxel_map_ptr_->map_params_.map_min_boundary_(dim) +
                   i * voxel_map_ptr_->map_params_.resolution_;
      SDF_layout_[dim].push_back(pos);
    }
  }

  // placeholder for the obstacle abvoidance constraints
  // using the parametric version casadi::interpolant makes the program run slower than a rock
  constraint_vec.push_back(casadi::SX::zeros(N_));

  // terminal set constraint
  // double lyapunov_threshold = DSM_ptr_->getLyapunovThreshold(current_state, ref_state); // TODO this is currently erroring
  double lyapunov_threshold = 1e4;
  casadi::SX lyapunov_value = casadi::SX::mtimes({terminal_state_err.T(), P_, terminal_state_err});
  constraint_vec.push_back(lyapunov_threshold - lyapunov_value);

  // initial condition
  casadi::SX initial_state = predicted_states_(casadi::Slice(), 0);
  constraint_vec.push_back(initial_state - current_state);

  // state-space model constraint
  for (int i = 0; i < N_; i++)
  {
    casadi::SX next_predicted_state =
      casadi::SX::mtimes(A_, predicted_states_(casadi::Slice(), i)) +
      casadi::SX::mtimes(B_, predicted_ctrl_inputs(casadi::Slice(), i));
    constraint_vec.push_back(predicted_states_(casadi::Slice(), i + 1) - next_predicted_state);
  }

  constraints_ = casadi::SX::vertcat(constraint_vec);

  // bounds on the decision variable
  casadi::DM decision_var_lower_bound = eigenToCasadi(params.MPC_params.decision_var_lower_bound);
  casadi::DM decision_var_upper_bound = eigenToCasadi(params.MPC_params.decision_var_upper_bound);

  // bounds on the constraints
  casadi::DM constraints_lower_bound = casadi::DM::zeros(num_constraints_);
  casadi::DM constraints_upper_bound = casadi::DM::zeros(num_constraints_);
  constraints_upper_bound(casadi::Slice(0, N_ + 1)) = std::numeric_limits<double>::infinity();

  // arguments to the solver
  // only the initial guess changes every timestep
  solver_args_["lbx"] = decision_var_lower_bound;
  solver_args_["ubx"] = decision_var_upper_bound;
  solver_args_["lbg"] = constraints_lower_bound;
  solver_args_["ubg"] = constraints_upper_bound;

  // the NLP and solver options
  MPC_NLP_["x"] = decision_var;
  MPC_NLP_["f"] = cost;
  MPC_NLP_["p"] = casadi::SX::vertcat({current_state, ref_state});
  solver_options_["ipopt.print_level"] = 0; // this is an IPOPT-specific option
  solver_options_["print_time"] = false;
}

Eigen::VectorXd MPCCasadi::getMPCCommand(const Eigen::VectorXd& current_state,
                                         const Eigen::VectorXd& ref_state)
{
  // TODO try using FATROP as the solver; you can do this by simply changing "ipopt" to "fatrop" (the constraint structure may need to be changed to meet the requirements of FATROP)
  // TODO try using casadi::MX for the symbolics instead of casadi::SX; NOTE: the decision variable cannot be a vertical concatenation (casadi::vconcat) of casadi::MX symbolic since CasADi sees it as being "not purely symbolic"
  // TODO get the Lyapunov threshold computation to work
  // TODO try removing the terminal state, and instead use A * xi_{N-1} + B * mu_{N-1} as a replacement
  // TODO try removing the current state from the decision variable, which would reduce 9 dimensions from the optimization problem and potentially increase performance

  casadi::DM ref_state_casadi = eigenToCasadi(ref_state);
  casadi::DM current_state_casadi = eigenToCasadi(current_state);

  // obstacle avoidance constraints via an SDF
  casadi::Function SDF = casadi::interpolant("SDF", "linear", SDF_layout_, voxel_map_ptr_->getRawSDFMap());
  for (int i = 0; i < N_; i++)
  {
    casadi::SX pos = predicted_states_(casadi::Slice(0, 3), i);
    constraints_(i) = SDF(pos)[0]; // SDF(pos) returns a std::vector<casadi::SX>
  }
  MPC_NLP_["g"] = constraints_; // update the constraints in MPC_NLP_

  // pass the current state and reference state along and compute the initial guess
  solver_args_["p"] = casadi::DM::vertcat({current_state_casadi, ref_state_casadi});
  solver_args_["x0"] = POSS(current_state_casadi, ref_state_casadi);

  // optimization!
  casadi::Function solver = casadi::nlpsol("solver", "ipopt", MPC_NLP_, solver_options_);
  auto optimize_start = std::chrono::steady_clock::now();
  casadi::DMDict solver_output = solver(solver_args_);
  auto optimize_end = std::chrono::steady_clock::now();
  RCLCPP_INFO(logger_, "[CAS] %.3fms", std::chrono::duration<double>(optimize_end - optimize_start).count() * 1000.0);
  casadi::DM optimal_solution = solver_output["x"];
  prev_decision_var_ = optimal_solution; // store the result for next time
  casadi::DM optimal_ctrl_input = optimal_solution(
    casadi::Slice(state_dim_, state_ctrl_input_dim_));

  // and that's it!
  return casadiToEigen(optimal_ctrl_input);
}

// conversion from Eigen matrices to CasADi matices
casadi::DM MPCCasadi::eigenToCasadi(const Eigen::MatrixXd& eigen_matrix)
{
  casadi::DM casadi_matrix(eigen_matrix.rows(), eigen_matrix.cols());
  for (int i = 0; i < eigen_matrix.rows(); i++)
    for (int j = 0; j < eigen_matrix.cols(); j++)
      if (std::abs(eigen_matrix(i, j)) >= zero_threshold_)
        casadi_matrix(i, j) = eigen_matrix(i, j); // CasADi uses a sparse matrix format
  return casadi_matrix;
}

// conversion from CasADi vectors to Eigen vectors;
// cannot be const due to how Eigen::Map works
Eigen::VectorXd MPCCasadi::casadiToEigen(casadi::DM& casadi_vector)
{
  Eigen::VectorXd eigen_vector = Eigen::Map<Eigen::VectorXd>(casadi_vector.nonzeros().data(), casadi_vector.rows());
  return eigen_vector;
}

// initialize the decision variable using padded one-step shift (POSS);
// taken from "A Terminal State Feasibility Governor for Real-Time Nonlinear Model Predictive
// Control over Arbitrary Horizons," it basically modifies the optimal control inputs and
// predicted states from the last timestep so that they act as better warm starts
casadi::DM MPCCasadi::POSS(const casadi::DM& current_state, const casadi::DM& ref_state)
{
  // use the LQR controller to approximate a solution to the optimization problem
  casadi::DM prev_terminal_state = prev_decision_var_(casadi::Slice(decision_var_dim_ - state_dim_, decision_var_dim_));
  casadi::DM u_LQR = casadi::SX::mtimes(K_, ref_state - prev_terminal_state);
  casadi::DM padded_terminal_state = casadi::SX::mtimes(A_, prev_terminal_state) + casadi::SX::mtimes(B_, u_LQR);

  // discard the first control input and state in prev_decision_var_ and append padded_terminal_state
  casadi::DM decision_var_init = casadi::DM::vertcat(
    {current_state,
     prev_decision_var_(casadi::Slice(state_ctrl_input_dim_ + state_dim_, decision_var_dim_)),
     u_LQR,
     padded_terminal_state});

  return decision_var_init;
}
