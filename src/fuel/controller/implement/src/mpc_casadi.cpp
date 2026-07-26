#include "mpc_casadi.h"
#include <chrono>

// kind of ironic that the constructor is the largest function in this class;
// trivia: did you know that the first OOP language was called Simula?
MPCCasadi::MPCCasadi(const utilities::AllParams& params,
                     const std::shared_ptr<VoxelMap> voxel_map_ptr,
                     const std::shared_ptr<DynamicSafetyMargin> DSM_ptr,
                     const rclcpp::Logger& logger)
: Q_(eigenToCasadi(params.MPC_params.Q_matrix)),
  R_(eigenToCasadi(params.MPC_params.R_matrix)),
  N_(params.MPC_params.N),
  state_dim_(params.sys_params.state_dim),
  ctrl_input_dim_(params.sys_params.ctrl_input_dim),
  state_ctrl_input_dim_(params.sys_params.state_ctrl_input_dim),
  decision_var_dim_(params.MPC_params.decision_var_dim),
  num_constraints_(params.constraints.num_constraints),
  constraint_vec_size_(N_ + 3),
  SSC_start_idx_(N_ + 1 + state_dim_), // SSC stands for state-space constraint
  TSC_idx_(N_),                        // TSC stands for terminal set constraint
  zero_threshold_(params.tunning_params.zero_threshold),
  equilib_yaw_interval_(params.sys_params.equilib_yaw_interval),
  agent_size_(params.sys_params.agent_size),
  DSM_ptr_(DSM_ptr),
  repulsion_weight_(params.MPC_params.repulsion_weight),
  repulsion_threshold_(params.MPC_params.repulsion_threshold),
  repulsion_alpha_(params.MPC_params.repulsion_alpha),
  voxel_map_ptr_(voxel_map_ptr),
  logger_(logger), // std::cout and std::ofstream sometimes doesn't work
  SDF_layout_(3),
  predicted_states_(casadi::SX::sym("xi", state_dim_, N_ + 1)),
  predicted_ctrl_inputs_(casadi::SX::sym("mu", ctrl_input_dim_, N_)),
  prev_optimal_solution_(eigenToCasadi(params.MPC_params.decision_var_init))
{
  casadi::SX current_state = casadi::SX::sym("x", state_dim_);
  casadi::SX ref_state = casadi::SX::sym("xr", state_dim_);

  initSys(params);
  initConstr(current_state, ref_state);
  initSolverArgs(params);
  initNLPAndSolverOptions(current_state, ref_state, params.tunning_params.timeout_controller_ms / 1000.0);
}

// outputs the control input, the predicted trajectory, and the solve status
std::tuple<Eigen::VectorXd, std::vector<Eigen::Vector4d>, utilities::PlanResult>
MPCCasadi::getMPCCommand(const Eigen::VectorXd& current_state,
                         const Eigen::VectorXd& ref_state, double safety_margin,
                         double repulsion_weight)
{
  // --- IMPORTANT STUFF ---
  // TODO use column-major format for distance buffers for the SDF map (I think we just have to modify
  // the relevant code in FUEL)
  // TODO implement the state-space model constraint so that it will choose the correct system matrices
  // based on the yaw angles of the predicted states
  // TODO get the Lyapunov threshold computation to work

  // --- OPTIMIZATIONS FOR EFFICIENCY ---
  // TODO try using FATROP as the solver; you can do this by simply changing "ipopt" to "fatrop"
  // TODO try using casadi::MX for the symbolics instead of casadi::SX; NOTE: the decision variable
  // it as being "not purely symbolic"
  // TODO try removing the terminal state, and instead use A * xi_{N-1} + B * mu_{N-1} as a replacement
  // TODO try removing the current state from the decision variable, which would reduce 9 dimensions
  // from the optimization problem and potentially increase performance
  // TODO replace local variables with member variables to reduce memory allocation overhead

  const auto t_build_start = std::chrono::steady_clock::now();

  MPC_safety_margin_ = safety_margin;
  repulsion_weight_ = repulsion_weight; // updated at runtime (0 during init, configured value after init)
  casadi::DM ref_state_casadi = eigenToCasadi(ref_state);
  casadi::DM current_state_casadi = eigenToCasadi(current_state);
  const size_t terminal_idx = selectSystemMatrices(ref_state(8));

  casadi::Function SDF = getSDFMap();
  setObstacleAvoidanceConstr(SDF);
  setStateSpaceConstr(current_state, ref_state);
  setTerminalConstr(current_state, ref_state, ref_state_casadi, terminal_idx);

  // update the constraints, cost and solver
  MPC_NLP_["g"] = constraints_;
  MPC_NLP_["f"] = stage_cost_ + getTerminalCost(terminal_idx) + getRepulsionCost(SDF);
  casadi::Function solver = casadi::nlpsol("solver", "ipopt", MPC_NLP_, solver_options_);

  // pass the current state and reference state along and compute the initial guess
  solver_args_["p"] = casadi::DM::vertcat({current_state_casadi, ref_state_casadi});
  // solver_args_["x0"] = POSS(current_state_casadi, ref_state_casadi); // !!! NOT POSS
  std::vector<casadi::DM> init_guess_vec;
  init_guess_vec.reserve(2 * N_ + 1);
  for (int i = 0; i < N_; i++) {
    init_guess_vec.push_back(current_state_casadi);
    init_guess_vec.push_back(casadi::DM::zeros(ctrl_input_dim_));
  }
  init_guess_vec.push_back(current_state_casadi);
  solver_args_["x0"] = casadi::DM::vertcat(init_guess_vec);

  // OPTIMIZATION!
  const auto t_solve_start = std::chrono::steady_clock::now();
  casadi::DMDict solver_output = solver(solver_args_);
  const auto t_solve_end = std::chrono::steady_clock::now();
  last_build_ms_ = std::chrono::duration<double>(t_solve_start - t_build_start).count() * 1000.0;
  last_solve_ms_ = std::chrono::duration<double>(t_solve_end - t_solve_start).count() * 1000.0;
  casadi::DM optimal_solution = solver_output["x"];
  prev_optimal_solution_ = optimal_solution; // store the result for next time

  // post-processing
  casadi::DM optimal_ctrl_input = optimal_solution(
    casadi::Slice(state_dim_, state_ctrl_input_dim_));
  std::vector<Eigen::Vector4d> predicted_traj;
  predicted_traj.reserve(N_ + 1);
  for (int i = 0; i < decision_var_dim_; i += state_ctrl_input_dim_) {
    casadi::DM pos = optimal_solution(casadi::Slice(i, i + 3));
    casadi::DM yaw = optimal_solution(i + state_dim_ - 1);
    casadi::DM pos_and_yaw = casadi::DM::vertcat({pos, yaw});
    predicted_traj.push_back(casadiToEigen(pos_and_yaw));
  }

  casadi::Dict stats = solver.stats();
  const std::string return_status = stats["return_status"].get_str();
  last_status_ = return_status;
  utilities::PlanResult status;
  if (return_status == "Solve_Succeeded" || return_status == "Solved_To_Acceptable_Level")
    status = utilities::PlanResult::Success;
  else if (return_status == "Maximum_WallTime_Exceeded" || return_status == "Maximum_CpuTime_Exceeded")
    status = utilities::PlanResult::Timeout;
  else
    status = utilities::PlanResult::InternalError;

  return {casadiToEigen(optimal_ctrl_input), predicted_traj, status};
}

// conversion from Eigen matrices to CasADi matices
casadi::DM MPCCasadi::eigenToCasadi(const Eigen::MatrixXd& eigen_matrix)
{
  casadi::DM casadi_matrix(eigen_matrix.rows(), eigen_matrix.cols());
  for (int i = 0; i < eigen_matrix.rows(); i++)
    for (int j = 0; j < eigen_matrix.cols(); j++)
      // CasADi uses a sparse matrix format, so the following lines is
      // (theoretically) very important for making the optimization faster
      if (std::abs(eigen_matrix(i, j)) >= zero_threshold_)
        casadi_matrix(i, j) = eigen_matrix(i, j);
  return casadi_matrix;
}

// conversion from CasADi vectors to Eigen vectors
Eigen::VectorXd MPCCasadi::casadiToEigen(const casadi::DM& casadi_vector)
{
  Eigen::Map<const Eigen::VectorXd> eigen_vector(
    casadi_vector.nonzeros().data(), casadi_vector.rows());
  return eigen_vector;
}

// state-space model system matrices (i.e., A and B)
void MPCCasadi::initSys(const utilities::AllParams& params)
{
  A_.reserve(params.sys_params.A_matrices.size());
  B_.reserve(params.sys_params.B_matrices.size());
  for (size_t i = 0; i < params.sys_params.A_matrices.size(); i++) {
    A_.push_back(eigenToCasadi(params.sys_params.A_matrices[i]));
    B_.push_back(eigenToCasadi(params.sys_params.B_matrices[i]));
  }

  P_.reserve(params.MPC_params.P_matrices.size());
  K_.reserve(params.MPC_params.K_matrices.size());
  for (size_t i = 0; i < params.MPC_params.P_matrices.size(); i++) {
    P_.push_back(eigenToCasadi(params.MPC_params.P_matrices[i]));
    K_.push_back(eigenToCasadi(params.MPC_params.K_matrices[i]));
  }

  if (P_.size() != A_.size() || K_.size() != A_.size())
    throw std::runtime_error("MPCCasadi: P/K matrix count (" + std::to_string(P_.size()) +
                             ") does not match A/B count (" + std::to_string(A_.size()) + ")");
}

// initialize constraints;
// format: [SDF/obstacles, terminal set, initial condition, state-space model]
void MPCCasadi::initConstr(const casadi::SX& current_state, const casadi::SX& ref_state)
{
  std::vector<casadi::SX> constraint_vec;
  constraint_vec.reserve(constraint_vec_size_);

  // placeholder for the obstacle avoidance constraints;
  // using the parametric version casadi::interpolant makes the program run slower than a rock
  constraint_vec.push_back(casadi::SX::zeros(N_));

  // placeholder for the terminal set constraint
  constraint_vec.push_back(0.0);

  // initial condition
  casadi::SX initial_state = predicted_states_(casadi::Slice(), 0);
  constraint_vec.push_back(initial_state - current_state);

  // placeholder for state-space model constraints
  for (int i = 0; i < N_; i++) {
    casadi::SX next_predicted_state =
      casadi::SX::mtimes(A_[0], predicted_states_(casadi::Slice(), i)) +
      casadi::SX::mtimes(B_[0], predicted_ctrl_inputs_(casadi::Slice(), i));
    constraint_vec.push_back(predicted_states_(casadi::Slice(), i + 1) - next_predicted_state);
  }

  constraints_ = casadi::SX::vertcat(constraint_vec);
}

// initialize solver_args_, which is really just specifying the upper
// and lower bounds of the decision variable and the constraints
void MPCCasadi::initSolverArgs(const utilities::AllParams& params)
{
  // bounds on the decision variable
  casadi::DM decision_var_lower_bound = eigenToCasadi(params.MPC_params.decision_var_lower_bound);
  casadi::DM decision_var_upper_bound = eigenToCasadi(params.MPC_params.decision_var_upper_bound);

  // Free xi_0
  const double inf = std::numeric_limits<double>::infinity();
  decision_var_lower_bound(casadi::Slice(0, state_dim_)) = -inf;
  decision_var_upper_bound(casadi::Slice(0, state_dim_)) = inf;

  // bounds on the constraints
  casadi::DM constraints_lower_bound = casadi::DM::zeros(num_constraints_);
  casadi::DM constraints_upper_bound = casadi::DM::zeros(num_constraints_);
  constraints_upper_bound(casadi::Slice(0, N_ + 1)) = std::numeric_limits<double>::infinity();

  // Disable the obstacle constraint on xi_0.
  constraints_lower_bound(0) = -inf;

  // arguments to the solver;
  // only the initial guess changes every timestep
  solver_args_["lbx"] = decision_var_lower_bound;
  solver_args_["ubx"] = decision_var_upper_bound;
  solver_args_["lbg"] = constraints_lower_bound;
  solver_args_["ubg"] = constraints_upper_bound;
}

// initialize MPC_NLP_ and solver_options_
void MPCCasadi::initNLPAndSolverOptions(const casadi::SX& current_state,
                                        const casadi::SX& ref_state,
                                        double MPC_max_time)
{
  // the NLP and solver options
  MPC_NLP_["x"] = getDecisionVar();
  ref_state_sym_ = ref_state;
  stage_cost_ = getStageCost(ref_state);
  MPC_NLP_["f"] = stage_cost_ + getTerminalCost(0); // replaced every cycle in getMPCCommand
  MPC_NLP_["p"] = casadi::SX::vertcat({current_state, ref_state});
  solver_options_["ipopt.print_level"] = 2; // IPOPT-specific option
  solver_options_["ipopt.max_wall_time"] = MPC_max_time;
  solver_options_["print_time"] = false;
}

// decision variable
// format: [xi_0, mu_0, xi_1, mu_1,..., xi_N]
casadi::SX MPCCasadi::getDecisionVar()
{
  std::vector<casadi::SX> decision_var_vec;
  decision_var_vec.reserve(2 * N_ + 1); // N + 1 states, N control inputs
  for (int i = 0; i < N_; i++) {
    // non-terminal predicted states and predicted control inputs
    decision_var_vec.push_back(predicted_states_(casadi::Slice(), i));
    decision_var_vec.push_back(predicted_ctrl_inputs_(casadi::Slice(), i));
  }
  decision_var_vec.push_back(predicted_states_(casadi::Slice(), N_)); // terminal state
  casadi::SX decision_var = casadi::SX::vertcat(decision_var_vec);
  return decision_var;
}

// stage cost only; Q_ and R_ do not depend on the equilibrium yaw, so this is built once. The terminal cost is split out into getTerminalCost because P does depend on it.
casadi::SX MPCCasadi::getStageCost(const casadi::SX& ref_state)
{
  casadi::SX cost = 0.0;
  for (int i = 0; i < N_; i++) {
    casadi::SX predicted_state = predicted_states_(casadi::Slice(), i);
    casadi::SX state_err = predicted_state - ref_state;
    casadi::SX ctrl_input_err = predicted_ctrl_inputs_(casadi::Slice(), i);
    cost += casadi::SX::mtimes({state_err.T(), Q_, state_err}) +
            casadi::SX::mtimes({ctrl_input_err.T(), R_, ctrl_input_err});
  }
  return cost;
}

// terminal cost, scheduled on the same yaw bin as the terminal state's dynamics
casadi::SX MPCCasadi::getTerminalCost(size_t sys_matrix_idx)
{
  casadi::SX terminal_state = predicted_states_(casadi::Slice(), N_);
  casadi::SX terminal_state_err = terminal_state - ref_state_sym_;
  return casadi::SX::mtimes({terminal_state_err.T(), P_[sys_matrix_idx], terminal_state_err});
}

casadi::Function MPCCasadi::getSDFMap()
{
  // Rebuild SDF_layout_ every call because the sliding-window local map origin/size changes after construction.
  if (!voxel_map_ptr_->getSDFGridLayout(SDF_layout_)) {
    casadi::SX pos = casadi::SX::sym("pos", 3);
    return casadi::Function("SDF_repulsion", {pos}, {casadi::SX::zeros(1)});
  }

  std::vector<double> col_major_distances;
  if (!voxel_map_ptr_->rowMajorToColumnMajor(col_major_distances)) {
    casadi::SX pos = casadi::SX::sym("pos", 3);
    return casadi::Function("SDF_repulsion", {pos}, {casadi::SX::zeros(1)});
  }

  return casadi::interpolant("SDF_repulsion", "linear", SDF_layout_, col_major_distances);
}

// penalizes predicted positions that are too close to obstacles
casadi::SX MPCCasadi::getRepulsionCost(casadi::Function SDF)
{
  casadi::SX repulsion_cost = 0.0;
  for (int i = 0; i <= N_; i++) {
    casadi::SX pos = predicted_states_(casadi::Slice(0, 3), i);
    casadi::SX dist = SDF(pos)[0];
    casadi::SX diff = repulsion_threshold_ - dist;
    repulsion_cost += casadi::SX::if_else(diff > 0,
                                          repulsion_weight_ * casadi::SX::exp(repulsion_alpha_ * diff),
                                          0.0);
  }
  return repulsion_cost;
}

// obstacle avoidance constraints via an SDF;
// casadi::interpolant takes its arguments by value and not by reference
void MPCCasadi::setObstacleAvoidanceConstr(casadi::Function SDF)
{
  for (int i = 0; i < N_; i++) {
    casadi::SX pos = predicted_states_(casadi::Slice(0, 3), i);
    constraints_(i) = SDF(pos)[0] - MPC_safety_margin_; // agent_size folded into obstacles_inflation; SDF(pos) returns a std::vector<casadi::SX>
  }
}

// state-space model constraints;
// we interpolate the yaw angles of current_state and ref_state to get an equilibrium yaw for
// every predicted state; then we pick the best A and B matrices from A_matrices_ and B_matrices_
// for each predicted timstep, and use that for the state-space model constraint of that timestep;
// note that this function appears in getMPCCommand and not the constructor;
// update: we are no longer interpolating the yaw
void MPCCasadi::setStateSpaceConstr(const Eigen::VectorXd& current_state,
                                    const Eigen::VectorXd& ref_state)
{
  // this is the difference in yaw between predicted timesteps,
  // which will get added to current_equilib_yaw every loop iteration
  double equilib_yaw_diff = (ref_state(8) - current_state(8)) / (N_ - 1);

  // main loop
  double current_equilib_yaw = current_state(8); // the yaw of the current predicted timestep
  for (int i = 0; i < N_; i++) {
    size_t sys_matrix_idx = selectSystemMatrices(current_equilib_yaw);
    constraints_(casadi::Slice(SSC_start_idx_ + state_dim_ * i, SSC_start_idx_ + state_dim_ * (i + 1))) =
      predicted_states_(casadi::Slice(), i + 1) -
      casadi::SX::mtimes(A_[sys_matrix_idx], predicted_states_(casadi::Slice(), i)) -
      casadi::SX::mtimes(B_[sys_matrix_idx], predicted_ctrl_inputs_(casadi::Slice(), i));
    current_equilib_yaw += equilib_yaw_diff;
  }
}

void MPCCasadi::setTerminalConstr(const Eigen::VectorXd& current_state,
                                  const Eigen::VectorXd& ref_state,
                                  const casadi::DM& ref_state_casadi,
                                  size_t sys_matrix_idx)
{
  double lyapunov_threshold = DSM_ptr_->getLyapunovThreshold(current_state, ref_state); // TODO this is currently erroring
  casadi::SX terminal_state = predicted_states_(casadi::Slice(), N_);
  casadi::SX terminal_state_err = terminal_state - casadi::SX(ref_state_casadi);
  casadi::SX lyapunov_value = casadi::SX::mtimes({terminal_state_err.T(), P_[sys_matrix_idx], terminal_state_err});
  constraints_(TSC_idx_) = lyapunov_threshold - lyapunov_value;
}

// the output is based on the equilibrium yaw angle given to it
size_t MPCCasadi::selectSystemMatrices(double yaw)
{
  if (yaw < 0) yaw += 2 * M_PI; // normalize the yaw to the range [0, 2 * pi]
  size_t sys_matrix_idx = std::lround(yaw / equilib_yaw_interval_);
  if (sys_matrix_idx == A_.size()) sys_matrix_idx = 0; // ensures sys_matrix_idx won't cause probelms
  return sys_matrix_idx;
}

// initialize the decision variable using padded one-step shift (POSS);
// taken from "A Terminal State Feasibility Governor for Real-Time Nonlinear Model Predictive
// Control over Arbitrary Horizons," it basically modifies the optimal control inputs and
// predicted states from the last timestep so that they act as better warm starts
casadi::DM MPCCasadi::POSS(const casadi::DM& current_state, const casadi::DM& ref_state)
{
  // use the LQR controller to approximate a solution to the optimization problem
  casadi::DM prev_terminal_state = prev_optimal_solution_(casadi::Slice(decision_var_dim_ - state_dim_, decision_var_dim_));

  // choose the correct system matrices based on the reference yaw
  double ref_yaw = static_cast<double>(ref_state(8));
  size_t sys_matrix_idx = selectSystemMatrices(ref_yaw);
  casadi::DM u_LQR = casadi::SX::mtimes(K_[sys_matrix_idx], ref_state - prev_terminal_state);
  casadi::DM padded_terminal_state =
    casadi::SX::mtimes(A_[sys_matrix_idx], prev_terminal_state) +
    casadi::SX::mtimes(B_[sys_matrix_idx], u_LQR);

  // discard the first control input and state in prev_optimal_solution_,
  // append padded_terminal_state and u_LQR and prepend current_state
  casadi::DM decision_var_init = casadi::DM::vertcat(
    {current_state,
     prev_optimal_solution_(casadi::Slice(state_ctrl_input_dim_ + state_dim_, decision_var_dim_)),
     u_LQR,
     padded_terminal_state});

  return decision_var_init;
}
