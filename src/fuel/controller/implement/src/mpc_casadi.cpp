#include "mpc_casadi.h"
#include <chrono>
#include <cmath>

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
  zero_threshold_(params.tunning_params.zero_threshold),
  equilib_yaw_interval_(params.sys_params.equilib_yaw_interval),
  agent_size_(params.sys_params.agent_size),
  DSM_ptr_(DSM_ptr),
  repulsion_weight_(params.MPC_params.repulsion_weight),
  repulsion_threshold_(params.MPC_params.repulsion_threshold),
  repulsion_alpha_(params.MPC_params.repulsion_alpha),
  voxel_map_ptr_(voxel_map_ptr),
  logger_(logger), // std::cout and std::ofstream sometimes doesn't work
  solver_plugin_(params.MPC_params.solver_plugin),
  sqp_max_iter_(params.MPC_params.sqp_max_iter),
  qp_max_iter_(params.MPC_params.qp_max_iter),
  sqp_verbose_(params.MPC_params.sqp_verbose),
  predicted_states_(casadi::SX::sym("xi", state_dim_, N_ + 1)),
  predicted_ctrl_inputs_(casadi::SX::sym("mu", ctrl_input_dim_, N_)),
  prev_optimal_solution_(eigenToCasadi(params.MPC_params.decision_var_init))
{
  initSys(params);
  initSolverArgs(params);
  initSolverOptions(params.tunning_params.timeout_controller_ms / 1000.0);
  buildSolverFromMapParams();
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
  // TODO try using FATROP as the solver; NOTE: fatrop is NOT compiled into the CasADi at
  // /usr/local, so swapping "ipopt" for "fatrop" throws at runtime until CasADi is rebuilt
  // TODO try sqpmethod + qrqp: measured ~2x faster than ipopt on this NLP, and it satisfies
  // the constraints to machine precision instead of to a barrier tolerance
  // TODO try using casadi::MX for the symbolics instead of casadi::SX; NOTE: the decision variable
  // it as being "not purely symbolic"
  // TODO try removing the terminal state, and instead use A * xi_{N-1} + B * mu_{N-1} as a replacement
  // TODO try removing the current state from the decision variable, which would reduce 9 dimensions
  // from the optimization problem and potentially increase performance
  // TODO warm start from the previous solution (POSS below) plus lam_g0/lam_x0; now that the
  // solver persists across cycles this is finally possible

  const auto t_prep_start = std::chrono::steady_clock::now();
  last_build_ms_ = 0.0;

  MPC_safety_margin_ = safety_margin;
  repulsion_weight_ = repulsion_weight; // updated at runtime (0 during init, configured value after init)
  casadi::DM ref_state_casadi = eigenToCasadi(ref_state);
  casadi::DM current_state_casadi = eigenToCasadi(current_state);
  const size_t terminal_idx = selectSystemMatrices(ref_state(8));

  // refreshes the sliding-window origin; the solver itself was built in the constructor, so this only ever rebuilds if the map parameters were missing back then
  if (!ensureSolver()) {
    last_prep_ms_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_prep_start).count() * 1000.0 - last_build_ms_;
    last_solve_ms_ = 0.0;
    last_status_ = "No_Map";
    return {Eigen::VectorXd::Zero(ctrl_input_dim_), {}, utilities::PlanResult::InternalError};
  }

  std::vector<double> SDF_coeffs;
  if (!voxel_map_ptr_->rowMajorToColumnMajor(SDF_coeffs) || static_cast<int>(SDF_coeffs.size()) != SDF_coeff_count_) {
    RCLCPP_WARN_THROTTLE(logger_, clock_, 1000,
                         "[MPC] SDF buffer is %zu values but the solver expects %d, using a zero "
                         "SDF for this cycle",
                         SDF_coeffs.size(), SDF_coeff_count_);
    SDF_coeffs.assign(SDF_coeff_count_, 0.0);
  }

  const double lyapunov_threshold = DSM_ptr_->getLyapunovThreshold(current_state, ref_state);
  solver_args_["p"] = packParams(current_state, ref_state, current_state_casadi, ref_state_casadi,
                                 lyapunov_threshold, terminal_idx, SDF_coeffs);

  // compute the initial guess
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
  casadi::DMDict solver_output;
  try {
    if (solve_time_limit_) solve_time_limit_->arm();
    solver_output = solver_(solver_args_);
  } catch (const std::exception& e) {
    const auto t_fail = std::chrono::steady_clock::now();
    last_prep_ms_ =
      std::chrono::duration<double>(t_solve_start - t_prep_start).count() * 1000.0 - last_build_ms_;
    last_solve_ms_ = std::chrono::duration<double>(t_fail - t_solve_start).count() * 1000.0;
    last_status_ = "Exception";
    last_iter_count_ = -1;
    RCLCPP_ERROR_THROTTLE(logger_, clock_, 1000, "[MPC] %s threw during solve: %s", solver_plugin_.c_str(), e.what());
    return {Eigen::VectorXd::Zero(ctrl_input_dim_), {}, utilities::PlanResult::InternalError};
  }
  const auto t_solve_end = std::chrono::steady_clock::now();
  last_prep_ms_ =
    std::chrono::duration<double>(t_solve_start - t_prep_start).count() * 1000.0 - last_build_ms_;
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

  casadi::Dict stats = solver_.stats();
  last_status_ = (stats.count("return_status") && stats.at("return_status").is_string()) ? stats.at("return_status").as_string() : "Unknown";
  last_iter_count_ = (stats.count("iter_count") && stats.at("iter_count").is_int()) ? static_cast<int>(stats.at("iter_count").as_int()) : -1;
  const utilities::PlanResult status = classifySolveStatus(last_status_);

  RCLCPP_DEBUG_THROTTLE(logger_, clock_, 1000,
                        "[MPC solve] %s | %s | %d iters | prep %.1f ms | solve %.1f ms",
                        solver_plugin_.c_str(), last_status_.c_str(), last_iter_count_,
                        last_prep_ms_, last_solve_ms_);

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

void MPCCasadi::initSolverOptions(double MPC_max_time)
{
  solver_options_["print_time"] = false;

  if (solver_plugin_ == "sqpmethod") {
    solver_options_["qpsol"] = "qrqp";
    solver_options_["max_iter"] = sqp_max_iter_;
    solver_options_["print_header"] = false;
    solver_options_["print_status"] = false;
    solver_options_["print_iteration"] = sqp_verbose_;
    casadi::Dict qpsol_options;
    qpsol_options["print_iter"] = false;
    qpsol_options["print_header"] = false;
    qpsol_options["error_on_fail"] = true;
    qpsol_options["max_iter"] = qp_max_iter_;
    solver_options_["qpsol_options"] = qpsol_options;
    solve_time_limit_ = std::make_shared<SolveTimeLimit>(MPC_max_time * 1000.0);
    solver_options_["iteration_callback"] = *solve_time_limit_;
  } else {
    solver_options_["ipopt.print_level"] = 2; // IPOPT-specific option
    solver_options_["ipopt.max_wall_time"] = MPC_max_time;
  }
}

utilities::PlanResult MPCCasadi::classifySolveStatus(const std::string& return_status)
{
  if (return_status == "Solve_Succeeded" || return_status == "Solved_To_Acceptable_Level")
    return utilities::PlanResult::Success;

  if (return_status == "Maximum_WallTime_Exceeded" ||
      return_status == "Maximum_CpuTime_Exceeded" ||
      return_status == "Maximum_Iterations_Exceeded" ||
      return_status == "User_Requested_Stop")
    return utilities::PlanResult::Timeout;

  RCLCPP_WARN_THROTTLE(logger_, clock_, 1000, "[MPC] %s returned \"%s\", treating it as a failure",
                       solver_plugin_.c_str(), return_status.c_str());
  return utilities::PlanResult::InternalError;
}

void MPCCasadi::buildSolverFromMapParams()
{
  SDF_resolution_ = voxel_map_ptr_->getResolution();
  const Eigen::Vector3d local_map_size = voxel_map_ptr_->getLocalMapSize();
  if (SDF_resolution_ <= 0.0 || local_map_size.minCoeff() <= 0.0) {
    RCLCPP_WARN(logger_,
                "[MPC] Local map parameters unavailable at construction (resolution %.3f, size "
                "%.2fx%.2fx%.2f) — deferring the solver build to the first control cycle, which "
                "will overrun the control period once",
                SDF_resolution_, local_map_size(0), local_map_size(1), local_map_size(2));
    return;
  }

  // must match SDFMap's local_map_voxel_num_ = ceil(local_map_size_ / resolution_)
  std::vector<int> dims(3);
  for (int dim = 0; dim < 3; dim++)
    dims[dim] = static_cast<int>(std::ceil(local_map_size(dim) / SDF_resolution_));
  buildSolver(dims);
}

// refreshes the sliding-window origin and makes sure a solver exists for the current dimensions
bool MPCCasadi::ensureSolver()
{
  Eigen::Vector3i map_dims;
  if (!voxel_map_ptr_->getSDFGeometry(map_dims, SDF_first_voxel_centre_)) {
    RCLCPP_WARN_THROTTLE(logger_, clock_, 1000, "[MPC] Local map unavailable, no SDF geometry");
    return false;
  }
  SDF_resolution_ = voxel_map_ptr_->getResolution();
  if (SDF_resolution_ <= 0.0) {
    RCLCPP_ERROR_THROTTLE(logger_, clock_, 1000,
                          "[MPC] Non-positive map resolution (%f), cannot map positions to the SDF grid",
                          SDF_resolution_);
    return false;
  }

  std::vector<int> dims{map_dims(0), map_dims(1), map_dims(2)};

  if (!solver_built_) {
    buildSolver(dims);
  } else if (dims != SDF_dims_) {
    RCLCPP_WARN(logger_, "[MPC] Local map dimensions changed %dx%dx%d -> %dx%dx%d, rebuilding solver",
                SDF_dims_[0], SDF_dims_[1], SDF_dims_[2], dims[0], dims[1], dims[2]);
    buildSolver(dims);
  }
  return true;
}

void MPCCasadi::buildSolver(const std::vector<int>& SDF_dims)
{
  const auto t_start = std::chrono::steady_clock::now();

  SDF_dims_ = SDF_dims;
  SDF_coeff_count_ = SDF_dims[0] * SDF_dims[1] * SDF_dims[2];

  casadi::SX current_state_sym = casadi::SX::sym("x", state_dim_);
  casadi::SX ref_state_sym = casadi::SX::sym("xr", state_dim_);
  casadi::SX safety_margin_sym = casadi::SX::sym("margin");
  casadi::SX lyapunov_threshold_sym = casadi::SX::sym("lyap_thr");
  casadi::SX repulsion_weight_sym = casadi::SX::sym("w_rep");
  casadi::SX SDF_first_voxel_centre_sym = casadi::SX::sym("sdf_first_voxel_centre", 3);
  casadi::SX A_sym = casadi::SX::sym("A", state_dim_, state_dim_ * N_);
  casadi::SX B_sym = casadi::SX::sym("B", state_dim_, ctrl_input_dim_ * N_);
  casadi::SX P_sym = casadi::SX::sym("P", state_dim_, state_dim_);
  casadi::SX SDF_coeffs_sym = casadi::SX::sym("sdf", SDF_coeff_count_);

  std::vector<std::vector<double>> index_grid(3);
  for (int dim = 0; dim < 3; dim++) {
    index_grid[dim].resize(SDF_dims[dim]);
    for (int i = 0; i < SDF_dims[dim]; i++)
      index_grid[dim][i] = i;
  }
  casadi::Dict interp_options;
  interp_options["lookup_mode"] = std::vector<std::string>{"exact", "exact", "exact"};
  casadi::Function SDF = // parametric version of casadi::interpolant
    casadi::interpolant("SDF_repulsion", "linear", index_grid, 1, interp_options);

  // one SDF evaluation per predicted node, shared by the obstacle constraint and the repulsion cost
  std::vector<casadi::SX> SDF_at_node(N_ + 1);
  for (int i = 0; i <= N_; i++) {
    casadi::SX grid_coord =
      (predicted_states_(casadi::Slice(0, 3), i) - SDF_first_voxel_centre_sym) / SDF_resolution_;
    SDF_at_node[i] = SDF(std::vector<casadi::SX>{grid_coord, SDF_coeffs_sym})[0];
  }

  // --- constraints: [SDF/obstacles, terminal set, initial condition, state-space model] ---
  std::vector<casadi::SX> constraint_vec;
  constraint_vec.reserve(constraint_vec_size_);

  casadi::SX obstacle_constr = casadi::SX::zeros(N_);
  for (int i = 0; i < N_; i++)
    obstacle_constr(i) = SDF_at_node[i] - safety_margin_sym; // agent_size folded into obstacles_inflation
  constraint_vec.push_back(obstacle_constr);

  casadi::SX terminal_state_err = predicted_states_(casadi::Slice(), N_) - ref_state_sym;
  casadi::SX lyapunov_value =
    casadi::SX::mtimes({terminal_state_err.T(), P_sym, terminal_state_err});
  constraint_vec.push_back(lyapunov_threshold_sym - lyapunov_value);

  constraint_vec.push_back(predicted_states_(casadi::Slice(), 0) - current_state_sym);

  // the per-timestep A/B are selected by yaw in packParams and arrive here as parameters,
  // so yaw scheduling costs a rebuild no longer
  for (int i = 0; i < N_; i++) {
    casadi::SX A_i = A_sym(casadi::Slice(), casadi::Slice(state_dim_ * i, state_dim_ * (i + 1)));
    casadi::SX B_i =
      B_sym(casadi::Slice(), casadi::Slice(ctrl_input_dim_ * i, ctrl_input_dim_ * (i + 1)));
    constraint_vec.push_back(predicted_states_(casadi::Slice(), i + 1) -
                             casadi::SX::mtimes(A_i, predicted_states_(casadi::Slice(), i)) -
                             casadi::SX::mtimes(B_i, predicted_ctrl_inputs_(casadi::Slice(), i)));
  }

  // --- cost: stage + terminal + repulsion ---
  casadi::SX cost = getStageCost(ref_state_sym);
  cost += casadi::SX::mtimes({terminal_state_err.T(), P_sym, terminal_state_err});
  for (int i = 0; i <= N_; i++) {
    casadi::SX diff = repulsion_threshold_ - SDF_at_node[i];
    cost += casadi::SX::if_else(
      diff > 0, repulsion_weight_sym * casadi::SX::exp(repulsion_alpha_ * diff), 0.0);
  }

  // p layout: [current state, ref state, safety margin, Lyapunov threshold, repulsion weight,
  // SDF_first_voxel_centre(3), A_0 ... A_{N-1}, B_0 ... B_{N-1}, P, SDF coeffs]
  casadi::SXDict MPC_NLP;
  MPC_NLP["x"] = getDecisionVar();
  MPC_NLP["f"] = cost;
  MPC_NLP["g"] = casadi::SX::vertcat(constraint_vec);
  MPC_NLP["p"] = casadi::SX::vertcat(
    {current_state_sym, ref_state_sym, safety_margin_sym, lyapunov_threshold_sym,
     repulsion_weight_sym, SDF_first_voxel_centre_sym,
     casadi::SX::reshape(A_sym, state_dim_ * state_dim_ * N_, 1),
     casadi::SX::reshape(B_sym, state_dim_ * ctrl_input_dim_ * N_, 1),
     casadi::SX::reshape(P_sym, state_dim_ * state_dim_, 1), SDF_coeffs_sym});

  solver_ = casadi::nlpsol("solver", solver_plugin_, MPC_NLP, solver_options_);
  solver_built_ = true;
  solver_build_count_++;
  last_build_ms_ =
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count() * 1000.0;
  RCLCPP_INFO(logger_, "[MPC] Built %s solver #%d for a %dx%dx%d SDF (%d coeffs) in %.1f ms", solver_plugin_.c_str(), solver_build_count_, SDF_dims[0], SDF_dims[1], SDF_dims[2], SDF_coeff_count_, last_build_ms_);
}

// assembles "p" for one cycle; the layout must mirror buildSolver's
casadi::DM MPCCasadi::packParams(const Eigen::VectorXd& current_state,
                                 const Eigen::VectorXd& ref_state,
                                 const casadi::DM& current_state_casadi,
                                 const casadi::DM& ref_state_casadi,
                                 double lyapunov_threshold,
                                 size_t terminal_idx,
                                 const std::vector<double>& SDF_coeffs)
{
  // same per-timestep yaw schedule the state-space constraint used to be rebuilt with: interpolate the equilibrium yaw across the horizon and pick A/B for each timestep. NOTE: the yaws come from the Eigen states, not the CasADi ones, because eigenToCasadi drops anything below zero_threshold_ to a structural zero
  const double equilib_yaw_diff = (ref_state(8) - current_state(8)) / (N_ - 1);
  double current_equilib_yaw = current_state(8);
  std::vector<casadi::DM> A_vec, B_vec;
  A_vec.reserve(N_);
  B_vec.reserve(N_);
  for (int i = 0; i < N_; i++) {
    const size_t sys_matrix_idx = selectSystemMatrices(current_equilib_yaw);
    A_vec.push_back(A_[sys_matrix_idx]);
    B_vec.push_back(B_[sys_matrix_idx]);
    current_equilib_yaw += equilib_yaw_diff;
  }

  casadi::DM SDF_first_voxel_centre_dm = casadi::DM::zeros(3);
  for (int dim = 0; dim < 3; dim++)
    SDF_first_voxel_centre_dm(dim) = SDF_first_voxel_centre_(dim);

  casadi::DM params = casadi::DM::densify(casadi::DM::vertcat(
    {current_state_casadi, ref_state_casadi, MPC_safety_margin_, lyapunov_threshold,
     repulsion_weight_, SDF_first_voxel_centre_dm,
     casadi::DM::reshape(casadi::DM::horzcat(A_vec), state_dim_ * state_dim_ * N_, 1),
     casadi::DM::reshape(casadi::DM::horzcat(B_vec), state_dim_ * ctrl_input_dim_ * N_, 1),
     casadi::DM::reshape(P_[terminal_idx], state_dim_ * state_dim_, 1),
     casadi::DM(SDF_coeffs)}));

  // guards against this function and buildSolver drifting out of sync
  const casadi_int expected = solver_.size1_in("p");
  if (params.numel() != expected)
    throw std::runtime_error("MPCCasadi::packParams: built p of size " +
                             std::to_string(params.numel()) + " but the solver expects " +
                             std::to_string(expected) + " — the p layout is out of sync");
  return params;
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

// stage cost only; the terminal cost is added in buildSolver because it needs the P parameter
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
