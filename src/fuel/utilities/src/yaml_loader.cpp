#include "utilities/yaml_loader.h"

// TODO split yaml_loader up so that each module (e.g., MPC) computes their own
// parameters instead of piling them up here in one file

// functions for converting between YAML::Node and Eigen::VectorXd
namespace YAML
{
  template <>
  struct convert<Eigen::VectorXd> {
    static YAML::Node encode(const Eigen::VectorXd& eigen_vector)
    {
      YAML::Node YAML_node;
      int idx;
      for (idx = 0; idx < eigen_vector.rows(); idx++)
        YAML_node.push_back(eigen_vector(idx));
      return YAML_node;
    }

    static bool decode(const YAML::Node& YAML_node, Eigen::VectorXd& eigen_vector)
    {
      if (!YAML_node.IsSequence())
        return false;
      eigen_vector.resize(YAML_node.size());
      for (size_t idx = 0; idx < YAML_node.size(); idx++)
        eigen_vector(idx) = YAML_node[idx].as<double>();
      return true;
    }
  };
} // namespace YAML

namespace utilities
{
  AllParams loadParamsFromYaml(const std::string& file_path)
  {
    AllParams params;
    YAML::Node config = YAML::LoadFile(file_path);

    loadTunningParams(params, config);
    loadSysParams(params, config);
    loadConstraints(params, config);
    loadMPCParams(params, config);
    loadGovernorParams(params, config);
    loadPathPlannerParams(params, config);
    loadSFCParams(params, config);

    return params;
  }

  void loadTunningParams(AllParams& params, const YAML::Node& config)
  {
    params.tunning_params.zero_threshold = config["zero_threshold"].as<double>();
    params.tunning_params.ctrl_freq = config["ctrl_freq"].as<double>();
    params.tunning_params.global_map_update_freq = config["global_map_update_freq"].as<double>();
    params.tunning_params.local_map_update_freq = config["local_map_update_freq"].as<double>();
    params.tunning_params.global_plan_freq = config["global_plan_freq"].as<double>();
    params.tunning_params.use_local_map = config["use_local_map"].as<bool>();
    params.tunning_params.target_reached_tolerance = config["target_reached_tolerance"].as<double>();
    params.tunning_params.use_FUEL_flag = config["use_FUEL_flag"].as<bool>();
    params.tunning_params.MPC_safety_margin = config["MPC_safety_margin"].as<double>();
    params.tunning_params.timeout_map_init = config["timeout_map_init"].as<double>();
    params.tunning_params.timeout_global_planner_ms = config["timeout_global_planner_ms"].as<double>();
    params.tunning_params.timeout_local_planner_ms = config["timeout_local_planner_ms"].as<double>();
    params.tunning_params.timeout_sfc_ms = config["timeout_sfc_ms"].as<double>();
    params.tunning_params.timeout_governor_ms = config["timeout_governor_ms"].as<double>();
    params.tunning_params.timeout_controller_ms = config["timeout_controller_ms"].as<double>();
    params.tunning_params.max_poll_failures = config["max_poll_failures"].as<int>();
    params.tunning_params.dynamic_obs_inflation = config["dynamic_obs_inflation"].as<Eigen::VectorXd>();
    params.tunning_params.global_planner_choice = config["global_planner_choice"].as<std::string>();
    params.tunning_params.local_planner_choice = config["local_planner_choice"].as<std::string>();
  }

  void loadSysParams(AllParams& params, const YAML::Node& config)
  {
    // generic parameters
    params.sys_params.g = config["g"].as<double>();
    params.sys_params.agent_mass = config["agent_mass"].as<double>();
    params.sys_params.agent_size = config["agent_size"].as<double>();
    params.sys_params.max_thrust = config["max_thrust"].as<double>();
    params.sys_params.state_dim = config["state_dim"].as<int>();
    params.sys_params.ctrl_input_dim = config["ctrl_input_dim"].as<int>();
    params.sys_params.state_ctrl_input_dim = params.sys_params.state_dim + params.sys_params.ctrl_input_dim;
    params.sys_params.equilib_dim = config["equilib_dim"].as<int>();
    int equilib_yaw_intervals = config["equilib_yaw_intervals"].as<int>();
    params.sys_params.equilib_yaw_interval = 2 * M_PI / equilib_yaw_intervals;
    double sampling_time = params.sys_params.sampling_time = config["sampling_time"].as<double>();
    int num_intervals = params.sys_params.discretization_integration_num_intervals =
      config["discretization_integration_num_intervals"].as<int>();

    // --- SYSTEM MATRICES ---

    // things that are the same for every syste matrix
    Eigen::Matrix3d G; // intermediate matrix
    Eigen::MatrixXd A_continuous(9, 9);
    A_continuous.setZero();
    A_continuous.block(0, 3, 3, 3).setIdentity();
    Eigen::MatrixXd B_continuous(9, 4);
    B_continuous.setZero();
    B_continuous.block(6, 1, 3, 3).setIdentity();
    B_continuous(5, 0) = 1.0 / params.sys_params.agent_mass;

    // loop over the equilibrium yaw angles from 0 to 360 degrees
    for (double equilib_yaw = 0.0; equilib_yaw < 2 * M_PI;
         equilib_yaw += params.sys_params.equilib_yaw_interval) {
      // constuction of the continuous-time A and B system matrices
      double sin_equilib_yaw = std::sin(equilib_yaw);
      double cos_equilib_yaw = std::cos(equilib_yaw);
      // clang-format off
      G << sin_equilib_yaw, cos_equilib_yaw, 0.0,
          -cos_equilib_yaw, sin_equilib_yaw, 0.0,
           0.0,             0.0,             0.0;
      // clang-format on
      G *= params.sys_params.g;
      A_continuous.block(3, 6, 3, 3) = G;

      // --- DISCRETIZATION ---
      // zero-order hold is used (taken from the MECH 468/509 lecture notes)

      // A_discrete = exp(AT)
      params.sys_params.A_matrices.push_back((A_continuous * sampling_time).exp());

      // B_discrete = (integral_0^T exp(At) dt) * B
      // we do the integration using the trapezoidal rule
      Eigen::MatrixXd integral(9, 9);
      integral.setIdentity(); // setting it to the identity matrix takes care of left endpoint
      for (int j = 1; j < num_intervals; j++)
        // points between the left and right endpoints
        integral += 2.0 * (A_continuous * (sampling_time * j / num_intervals)).exp();
      integral += (A_continuous * sampling_time).exp(); // right endpoint
      integral *= sampling_time / (2.0 * num_intervals);
      params.sys_params.B_matrices.push_back(integral * B_continuous);
    }

    // so that we don't need to change code that uses A_matrix or B_matrix
    params.sys_params.A_matrix = params.sys_params.A_matrices[0];
    params.sys_params.B_matrix = params.sys_params.B_matrices[0];
  }

  void loadConstraints(AllParams& params, const YAML::Node& config)
  {
    params.MPC_params.N = config["N"].as<int>();
    params.constraints.ctrl_input_min = config["ctrl_input_min"].as<Eigen::VectorXd>();
    params.constraints.ctrl_input_max = config["ctrl_input_max"].as<Eigen::VectorXd>();
    params.constraints.state_max = config["state_max"].as<Eigen::VectorXd>();
    params.constraints.state_min = -params.constraints.state_max;
    params.constraints.num_constraints = (params.MPC_params.N + 1) * (params.sys_params.state_dim + 1);
  }

  void loadMPCParams(AllParams& params, const YAML::Node& config)
  {
    Eigen::VectorXd Q_diag = config["Q_MPC_diagonal"].as<Eigen::VectorXd>();
    params.MPC_params.Q_matrix = Q_diag.asDiagonal();
    Eigen::VectorXd R_diag = config["R_MPC_diagonal"].as<Eigen::VectorXd>();
    params.MPC_params.R_matrix = R_diag.asDiagonal();
    params.MPC_params.repulsion_weight = config["repulsion_weight"].as<double>();
    params.MPC_params.repulsion_threshold = config["repulsion_threshold"].as<double>();
    params.MPC_params.repulsion_alpha = config["repulsion_alpha"].as<double>();
    computeMPCParams(params);
  }

  // this function calculatres all parameters that aren't directly loaded from the YAML file
  void computeMPCParams(AllParams& params)
  {
    // shorthands
    int state_dim = params.sys_params.state_dim;

    params.MPC_params.decision_var_dim = params.MPC_params.N * params.sys_params.state_ctrl_input_dim + state_dim;
    params.MPC_params.decision_var_init = Eigen::VectorXd::Zero(params.MPC_params.decision_var_dim);

    // compute a P and a K for every equilibrium yaw angle
    params.MPC_params.P_matrices.resize(params.sys_params.A_matrices.size());
    params.MPC_params.K_matrices.resize(params.sys_params.A_matrices.size());
    for (Eigen::Index i = 0; i < params.sys_params.A_matrices.size(); i++) {
      std::tie(params.MPC_params.P_matrices[i], params.MPC_params.K_matrices[i]) =
        solveLQR(params.sys_params.A_matrices[i],
                 params.sys_params.B_matrices[i],
                 params.MPC_params.Q_matrix,
                 params.MPC_params.R_matrix,
                 params.sys_params.state_dim);
    }
    params.MPC_params.P_matrix = params.MPC_params.P_matrices[0];
    params.MPC_params.K_matrix = params.MPC_params.K_matrices[0];

    // decision variable upper bound
    Eigen::VectorXd state_ctrl_input_max(params.sys_params.state_ctrl_input_dim);
    state_ctrl_input_max
      << params.constraints.state_max,
      params.constraints.ctrl_input_max;
    params.MPC_params.decision_var_upper_bound.resize(params.MPC_params.decision_var_dim);
    params.MPC_params.decision_var_upper_bound
      << state_ctrl_input_max.colwise().replicate(params.MPC_params.N),
      params.constraints.state_max;

    // decision variable lower bound
    Eigen::VectorXd state_ctrl_input_min(params.sys_params.state_ctrl_input_dim);
    state_ctrl_input_min
      << params.constraints.state_min,
      params.constraints.ctrl_input_min;
    params.MPC_params.decision_var_lower_bound.resize(params.MPC_params.decision_var_dim);
    params.MPC_params.decision_var_lower_bound
      << state_ctrl_input_min.colwise().replicate(params.MPC_params.N),
      params.constraints.state_min;

    // state-space constraint matrix
    params.MPC_params.state_space_constr = Eigen::MatrixXd::Zero( // initialize it to zero, otherwise we will be accessing rows that don't exist
      state_dim * (params.MPC_params.N + 1), params.MPC_params.decision_var_dim);
    params.MPC_params.state_space_constr.topLeftCorner(state_dim, state_dim).setIdentity(); // the first timestep is special since it is the initial condition
    int row_start_idx = state_dim;
    int col_start_idx = 0;
    for (int i = 1; i < params.MPC_params.N; i++) {
      params.MPC_params.state_space_constr.block(
        row_start_idx, col_start_idx,
        state_dim, params.sys_params.state_ctrl_input_dim + state_dim)
        << params.sys_params.A_matrix,
        params.sys_params.B_matrix,
        Eigen::MatrixXd::Identity(state_dim, state_dim); // set a part of the matrix to [A, B, -I]
      row_start_idx += state_dim;
      col_start_idx += params.sys_params.state_ctrl_input_dim;
    }

    // convert state_space_constr to the format that IPOPT uses (i.e., a 1D array)
    // we basically just loop over the entire matrix and extract the row and column indices of nonzero elements
    params.MPC_params.state_space_constr_array.resize(params.MPC_params.state_space_constr.size());
    params.MPC_params.state_space_constr_row_indices.resize(params.MPC_params.state_space_constr.size());
    params.MPC_params.state_space_constr_col_indices.resize(params.MPC_params.state_space_constr.size());
    int k = 0; // the current index of state_space_constr_array/row_indices/col_indices
    for (int i = 0; i < params.MPC_params.state_space_constr.rows(); i++)
      for (int j = 0; j < params.MPC_params.state_space_constr.rows(); j++) {
        double state_space_constr_element = params.MPC_params.state_space_constr(i, j);
        if (std::abs(state_space_constr_element) > params.tunning_params.zero_threshold) {
          params.MPC_params.state_space_constr_array(k) = state_space_constr_element;
          params.MPC_params.state_space_constr_row_indices(k) = i;
          params.MPC_params.state_space_constr_col_indices(k) = j;
          k++;
        }
      }

    // // TODO implement stuff for quadratic_weight (or just make a loop for computing the cost function)
    // params.MPC_params.quadratic_weight;
  }

  // solver for the discrete Riccati equation;
  // the algorithm used is from "Structure-Preserving Algorithms for Periodic Discrete-Time Algebraic Riccati Equations";
  // it outputs P and K as a std::pair
  std::pair<Eigen::MatrixXd, Eigen::MatrixXd>
  solveLQR(const Eigen::MatrixXd& A,
           const Eigen::MatrixXd& B,
           const Eigen::MatrixXd& Q,
           const Eigen::MatrixXd& R,
           int state_dim,
           double tolerance,
           int max_iter)
  {
    // initialization
    Eigen::MatrixXd A0 = A; // called A0 to differentiate it from A
    Eigen::MatrixXd G = B * R.inverse() * B.transpose();
    Eigen::MatrixXd P = Q;

    // the solver loop
    Eigen::MatrixXd I = Eigen::MatrixXd::Identity(state_dim, state_dim);
    Eigen::MatrixXd A0_next;
    Eigen::MatrixXd G_next;
    Eigen::MatrixXd P_next;
    for (int iter = 0; iter < max_iter; iter++) {
      // compute values for the next iteration
      A0_next = A0 * (I + G * P).inverse() * A0;
      G_next = G + A0 * (I + G * P).inverse() * G * A0.transpose();
      P_next = P + A0.transpose() * P * (I + G * P).inverse() * A0;

      // update (cwiseAbs() computes the component-wise absolute value)
      if ((P_next - P).cwiseAbs().maxCoeff() < tolerance)
        break;
      A0 = A0_next;
      G = G_next;
      P = P_next;
    }

    // return the LQR cost matrix and gain matrix
    Eigen::MatrixXd K = (R + B.transpose() * P * B).inverse() * B.transpose() * P * A;
    return std::make_pair(P, K);
  }

  void loadGovernorParams(AllParams& params, const YAML::Node& config)
  {
    params.governor_params.scale_factor_thrust = config["scale_factor_thrust"].as<double>();
    params.governor_params.scale_factor_obstacle = config["scale_factor_obstacle"].as<double>();
    params.governor_params.scale_factor_angular_rate = config["scale_factor_angular_rate"].as<double>();
    params.governor_params.interpolation_factor = config["interpolation_factor"].as<double>();
    params.governor_params.max_iter_PathFG = config["max_iter_PathFG"].as<int>();
    params.governor_params.lower_dsm_bound_PathFG = config["lower_dsm_bound_PathFG"].as<double>();
    params.governor_params.upper_dsm_bound_PathFG = config["upper_dsm_bound_PathFG"].as<double>();
  }

  void loadPathPlannerParams(AllParams& params, const YAML::Node& config)
  {
    params.path_planner_params.pot_field_step_size = config["pot_field_step_size"].as<double>();
    params.path_planner_params.pot_field_smoothing_radius = config["pot_field_smoothing_radius"].as<double>();
    params.path_planner_params.pot_field_influence_margin = config["pot_field_influence_margin"].as<double>();
    params.path_planner_params.pot_field_static_safety_margin = config["pot_field_static_safety_margin"].as<double>();
    params.path_planner_params.pot_field_circulation_gain = config["pot_field_circulation_gain"].as<double>();
    params.path_planner_params.pot_field_max_iter = config["pot_field_max_iter"].as<size_t>();

    params.path_planner_params.astar_resolution = config["astar_resolution"].as<double>();
    params.path_planner_params.astar_lambda_heu = config["astar_lambda_heu"].as<double>();
    params.path_planner_params.astar_max_search_time = config["astar_max_search_time"].as<double>();
    params.path_planner_params.astar_allocate_num = config["astar_allocate_num"].as<int>();
    params.path_planner_params.dyna_obs_clearance_radius = config["dyna_obs_clearance_radius"].as<double>();
    params.path_planner_params.astar_safety_margin = config["astar_safety_margin"].as<double>();
    params.path_planner_params.astar_clearance_weight = config["astar_clearance_weight"].as<double>();
    params.path_planner_params.astar_clearance_cap = config["astar_clearance_cap"].as<double>();
    params.path_planner_params.astar_clearance_decay_rate = config["astar_clearance_decay_rate"].as<double>();

    // RRT / RRT* parameters
    params.path_planner_params.rrt_range = config["rrt_range"].as<double>();
    params.path_planner_params.rrt_goal_bias = config["rrt_goal_bias"].as<double>();
    params.path_planner_params.rrt_goal_radius = config["rrt_goal_radius"].as<double>();
    params.path_planner_params.rrt_resolution = config["rrt_resolution"].as<double>();
    params.path_planner_params.rrt_safety_margin = config["rrt_safety_margin"].as<double>();
    params.path_planner_params.rrt_simplify_path = config["rrt_simplify_path"].as<bool>();
  }

  void loadSFCParams(AllParams& params, const YAML::Node& config)
  {
    // Algorithm selection
    int algorithm_int = config["sfc_algorithm"].as<int>();
    params.sfc_params.algorithm = static_cast<SFCParams::SFCAlgorithm>(algorithm_int);

    // Common parameters
    params.sfc_params.path_boundary_buffer = config["sfc_path_boundary_buffer"].as<double>();
    params.sfc_params.surface_point_margin = config["sfc_surface_point_margin"].as<double>();
    params.sfc_params.max_polyhedra_count = config["sfc_max_polyhedra_count"].as<int>();
    params.sfc_params.min_polyhedron_volume = config["sfc_min_polyhedron_volume"].as<double>();

    // SFCPolyH specific parameters
    params.sfc_params.progress_value = config["sfc_progress_value"].as<double>();
    params.sfc_params.range_value = config["sfc_range_value"].as<double>();
    params.sfc_params.enable_shortcut = config["sfc_enable_shortcut"].as<bool>();

    // SFCBox specific parameters
    params.sfc_params.box_resolution = config["sfc_box_resolution"].as<double>();
    params.sfc_params.box_cloud_margin = config["sfc_box_cloud_margin"].as<double>();
    params.sfc_params.box_cube_margin = config["sfc_box_cube_margin"].as<double>();
    params.sfc_params.box_max_inflate_iter = config["sfc_box_max_inflate_iter"].as<int>();
    params.sfc_params.box_step_length = config["sfc_box_step_length"].as<int>();
    params.sfc_params.box_max_vel = config["sfc_box_max_vel"].as<double>();
    params.sfc_params.box_max_acc = config["sfc_box_max_acc"].as<double>();
    params.sfc_params.use_local_map = config["sfc_use_local_map"].as<bool>();
  }

} // namespace utilities
