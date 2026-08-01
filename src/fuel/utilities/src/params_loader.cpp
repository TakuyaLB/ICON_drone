#include "utilities/params_loader.h"

namespace utilities
{
  // Helper: read a double[] parameter and return as Eigen::VectorXd
  static Eigen::VectorXd getVectorParam(rclcpp::Node* node, const std::string& name)
  {
    auto v = node->get_parameter(name).as_double_array();
    return Eigen::Map<const Eigen::VectorXd>(v.data(), static_cast<Eigen::Index>(v.size()));
  }

  AllParams loadParamsFromROS2(rclcpp::Node* node)
  {
    AllParams params;
    loadTunningParams(params, node);
    loadSysParams(params, node);
    loadConstraints(params, node);
    loadMPCParams(params, node);
    loadGovernorParams(params, node);
    loadPathPlannerParams(params, node);
    loadSFCParams(params, node);
    loadGeoCtrlParams(params, node);
    loadMapVisParams(params, node);
    return params;
  }

  void loadTunningParams(AllParams& params, rclcpp::Node* node)
  {
    params.tunning_params.zero_threshold = node->get_parameter("zero_threshold").as_double();
    params.tunning_params.ctrl_freq = node->get_parameter("ctrl_freq").as_double();
    params.tunning_params.global_map_update_freq = node->get_parameter("global_map_update_freq").as_double();
    params.tunning_params.local_map_update_freq = node->get_parameter("local_map_update_freq").as_double();
    params.tunning_params.global_plan_freq = node->get_parameter("global_plan_freq").as_double();
    params.tunning_params.use_local_map = node->get_parameter("use_local_map").as_bool();
    params.tunning_params.target_reached_tolerance = node->get_parameter("target_reached_tolerance").as_double();
    params.tunning_params.latch_target_until_reached = node->get_parameter("latch_target_until_reached").as_bool();
    params.tunning_params.latch_release_timeout_s = node->get_parameter("latch_release_timeout_s").as_double();
    params.tunning_params.latch_progress_epsilon_m = node->get_parameter("latch_progress_epsilon_m").as_double();
    params.tunning_params.latch_progress_epsilon_rad = node->get_parameter("latch_progress_epsilon_rad").as_double();
    params.tunning_params.travelled_traj_plot_min_spacing = node->get_parameter("travelled_traj_plot_min_spacing").as_double();
    params.tunning_params.travelled_traj_plot_max_points = static_cast<int>(node->get_parameter("travelled_traj_plot_max_points").as_int());
    params.tunning_params.travelled_traj_vis_freq = node->get_parameter("travelled_traj_vis_freq").as_double();
    params.tunning_params.controller_choice = node->get_parameter("controller_choice").as_string();
    params.tunning_params.timeout_map_init = node->get_parameter("timeout_map_init").as_double();
    params.tunning_params.timeout_global_planner_ms = node->get_parameter("timeout_global_planner_ms").as_double();
    params.tunning_params.timeout_local_planner_ms = node->get_parameter("timeout_local_planner_ms").as_double();
    params.tunning_params.timeout_sfc_ms = node->get_parameter("timeout_sfc_ms").as_double();
    params.tunning_params.timeout_governor_ms = node->get_parameter("timeout_governor_ms").as_double();
    params.tunning_params.timeout_controller_ms = node->get_parameter("timeout_controller_ms").as_double();
    params.tunning_params.timeout_controller_total_ms = node->get_parameter("timeout_controller_total_ms").as_double();
    params.tunning_params.max_poll_failures = static_cast<int>(node->get_parameter("max_poll_failures").as_int());
    params.tunning_params.dynamic_obs_inflation = getVectorParam(node, "dynamic_obs_inflation");
    params.tunning_params.use_exploration_path = node->get_parameter("use_exploration_path").as_bool();
    params.tunning_params.global_planner_choice = node->get_parameter("global_planner_choice").as_string();
    params.tunning_params.local_planner_choice = node->get_parameter("local_planner_choice").as_string();
    params.tunning_params.init_hover_pos_and_yaw = getVectorParam(node, "init_hover_pos_and_yaw").head<4>();
  }

  void loadSysParams(AllParams& params, rclcpp::Node* node)
  {
    params.sys_params.g = node->get_parameter("g").as_double();
    // agent_mass = bare frame + each mounted deck when a build-up is provided (e.g. Crazyflie: bare_mass + flow_deck + multiranger_deck); otherwise use agent_mass directly (e.g. x500).
    if (node->has_parameter("bare_mass")) {
      double mass = node->get_parameter("bare_mass").as_double();
      if (node->get_parameter("flow_deck").as_bool())
        mass += node->get_parameter("flow_deck_mass").as_double();
      if (node->get_parameter("multiranger_deck").as_bool())
        mass += node->get_parameter("multiranger_deck_mass").as_double();
      params.sys_params.agent_mass = mass;
    } else {
      params.sys_params.agent_mass = node->get_parameter("agent_mass").as_double();
    }
    params.sys_params.agent_size = node->get_parameter("agent_size").as_double();
    params.sys_params.escape_margin = node->get_parameter("escape_margin").as_double();
    params.sys_params.escape_exit_clearance = node->get_parameter("escape_exit_clearance").as_double();
    params.sys_params.max_thrust = node->get_parameter("max_thrust").as_double();
    params.sys_params.state_dim = static_cast<int>(node->get_parameter("state_dim").as_int());
    params.sys_params.ctrl_input_dim = static_cast<int>(node->get_parameter("ctrl_input_dim").as_int());
    params.sys_params.state_ctrl_input_dim = params.sys_params.state_dim + params.sys_params.ctrl_input_dim;
    params.sys_params.equilib_dim = static_cast<int>(node->get_parameter("equilib_dim").as_int());

    const int equilib_yaw_intervals = static_cast<int>(node->get_parameter("equilib_yaw_intervals").as_int());
    params.sys_params.equilib_yaw_interval = 2 * M_PI / equilib_yaw_intervals;
    const double sampling_time = params.sys_params.sampling_time =
      1.0 / node->get_parameter("ctrl_freq").as_double();
    const int num_intervals = params.sys_params.discretization_integration_num_intervals =
      static_cast<int>(node->get_parameter("discretization_integration_num_intervals").as_int());

    // --- SYSTEM MATRICES ---

    // Continuous-time A and B (structure is drone-independent)
    Eigen::MatrixXd A_continuous(9, 9);
    A_continuous.setZero();
    A_continuous.block(0, 3, 3, 3).setIdentity();
    Eigen::MatrixXd B_continuous(9, 4);
    B_continuous.setZero();
    B_continuous.block(6, 1, 3, 3).setIdentity();
    B_continuous(5, 0) = 1.0 / params.sys_params.agent_mass;

    // Discretise for each equilibrium yaw angle (zero-order hold)
    for (double yaw = 0.0; yaw < 2 * M_PI; yaw += params.sys_params.equilib_yaw_interval) {
      Eigen::Matrix3d G;
      // clang-format off
    G << std::sin(yaw),  std::cos(yaw), 0.0,
        -std::cos(yaw),  std::sin(yaw), 0.0,
         0.0,            0.0,           0.0;
      // clang-format on
      G *= params.sys_params.g;
      A_continuous.block(3, 6, 3, 3) = G;

      // --- DISCRETIZATION ---
      // zero-order hold is used (taken from the MECH 468/509 lecture notes)

      // A_discrete = exp(AT)
      params.sys_params.A_matrices.push_back((A_continuous * sampling_time).exp());

      // B_discrete = (integral_0^T exp(At) dt) * B, integrated via trapezoidal rule
      Eigen::MatrixXd integral = Eigen::MatrixXd::Identity(9, 9); // setting it to the identity matrix takes care of left endpoint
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

  void loadConstraints(AllParams& params, rclcpp::Node* node)
  {
    params.MPC_params.N = static_cast<int>(node->get_parameter("N").as_int());
    params.constraints.ctrl_input_min = getVectorParam(node, "ctrl_input_min");
    params.constraints.ctrl_input_max = getVectorParam(node, "ctrl_input_max");
    params.constraints.state_max = getVectorParam(node, "state_max");

    // x/y/z spatial limits follow the map extents — derived here so the YAML has one source of truth.
    double map_size_x, map_size_y, box_max_z;
    node->get_parameter_or("sdf_map/map_size_x", map_size_x, params.constraints.state_max(0) * 2.0);
    node->get_parameter_or("sdf_map/map_size_y", map_size_y, params.constraints.state_max(1) * 2.0);
    node->get_parameter_or("sdf_map/box_max_z", box_max_z, params.constraints.state_max(2));
    params.constraints.state_max(0) = map_size_x / 2.0;
    params.constraints.state_max(1) = map_size_y / 2.0;
    params.constraints.state_max(2) = box_max_z;

    params.constraints.state_min = -params.constraints.state_max;
    params.constraints.num_constraints = (params.MPC_params.N + 1) * (params.sys_params.state_dim + 1);
  }

  void loadMPCParams(AllParams& params, rclcpp::Node* node)
  {
    params.MPC_params.Q_matrix = getVectorParam(node, "Q_MPC_diagonal").asDiagonal();
    params.MPC_params.R_matrix = getVectorParam(node, "R_MPC_diagonal").asDiagonal();
    params.MPC_params.Q_LQR = getVectorParam(node, "Q_LQR_diagonal").asDiagonal();
    params.MPC_params.R_LQR = getVectorParam(node, "R_LQR_diagonal").asDiagonal();
    params.MPC_params.repulsion_weight = node->get_parameter("repulsion_weight").as_double();
    params.MPC_params.repulsion_threshold = node->get_parameter("repulsion_threshold").as_double();
    params.MPC_params.repulsion_alpha = node->get_parameter("repulsion_alpha").as_double();
    params.MPC_params.MPC_safety_margin_max = node->get_parameter("MPC_safety_margin_max").as_double();
    params.MPC_params.MPC_safety_margin_gap = node->get_parameter("MPC_safety_margin_gap").as_double();
    params.MPC_params.MPC_safety_margin_min = node->get_parameter("MPC_safety_margin_min").as_double();
    params.MPC_params.solver_plugin = node->get_parameter("mpc_solver").as_string();
    params.MPC_params.sqp_max_iter = static_cast<int>(node->get_parameter("sqp_max_iter").as_int());
    params.MPC_params.qp_max_iter = static_cast<int>(node->get_parameter("qp_max_iter").as_int());
    params.MPC_params.sqp_verbose = node->get_parameter("sqp_verbose").as_bool();
    computeMPCParams(params);
  }

  void computeMPCParams(AllParams& params)
  {
    const int state_dim = params.sys_params.state_dim;

    params.MPC_params.decision_var_dim = params.MPC_params.N * params.sys_params.state_ctrl_input_dim + state_dim;
    params.MPC_params.decision_var_init = Eigen::VectorXd::Zero(params.MPC_params.decision_var_dim);

    // compute a P and a K for every equilibrium yaw angle
    params.MPC_params.P_matrices.resize(params.sys_params.A_matrices.size());
    params.MPC_params.K_matrices.resize(params.sys_params.A_matrices.size());
    for (Eigen::Index i = 0; i < static_cast<Eigen::Index>(params.sys_params.A_matrices.size()); i++) {
      std::tie(params.MPC_params.P_matrices[i], params.MPC_params.K_matrices[i]) =
        solveLQR(params.sys_params.A_matrices[i],
                 params.sys_params.B_matrices[i],
                 params.MPC_params.Q_LQR,
                 params.MPC_params.R_LQR,
                 state_dim);
    }
    params.MPC_params.P_matrix = params.MPC_params.P_matrices[0];
    params.MPC_params.K_matrix = params.MPC_params.K_matrices[0];

    // decision variable upper bound
    Eigen::VectorXd state_ctrl_max(params.sys_params.state_ctrl_input_dim);
    state_ctrl_max << params.constraints.state_max, params.constraints.ctrl_input_max;
    params.MPC_params.decision_var_upper_bound.resize(params.MPC_params.decision_var_dim);
    params.MPC_params.decision_var_upper_bound
      << state_ctrl_max.colwise().replicate(params.MPC_params.N),
      params.constraints.state_max;

    // decision variable lower bound
    Eigen::VectorXd state_ctrl_min(params.sys_params.state_ctrl_input_dim);
    state_ctrl_min << params.constraints.state_min, params.constraints.ctrl_input_min;
    params.MPC_params.decision_var_lower_bound.resize(params.MPC_params.decision_var_dim);
    params.MPC_params.decision_var_lower_bound
      << state_ctrl_min.colwise().replicate(params.MPC_params.N),
      params.constraints.state_min;

    // state-space constraint matrix
    params.MPC_params.state_space_constr = Eigen::MatrixXd::Zero(
      state_dim * (params.MPC_params.N + 1), params.MPC_params.decision_var_dim);
    params.MPC_params.state_space_constr.topLeftCorner(state_dim, state_dim).setIdentity(); // the first timestep is special since it is the initial condition
    int row = state_dim, col = 0;
    for (int i = 1; i < params.MPC_params.N; i++) {
      params.MPC_params.state_space_constr.block(
        row, col, state_dim, params.sys_params.state_ctrl_input_dim + state_dim)
        << params.sys_params.A_matrix,
        params.sys_params.B_matrix,
        Eigen::MatrixXd::Identity(state_dim, state_dim); // set a part of the matrix to [A, B, -I]
      row += state_dim;
      col += params.sys_params.state_ctrl_input_dim;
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
    const Eigen::MatrixXd I = Eigen::MatrixXd::Identity(state_dim, state_dim);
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

  void loadGovernorParams(AllParams& params, rclcpp::Node* node)
  {
    params.governor_params.scale_factor_thrust = node->get_parameter("scale_factor_thrust").as_double();
    params.governor_params.scale_factor_obstacle = node->get_parameter("scale_factor_obstacle").as_double();
    params.governor_params.scale_factor_angular_rate = node->get_parameter("scale_factor_angular_rate").as_double();
    params.governor_params.interpolation_factor = node->get_parameter("interpolation_factor").as_double();
    params.governor_params.max_iter_PathFG = static_cast<int>(node->get_parameter("max_iter_PathFG").as_int());
    params.governor_params.lower_dsm_bound_PathFG = node->get_parameter("lower_dsm_bound_PathFG").as_double();
    params.governor_params.upper_dsm_bound_PathFG = node->get_parameter("upper_dsm_bound_PathFG").as_double();
  }

  void loadPathPlannerParams(AllParams& params, rclcpp::Node* node)
  {
    params.path_planner_params.pot_field_step_size = node->get_parameter("pot_field_step_size").as_double();
    params.path_planner_params.pot_field_smoothing_radius = node->get_parameter("pot_field_smoothing_radius").as_double();
    params.path_planner_params.pot_field_influence_margin = node->get_parameter("pot_field_influence_margin").as_double();
    params.path_planner_params.pot_field_static_safety_margin = node->get_parameter("pot_field_static_safety_margin").as_double();
    params.path_planner_params.pot_field_circulation_gain = node->get_parameter("pot_field_circulation_gain").as_double();
    params.path_planner_params.pot_field_max_iter = static_cast<size_t>(node->get_parameter("pot_field_max_iter").as_int());

    params.path_planner_params.astar_resolution = node->get_parameter("astar_resolution").as_double();
    params.path_planner_params.astar_lambda_heu = node->get_parameter("astar_lambda_heu").as_double();
    params.path_planner_params.astar_max_search_time = node->get_parameter("astar_max_search_time").as_double();
    params.path_planner_params.astar_allocate_num = static_cast<int>(node->get_parameter("astar_allocate_num").as_int());
    params.path_planner_params.dyna_obs_clearance_radius = node->get_parameter("dyna_obs_clearance_radius").as_double();
    params.path_planner_params.astar_clearance_weight = node->get_parameter("astar_clearance_weight").as_double();
    params.path_planner_params.astar_clearance_cap = node->get_parameter("astar_clearance_cap").as_double();
    params.path_planner_params.astar_clearance_decay_rate = node->get_parameter("astar_clearance_decay_rate").as_double();

    params.path_planner_params.path_planner_goal_tolerance = node->get_parameter("path_planner_goal_tolerance").as_double();

    params.path_planner_params.rrt_range = node->get_parameter("rrt_range").as_double();
    params.path_planner_params.rrt_goal_bias = node->get_parameter("rrt_goal_bias").as_double();
    params.path_planner_params.rrt_resolution = node->get_parameter("rrt_resolution").as_double();
    params.path_planner_params.rrt_simplify_path = node->get_parameter("rrt_simplify_path").as_bool();
  }

  void loadSFCParams(AllParams& params, rclcpp::Node* node)
  {
    // Algorithm selection
    params.sfc_params.algorithm = static_cast<SFCParams::SFCAlgorithm>(
      node->get_parameter("sfc_algorithm").as_int());

    // Common parameters
    params.sfc_params.path_boundary_buffer = node->get_parameter("sfc_path_boundary_buffer").as_double();
    params.sfc_params.surface_point_margin = node->get_parameter("sfc_surface_point_margin").as_double();
    params.sfc_params.max_polyhedra_count = static_cast<int>(node->get_parameter("sfc_max_polyhedra_count").as_int());
    params.sfc_params.min_polyhedron_volume = node->get_parameter("sfc_min_polyhedron_volume").as_double();
    params.sfc_params.progress_value = node->get_parameter("sfc_progress_value").as_double();
    params.sfc_params.range_value = node->get_parameter("sfc_range_value").as_double();
    params.sfc_params.enable_shortcut = node->get_parameter("sfc_enable_shortcut").as_bool();
    params.sfc_params.box_resolution = node->get_parameter("sfc_box_resolution").as_double();
    params.sfc_params.box_cloud_margin = node->get_parameter("sfc_box_cloud_margin").as_double();
    params.sfc_params.box_cube_margin = node->get_parameter("sfc_box_cube_margin").as_double();
    params.sfc_params.box_max_inflate_iter = static_cast<int>(node->get_parameter("sfc_box_max_inflate_iter").as_int());
    params.sfc_params.box_step_length = static_cast<int>(node->get_parameter("sfc_box_step_length").as_int());
    params.sfc_params.box_inflation_ordering_mode = static_cast<int>(node->get_parameter("sfc_box_inflation_ordering").as_int());
    params.sfc_params.box_max_vel = node->get_parameter("sfc_box_max_vel").as_double();
    params.sfc_params.box_max_acc = node->get_parameter("sfc_box_max_acc").as_double();
    params.sfc_params.use_local_map = node->get_parameter("sfc_use_local_map").as_bool();
  }

  void loadGeoCtrlParams(AllParams& params, rclcpp::Node* node)
  {
    // has_parameter() is safe for undeclared params — falls back to struct defaults
    // when the YAML key is absent, so old config files keep working.
    auto load_vec3 = [&](const std::string& name, const Eigen::Vector3d& def) -> Eigen::Vector3d {
      if (!node->has_parameter(name)) return def;
      auto v = node->get_parameter(name).as_double_array();
      if (static_cast<int>(v.size()) == 3)
        return Eigen::Map<const Eigen::Vector3d>(v.data(), 3);
      return def;
    };
    params.geo_ctrl_params.kx = load_vec3("geo_hover_kx", params.geo_ctrl_params.kx);
    params.geo_ctrl_params.kv = load_vec3("geo_hover_kv", params.geo_ctrl_params.kv);
    params.geo_ctrl_params.kR = load_vec3("geo_hover_kR", params.geo_ctrl_params.kR);
  }

  void loadMapVisParams(AllParams& params, rclcpp::Node* node)
  {
    // get_parameter_or falls back to the struct defaults when the YAML key is absent,
    // so configs that omit a key (or future drone types) keep working.
    auto& p = params.map_vis_params;
    p.fx = node->get_parameter_or("map_ros/fx", p.fx);
    p.fy = node->get_parameter_or("map_ros/fy", p.fy);
    p.cx = node->get_parameter_or("map_ros/cx", p.cx);
    p.cy = node->get_parameter_or("map_ros/cy", p.cy);
    p.depth_filter_maxdist = node->get_parameter_or("map_ros/depth_filter_maxdist", p.depth_filter_maxdist);
    p.depth_filter_mindist = node->get_parameter_or("map_ros/depth_filter_mindist", p.depth_filter_mindist);
    p.depth_filter_margin = node->get_parameter_or("map_ros/depth_filter_margin", p.depth_filter_margin);
    p.k_depth_scaling_factor = node->get_parameter_or("map_ros/k_depth_scaling_factor", p.k_depth_scaling_factor);
    p.skip_pixel = node->get_parameter_or("map_ros/skip_pixel", p.skip_pixel);
    p.esdf_slice_height = node->get_parameter_or("map_ros/esdf_slice_height", p.esdf_slice_height);
    p.visualization_truncate_height = node->get_parameter_or("map_ros/visualization_truncate_height", p.visualization_truncate_height);
    p.visualization_truncate_low = node->get_parameter_or("map_ros/visualization_truncate_low", p.visualization_truncate_low);
    p.show_occ_time = node->get_parameter_or("map_ros/show_occ_time", p.show_occ_time);
    p.show_esdf_time = node->get_parameter_or("map_ros/show_esdf_time", p.show_esdf_time);
    p.show_all_map = node->get_parameter_or("map_ros/show_all_map", p.show_all_map);
    p.frame_id = node->get_parameter_or("map_ros/frame_id", p.frame_id);
  }

} // namespace utilities
