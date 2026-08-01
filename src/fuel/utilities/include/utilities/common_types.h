#pragma once
#include <Eigen/Dense>
#include <cstdint>
#include <numbers>
#include <vector>

namespace utilities
{
  enum class SolveStatus { FAILURE = 0,
                           SUCCESS = 1,
                           TIMEOUT = 2 };

  enum class PlanResult : uint8_t {
    Unknown = 0,       // default-initialized / never set — always a bug
    Success = 1,       // complete path from start to goal
    MapNotReady = 2,   // pre-flight: map not yet populated (zero extent)
    InvalidStart = 3,  // planner: start occupied/unknown/out of bounds
    InvalidGoal = 4,   // pre-flight: goal occupied/unknown/out of bounds
    Unreachable = 5,   // planner: no path exists to the goal
    Timeout = 6,       // planner: search budget exhausted (incl. partial paths)
    InternalError = 7, // planner: crash / abort / resource exhaustion
  };

  struct SysParams {
    double g;                     // gravitational acceleration
    double agent_mass;            // [kg]
    double agent_size;            // [m]
    double escape_margin;         // [m] escape trigger
    double escape_exit_clearance; // [m] when to exit escape mode: hysteresis, must exceed escape_margin
    double max_thrust;            // [N]
    int state_dim;
    int ctrl_input_dim;
    int state_ctrl_input_dim; // state_dim + ctrl_input_dim
    int equilib_dim;
    // the interval of the yaw angles at which the nonlinear system is linearized
    double equilib_yaw_interval;
    double sampling_time; // discretization sampling time in seconds
    // number of intervals used for the trapezoidal method in the
    // integration part for discretization of the system matrices
    int discretization_integration_num_intervals;
    // A_matrix and B_matrix is provided as an alternative to using A_matrices[0]
    Eigen::MatrixXd A_matrix; // the A in x_{i+1} = A * x_i + B * u_i
    Eigen::MatrixXd B_matrix; // the B in x_{i+1} = A * x_i + B * u_i
    // the different A's and B's and in these vectors correspond to the
    // different equilibrium yaw angles around which they were linearized
    std::vector<Eigen::MatrixXd> A_matrices;
    std::vector<Eigen::MatrixXd> B_matrices;
  };

  struct Constraints {
    Eigen::VectorXd ctrl_input_min; // [thrust, omega_x, omega_y, omega_z]
    Eigen::VectorXd ctrl_input_max;
    Eigen::VectorXd state_min; // [x, y, z, x_dot, y_dot, z_dot, roll, pitch, yaw]
    Eigen::VectorXd state_max;
    // (N + 1) * (state_dim + 1), including the obstacle (N), terminal set (1),
    // initial condition (state_dim), and state space model (N * state_dim) constraints
    int num_constraints;
  };

  struct MPCParams {
    int N;                             // prediction horizon
    int decision_var_dim;              // N * (ctrl_input_dim + state_dim) + state_dim;
    Eigen::VectorXd decision_var_init; // initial decision varaible for the first time step
    Eigen::MatrixXd Q_matrix;          // stage cost for the state
    Eigen::MatrixXd R_matrix;          // stage cost for the control input
    Eigen::MatrixXd Q_LQR;
    Eigen::MatrixXd R_LQR;
    // K_matrices are the LQR gain matrices (one for each equilibrium yaw we choose)
    // and K_matrix is just K_matrices[0];
    // P_matrices and P_matrix are similar, except they are terminal cost matrices
    std::vector<Eigen::MatrixXd> K_matrices;
    std::vector<Eigen::MatrixXd> P_matrices;
    Eigen::MatrixXd K_matrix;
    Eigen::MatrixXd P_matrix;
    // this enforces the constraint xi_{i+1} = A * xi_i + B * mu_i
    // using state_space_constr * X = [ x_0, 0, 0,...]
    Eigen::MatrixXd state_space_constr;
    Eigen::VectorXi state_space_constr_row_indices; // the row indices of the nonzero elements
    Eigen::VectorXi state_space_constr_col_indices; // the column indices of the nonzero elements
    Eigen::VectorXd state_space_constr_array;       // contains the nonzero elements of state_space_constr
    // the weight matrix for the quadratic term in the OCP cost function
    // (i.e., the H in 1/2 * X^T * H * X); has Q's and R's alternating on
    // its diagonal, ending with a P in the lower right corner
    Eigen::MatrixXd quadratic_weight;
    Eigen::VectorXd decision_var_lower_bound;
    Eigen::VectorXd decision_var_upper_bound;
    double repulsion_weight;    // weight for the obstacle repulsion cost
    double repulsion_threshold; // distance threshold below which the repulsion cost activates (m)
    double repulsion_alpha;     // exponential steepness for repulsion cost (larger = sharper near obstacles)
    // The MPC's hard obstacle constraint is clamp(clearance - gap, min, max), recomputed each cycle so it stays satisfiable at the current state.
    double MPC_safety_margin_max; // the bound to enforce when clearance allows (m)
    double MPC_safety_margin_gap; // slack below current clearance, so the bound is strictly satisfiable now (m)
    double MPC_safety_margin_min; // lowest the bound may be relaxed to; must stay > 0 (m)
    std::string solver_plugin;
    int sqp_max_iter;
    int qp_max_iter;
    bool sqp_verbose;
  };

  struct GovernorParams {
    double scale_factor_thrust;
    double scale_factor_obstacle;
    double scale_factor_angular_rate;
    double interpolation_factor;
    int max_iter_PathFG;
    double lower_dsm_bound_PathFG;
    double upper_dsm_bound_PathFG;
  };

  struct PathPlannerParams {
    double pot_field_step_size;
    double pot_field_smoothing_radius;
    double pot_field_influence_margin;
    double pot_field_static_safety_margin;
    double pot_field_circulation_gain;
    size_t pot_field_max_iter;
    double astar_resolution;
    double astar_lambda_heu;
    double astar_max_search_time;
    int astar_allocate_num;
    double dyna_obs_clearance_radius;
    double astar_clearance_weight;
    double astar_clearance_cap;
    double astar_clearance_decay_rate;
    // How far a planned path's last point may sit from the requested goal (m).
    double path_planner_goal_tolerance;
    // RRT / RRT* parameters
    double rrt_range;       // max extension step size (eta)
    double rrt_goal_bias;   // probability of sampling the goal [0,1]
    double rrt_resolution;  // collision-checking resolution (m)
    bool rrt_simplify_path; // run OMPL path simplification
  };

  struct TunningParams {
    double zero_threshold;                  // if |num| < zero_threshold, then num is considered to be 0
    double ctrl_freq;                       // control frequency
    double global_map_update_freq;          // global (full) map update frequency
    double local_map_update_freq;           // local map update frequency
    double global_plan_freq;                // global path planner frequency (Hz), independent of map update
    bool use_local_map;                     // if false, skip local planning and use global path directly
    double target_reached_tolerance;        // if within the tolerance, the target is considered reached
    bool latch_target_until_reached;        // true: hold a viewpoint until reached, then re-target to the latest; false: always follow the latest viewpoint
    double latch_release_timeout_s;         // release a latched target after this long with no progress toward it (s)
    double latch_progress_epsilon_m;        // min closing distance that counts as progress (m)
    double latch_progress_epsilon_rad;      // min heading closure that counts as progress (rad)
    double travelled_traj_plot_min_spacing; // min distance between recorded travelled-trajectory points (m)
    int travelled_traj_plot_max_points;     // cap on travelled-trajectory length (points)
    double travelled_traj_vis_freq;         // how often the whole trail is republished (Hz)
    std::string controller_choice;          // controller: "mpc" (controller_manager), "px4_position" (PX4 onboard position controller), or "cf_mellinger" (Crazyflie firmware Mellinger)
    double timeout_map_init;                // for initialization of map (s); the map update timeout is inverse of map_update_freq
    double timeout_global_planner_ms;       // max wall-clock budget for global planner per control loop (ms)
    double timeout_local_planner_ms;        // max wall-clock budget for local planner per control loop (ms)
    double timeout_sfc_ms;                  // max wall-clock budget for SFC generation per replan (ms)
    double timeout_governor_ms;             // max wall-clock budget for governor per control loop (ms)
    double timeout_controller_ms;           // max wall-clock budget for the MPC solve (ipopt max_wall_time) per control loop (ms)
    double timeout_controller_total_ms;
    int max_poll_failures;                  // max consecutive poll failures before reporting stale map
    bool use_FUEL;                          // whether to use FUEL high level command for PX4 (next_viewpoint)
    Eigen::VectorXd dynamic_obs_inflation;  // dynamic obstacle inflation radius [m]
    bool use_exploration_path;              // fly exploration's own route to the viewpoint; global_planner_choice is the fallback
    std::string global_planner_choice;      // global planner: "rrt", "rrt_star", "astar", or "potential_field"
    std::string local_planner_choice;       // local planner: "rrt", "rrt_star", "astar", or "potential_field"
    Eigen::Vector4d init_hover_pos_and_yaw; // [x, y, z, yaw_rad] — drone hovers here on init
  };

  // Safe Flight Corridor data structures
  struct SFCPolyhedron {
    Eigen::MatrixX4d hPoly;        // H-representation (half-planes)
    Eigen::Vector3d interiorPoint; // interior point

    SFCPolyhedron() = default;
    SFCPolyhedron(const Eigen::MatrixX4d& h, const Eigen::Vector3d& interior)
    : hPoly(h), interiorPoint(interior) {}
  };

  struct SFCParams {
    // Algorithm selection
    enum class SFCAlgorithm {
      POLYH = 0, // Original polyhedron-based algorithm (SFCPolyH)
      BOX = 1    // SFCBox box-based algorithm (SFCBox)
    };
    SFCAlgorithm algorithm; // Which SFC algorithm to use

    // Common parameters
    double path_boundary_buffer;  // Buffer around path for surface point extraction [m]
    double surface_point_margin;  // Margin for surface point sampling [m]
    int max_polyhedra_count;      // Maximum number of polyhedra to generate
    double min_polyhedron_volume; // Minimum volume threshold for valid polyhedra [m^3]

    // SFCPolyH specific parameters (original algorithm)
    double progress_value; // Progress parameter for convex cover algorithm
    double range_value;    // Range parameter for convex cover algorithm
    bool enable_shortcut;  // Whether to apply shortcut optimization

    // SFCBox specific parameters (SFCBox algorithm)
    double box_resolution;           // Grid resolution for box inflation [m]
    double box_cloud_margin;         // Obstacle inflation margin [m]
    double box_cube_margin;          // Cube safety margin [m]
    int box_max_inflate_iter;        // Maximum inflation outer rounds (safety cap)
    int box_step_length;             // Inflation step length
    int box_inflation_ordering_mode; // 0=single YXZ, 1=three cyclic, 2=all six
    double box_max_vel;              // Maximum velocity for time allocation [m/s]
    double box_max_acc;              // Maximum acceleration for time allocation [m/s^2]
    bool use_local_map;              // When true, SFC is initialized with local voxel map; otherwise global map
  };

  struct GeoCtrlParams {
    Eigen::Vector3d kx{4.0, 4.0, 5.0}; // position gains [N/m]
    Eigen::Vector3d kv{3.0, 3.0, 4.0}; // velocity gains [N·s/m]
    Eigen::Vector3d kR{2.0, 2.0, 1.0}; // attitude gains [rad/s per rad error]
  };

  // MapVisual parameters.
  struct MapVisParams {
    double fx{387.229248046875};
    double fy{387.229248046875};
    double cx{321.04638671875};
    double cy{243.44969177246094};
    double depth_filter_maxdist{5.0};
    double depth_filter_mindist{0.2};
    int depth_filter_margin{2};
    double k_depth_scaling_factor{1000.0};
    int skip_pixel{2};
    double esdf_slice_height{0.3};
    double visualization_truncate_height{10.09};
    double visualization_truncate_low{-2.0};
    bool show_occ_time{false};
    bool show_esdf_time{false};
    bool show_all_map{true};
    std::string frame_id{"world"};
  };

  struct AllParams {
    SysParams sys_params;
    Constraints constraints;
    MPCParams MPC_params;
    GovernorParams governor_params;
    PathPlannerParams path_planner_params;
    SFCParams sfc_params;
    TunningParams tunning_params;
    GeoCtrlParams geo_ctrl_params;
    MapVisParams map_vis_params;
  };

} // namespace utilities