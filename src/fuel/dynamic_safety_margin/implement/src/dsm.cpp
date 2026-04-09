#include "dsm.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <utility>

DSM::DSM(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger)
: agent_size_(params.sys_params.agent_size),
  ctrl_input_max_(params.constraints.ctrl_input_max),
  ctrl_input_min_(params.constraints.ctrl_input_min),
  state_min_(params.constraints.state_min),
  state_max_(params.constraints.state_max),
  scale_factor_thrust_(params.governor_params.scale_factor_thrust),
  scale_factor_obstacle_(params.governor_params.scale_factor_obstacle),
  scale_factor_angular_rate_(params.governor_params.scale_factor_angular_rate),
  K_matrix_(params.MPC_params.K_matrix),
  P_matrix_(params.MPC_params.P_matrix),
  dynamic_obstacle_size_(params.tunning_params.dynamic_obs_inflation[0]),
  voxel_map_ptr_(voxel_map_ptr),
  logger_(logger)
{
}

/**
 * @brief calculate terminal dynamic safety margin
 *
 * @param current_state position, position_dot, roll, pitch, yaw
 * @param ref_state the target reference for position, position_dot, roll, pitch, yaw
 * @return double
 */
double DSM::getDSM(const Eigen::VectorXd& current_state,
                   const Eigen::VectorXd& ref_state, const std::vector<Eigen::Vector3d>& dynamic_obstacles)
{
  // RCLCPP_INFO(logger_, "Calculating DSM...");

  current_state_ = current_state;
  ref_state_ = ref_state;

  // RCLCPP_INFO(logger_, "Current state: %.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f ", current_state(0), current_state(1), current_state(2), current_state(3), current_state(4), current_state(5), current_state(6), current_state(7), current_state(8));
  // RCLCPP_INFO(logger_, "Reference state: %.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f ", ref_state(0), ref_state(1), ref_state(2), ref_state(3), ref_state(4), ref_state(5), ref_state(6), ref_state(7), ref_state(8));

  lyapunov_val_ = getLyapunovValue(current_state, ref_state);

  // RCLCPP_INFO(logger_, "Lyapunov value: %.3f", lyapunov_val_);

  double DSM_thrust = scale_factor_thrust_ * (thrustThreshold() - lyapunov_val_);

  auto DSM_obstacle = scale_factor_obstacle_ * (obstacleThreshold(dynamic_obstacles) - lyapunov_val_);

  double DSM_map_boundary = scale_factor_obstacle_ * (mapBoundaryThreshold() - lyapunov_val_);

  double DSM_angular_rate = scale_factor_angular_rate_ * (angularRateThreshold() - lyapunov_val_);

  auto dsm_min = std::min({DSM_thrust, DSM_obstacle, DSM_map_boundary, DSM_angular_rate});
  return dsm_min;
}

/**
 * @brief calculate terminal Lyapunov threshold
 *
 * @param current_state position, position_dot, roll, pitch, yaw
 * @param ref_state the reference (target)
 * @return double
 */
double DSM::getLyapunovThreshold(const Eigen::VectorXd& current_state,
                                 const Eigen::VectorXd& ref_state)
{
  current_state_ = current_state;
  ref_state_ = ref_state;
  double DSM_thrust = scale_factor_thrust_ * thrustThreshold();
  std::vector<Eigen::Vector3d> dynamic_obstacles(0);
  double DSM_obstacle = scale_factor_obstacle_ * obstacleThreshold(dynamic_obstacles);
  double DSM_map_boundary = scale_factor_obstacle_ * mapBoundaryThreshold();
  double DSM_angular_rate = scale_factor_angular_rate_ * angularRateThreshold();
  double min_threshold = std::min({DSM_thrust, DSM_obstacle, DSM_map_boundary, DSM_angular_rate});
  return min_threshold;
}

/**
 * @brief Calculates the Lyapunov value of the current state with respect to the reference
 * @return Lyapunov value
 */
double DSM::getLyapunovValue(const Eigen::VectorXd& current_state,
                             const Eigen::VectorXd& ref_state) const
{
  Eigen::VectorXd diff = current_state - ref_state;
  double lyapunov_val = diff.transpose() * P_matrix_ * diff;
  return lyapunov_val;
}

/**
 * @brief   Gets the dynamic safety margin of the thrust constraint, $\Delta^s_i$.
 * Compute threshold value separately for thrust_min and thrust_max:
 * gamma_T_max = (thrust_max - m * g)^2 / (K(1,1:9) * inv(P) * K(1, 1:9)');
 * gamma_T_min = (thrust_min - m * g)^2 / (K(1,1:9) * inv(P) * K(1, 1:9)');
 *
 * @return double the lyapunov threshold for thrust
 */
double DSM::thrustThreshold() const
{
  Eigen::VectorXd c_Tmin = K_matrix_.row(0).transpose();
  double d_Tmin = -ctrl_input_min_(0) + K_matrix_.row(0) * ref_state_;
  double lyap_thresh_min = lyapunovThreshold(d_Tmin, c_Tmin);

  Eigen::VectorXd c_Tmax = -K_matrix_.row(0).transpose();
  double d_Tmax = ctrl_input_max_(0) - K_matrix_.row(0) * ref_state_;
  double lyap_thresh_max = lyapunovThreshold(d_Tmax, c_Tmax);

  double thrust_lyapunov_threshold = std::min(lyap_thresh_min, lyap_thresh_max);
  return thrust_lyapunov_threshold;
}

// /**
//  * @brief   Gets the dynamic safety margin of the obstacle constraint, $\Delta^o_i$. Also output the Lyapunov threshold value
//  *
//  * @return double the lyapunov threshold for obstacle constraints
//  */
// double DSM::obstacleThreshold() const
// {
//   Eigen::Vector3d pos = ref_state_.head<3>();
//   double dist_to_obs = voxel_map_ptr_->getDistance(pos);
//   return dist_to_obs - agent_size_;
// }

/**
 * @brief   Gets the dynamic safety margin of the obstacle constraint, $\Delta^o_i$. Also output the Lyapunov threshold value
 *
 * @return double the lyapunov threshold for obstacle constraints
 */
double DSM::obstacleThreshold(const std::vector<Eigen::Vector3d>& dynamic_obstacles) const
{
  double obs_lyap_threshold = 1000.0;
  double dynamic_obs_lyap_threshold = 1000.0;
  double static_obs_lyap_threshold = 1000.0;

  // Dynamic obstacle Lyapunov threshold
  if (!dynamic_obstacles.empty()) {

    // Initialize thresholds vector with size equal to number of obstacles
    std::vector<double> thresholds(dynamic_obstacles.size());

    // Loop over all obstacles
    for (size_t i = 0; i < dynamic_obstacles.size(); ++i) {
      Eigen::Vector3d dynamic_obs(dynamic_obstacles[i][0], dynamic_obstacles[i][1], dynamic_obstacles[i][2]);
      Eigen::Vector3d diff = ref_state_.head(3) - dynamic_obs;
      Eigen::VectorXd c(9);
      c.head(3) = -diff;
      c.tail(6).setZero();
      c.normalize();

      double d = c.head(3).dot(dynamic_obs) - dynamic_obstacle_size_ - agent_size_;
      double gamma = lyapunovThreshold(d, c);

      thresholds[i] = gamma;

      dynamic_obs_lyap_threshold = *std::min_element(thresholds.begin(), thresholds.end());
    }
  }

  // // Static obstacle Lyapunov threshold
  // Eigen::Vector3d pos = ref_state_.head<3>();
  // double dist_static_obs = voxel_map_ptr_->getDistance(pos) - agent_size_;
  // Eigen::SelfAdjointEigenSolver<Eigen::MatrixXd> solver(P_matrix_);
  // if (solver.info() != Eigen::Success) {
  //   std::cout << "Eigen decomposition failed\n";
  //   return -1;
  // }
  // double lambda_min = solver.eigenvalues()(0); // smallest eigenvalue
  // static_obs_lyap_threshold = dist_static_obs * dist_static_obs * lambda_min;
  // if (static_obs_lyap_threshold < 0.01) {
  //   RCLCPP_INFO(logger_, "smallest eigenvalue of P: %.3f, dist_static_obs: %.3f, static_obs_lyap_threshold: %.3f", lambda_min, dist_static_obs, static_obs_lyap_threshold);
  // }

  obs_lyap_threshold = std::min(dynamic_obs_lyap_threshold, static_obs_lyap_threshold);
  return obs_lyap_threshold;
}

/**
 * @brief   Gets the dynamic safety margin of the angular rate constraint.
 *
 * @return double the lyapunov threshold for angular rates
 */
double DSM::angularRateThreshold() const
{
  std::vector<double> omega_max_thresholds(3);
  std::vector<double> omega_min_thresholds(3);

  // loop over omega_x, omega_y and omega_z
  for (int i = 0; i < 3; ++i) {
    Eigen::VectorXd c_max = -K_matrix_.row(i + 1).transpose();
    double d_max = ctrl_input_max_(i + 1) - K_matrix_.row(i + 1) * ref_state_;
    omega_max_thresholds[i] = lyapunovThreshold(d_max, c_max);

    Eigen::VectorXd c_min = K_matrix_.row(i + 1).transpose();
    double d_min = -ctrl_input_min_(i + 1) + K_matrix_.row(i + 1) * ref_state_;
    omega_min_thresholds[i] = lyapunovThreshold(d_min, c_min);
  }

  double omega_max_thresh = *std::min_element(omega_max_thresholds.begin(), omega_max_thresholds.end());
  double omega_min_thresh = *std::min_element(omega_min_thresholds.begin(), omega_min_thresholds.end());

  double angular_rate_lyapunov_threshold = std::min(omega_max_thresh, omega_min_thresh);

  return angular_rate_lyapunov_threshold;
}

/**
 * @brief   Gets the dynamic safety margin of the map boundary constraint.
 *
 * @return double the lyapunov threshold for map boundary constraint
 */
double DSM::mapBoundaryThreshold()
{
  Eigen::Vector3d lower_corner(state_min_(0), state_min_(1), state_min_(2)); // the map boundary box lower corner
  Eigen::Vector3d upper_corner(state_max_(0), state_max_(1), state_max_(2)); // the map boundary box upper corner

  std::vector<std::pair<Eigen::VectorXd, double>> planes = buildBoxPolyhedral(lower_corner, upper_corner);

  std::vector<double> map_boundary_thresholds(6);
  for (size_t i = 0; i < planes.size(); ++i) {
    const auto& [c, d] = planes[i];
    map_boundary_thresholds[i] = lyapunovThreshold(d, c);
  }

  double map_boundary_lyapunov_threshold = *std::min_element(map_boundary_thresholds.begin(), map_boundary_thresholds.end());

  return map_boundary_lyapunov_threshold;
}

// Build six polyhedral constraints (cᵀ X ≤ d) for the map boundary box
std::vector<std::pair<Eigen::VectorXd, double>> DSM::buildBoxPolyhedral(const Eigen::Vector3d& lower_corner,
                                                                        const Eigen::Vector3d& upper_corner)
{
  std::vector<std::pair<Eigen::VectorXd, double>> planes;
  planes.reserve(6);

  auto makePlane = [&](const Eigen::Vector3d& normal_vec, double offset) {
    Eigen::VectorXd c = Eigen::VectorXd::Zero(9); // same dimension as states
    c.head<3>() = normal_vec;                     // apply normal to (x, y, z)
    planes.emplace_back(c, offset);
  };

  // Six faces of the map boundary box:
  // +X face:  x ≤ x_max
  makePlane(Eigen::Vector3d(1, 0, 0), upper_corner.x());
  // -X face:  -x ≤ -x_min   → x ≥ x_min
  makePlane(Eigen::Vector3d(-1, 0, 0), -lower_corner.x());

  // +Y face:  y ≤ y_max
  makePlane(Eigen::Vector3d(0, 1, 0), upper_corner.y());
  // -Y face:  -y ≤ -y_min
  makePlane(Eigen::Vector3d(0, -1, 0), -lower_corner.y());

  // +Z face:  z ≤ z_max
  makePlane(Eigen::Vector3d(0, 0, 1), upper_corner.z());
  // -Z face:  -z ≤ -z_min
  makePlane(Eigen::Vector3d(0, 0, -1), -lower_corner.z());

  return planes;
}

/**
 * @brief Gets the Lyapunov threshold value, Gamma(ref_state), from the applied reference ref_state. The constraint is c' * x <= d(ref_state), and the Lyapunov function is getLyapunovValue(x, ref_state) = (x - ref_state)' * P * (x - ref_state) (with P > 0).
 *
 * @param d the d component of constraint: c.transpose() x <= d
 * @param c the c component of constraint: c.transpose() x <= d
 * @return Lyapunov threshold value
 */
double DSM::lyapunovThreshold(const double& d, const Eigen::VectorXd& c) const
{
  double numerator = std::pow(-c.transpose() * ref_state_ + d, 2);
  double denominator = c.transpose() * P_matrix_.inverse() * c;
  return numerator / denominator;
}
