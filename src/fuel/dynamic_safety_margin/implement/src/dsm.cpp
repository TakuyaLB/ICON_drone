#include "dsm.h"
#include <algorithm>
#include <cmath>
#include <iostream>

DSM::DSM(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger)
: agent_size_(params.sys_params.agent_size),
  ctrl_input_max_(params.constraints.ctrl_input_max),
  ctrl_input_min_(params.constraints.ctrl_input_min),
  scale_factor_thrust_(params.governor_params.scale_factor_thrust),
  scale_factor_obstacle_(params.governor_params.scale_factor_obstacle),
  scale_factor_angular_rate_(params.governor_params.scale_factor_angular_rate),
  K_matrix_(params.MPC_params.K_matrix),
  P_matrix_(params.MPC_params.P_matrix),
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
                   const Eigen::VectorXd& ref_state)
{
  // RCLCPP_INFO(logger_, "Calculating DSM...");

  current_state_ = current_state;
  ref_state_ = ref_state;

  // RCLCPP_INFO(logger_, "Current state: %.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f ", current_state(0), current_state(1), current_state(2), current_state(3), current_state(4), current_state(5), current_state(6), current_state(7), current_state(8));
  // RCLCPP_INFO(logger_, "Reference state: %.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f, %0.3f, %.3f, %0.3f ", ref_state(0), ref_state(1), ref_state(2), ref_state(3), ref_state(4), ref_state(5), ref_state(6), ref_state(7), ref_state(8));

  lyapunov_val_ = getLyapunovValue(current_state, ref_state);

  // RCLCPP_INFO(logger_, "Lyapunov value: %.3f", lyapunov_val_);

  double DSM_thrust = scale_factor_thrust_ * (thrustThreshold() - lyapunov_val_);

  // auto DSM_obstacle = scale_factor_obstacle_ * (obstacleThreshold() - (current_state - ref_state).norm());
  double DSM_obstacle = 1000.0; // TODO disable obstacle avoidance for now
  double DSM_angular_rate = scale_factor_angular_rate_ * (angularRateThreshold() - lyapunov_val_);

  // RCLCPP_INFO(logger_, "Lyapunov value: %.3f", lyapunov_val_);
  // RCLCPP_INFO(logger_, "DSM_thrust_threshold: %.3f", thrustThreshold());
  // // RCLCPP_INFO(logger_, "DSM_obstacle: %.3f", DSM_obstacle);
  // RCLCPP_INFO(logger_, "DSM_angular_rate_threshold: %.3f", angularRateThreshold());

  auto dsm_min = std::min({DSM_thrust, DSM_obstacle, DSM_angular_rate});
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
  // double DSM_obstacle = scale_factor_obstacle_ * obstacleThreshold();
  double DSM_obstacle = 1000.0; // TODO disable obstacle avoidance for now
  double DSM_angular_rate = angularRateThreshold();
  return std::min({DSM_thrust, DSM_obstacle, DSM_angular_rate});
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

/**
 * @brief   Gets the dynamic safety margin of the obstacle constraint, $\Delta^o_i$. Also output the Lyapunov threshold value
 *
 * @return double the lyapunov threshold for obstacle constraints
 */
double DSM::obstacleThreshold() const
{
  Eigen::Vector3d pos = ref_state_.head<3>();
  double dist_to_obs = voxel_map_ptr_->getDistance(pos);
  // RCLCPP_INFO(logger_, "Distance to nearest obstacle: %.3f", dist_to_obs);
  // RCLCPP_INFO(logger_, "Agent size: %.3f", agent_size_);
  return dist_to_obs - agent_size_;
}

// /**
//  * @brief   Gets the dynamic safety margin of the obstacle constraint, $\Delta^o_i$. Also output the Lyapunov threshold value
//  *
//  * @return double the lyapunov threshold for obstacle constraints
//  */
// double DSM::obstacleThreshold() const
// {

//   // Initialize thresholds vector with size equal to number of obstacles
//   std::vector<double> thresholds(obstacle_pos_.size());

//   // Loop over all obstacles
//   for (size_t i = 0; i < obstacle_pos_.size(); ++i)
//   {
//     Eigen::Vector3d diff = ref_state_.head(3) - obstacle_pos_[i];
//     Eigen::VectorXd c(9);
//     c.head(3) = -diff;
//     c.tail(6).setZero();
//     c.normalize();

//     double d = c.head(3).dot(obstacle_pos_[i]) - obstacle_sizes_[i] - agent_size_;
//     double gamma = lyapunovThreshold(d, c);

//     thresholds[i] = gamma;
//   }

//   double obstacle_lyapunov_threshold = *std::min_element(thresholds.begin(), thresholds.end());

//   return obstacle_lyapunov_threshold;
// }

/**
 * @brief   Gets the dynamic safety margin of the angular rate constraint.
 *
 * @param x_bar_v referenced equlibrium state
 * @return double the lyapunov threshold for angular rates
 */
double DSM::angularRateThreshold() const
{
  std::vector<double> omega_max_thresholds(3);
  std::vector<double> omega_min_thresholds(3);

  // loop over omega_x, omega_y and omega_z
  for (int i = 0; i < 3; ++i)
  {
    Eigen::VectorXd c_max = -K_matrix_.row(i + 1).transpose();
    double d_max = ctrl_input_max_(i + 1) - K_matrix_.row(i + 1) * ref_state_;
    double temp = K_matrix_.row(i + 1) * ref_state_;
    omega_max_thresholds[i] = lyapunovThreshold(d_max, c_max);

    // RCLCPP_INFO(logger_, "i: %d", i);
    // RCLCPP_INFO(logger_, "K_matrix_.row * ref_state_: %.3f", temp);
    // RCLCPP_INFO(logger_, "ctrl_input_max_(%d): %.3f", i + 1, ctrl_input_max_(i + 1));
    // RCLCPP_INFO(logger_, "K_matrix_.row(%d): %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f", i + 1,
    //             K_matrix_(i + 1, 0), K_matrix_(i + 1, 1), K_matrix_(i + 1, 2),
    //             K_matrix_(i + 1, 3), K_matrix_(i + 1, 4), K_matrix_(i + 1, 5),
    //             K_matrix_(i + 1, 6), K_matrix_(i + 1, 7), K_matrix_(i + 1, 8));
    // RCLCPP_INFO(logger_, "d_max: %.3f", d_max);
    // RCLCPP_INFO(logger_, "ref_state_: %.3f, %.3f, %.3f, %.3f, %0.3f, %.3f, %.3f, %0.3f, %.3f", ref_state_(0), ref_state_(1), ref_state_(2), ref_state_(3), ref_state_(4), ref_state_(5), ref_state_(6), ref_state_(7), ref_state_(8));

    // RCLCPP_INFO(logger_, "omega_max_thresholds[%d]: %.3f", i, omega_max_thresholds[i]);

    Eigen::VectorXd c_min = K_matrix_.row(i + 1).transpose();
    double d_min = -ctrl_input_min_(i + 1) + K_matrix_.row(i + 1) * ref_state_;
    omega_min_thresholds[i] = lyapunovThreshold(d_min, c_min);
    // RCLCPP_INFO(logger_, "omega_min_thresholds[%d]: %.3f", i, omega_min_thresholds[i]);
  }

  double omega_max_thresh = *std::min_element(omega_max_thresholds.begin(), omega_max_thresholds.end());
  double omega_min_thresh = *std::min_element(omega_min_thresholds.begin(), omega_min_thresholds.end());

  double angular_rate_lyapunov_threshold = std::min(omega_max_thresh, omega_min_thresh);

  // std::cout << "angular_rate_lyapunov_threshold: " << angular_rate_lyapunov_threshold << std::endl;

  return angular_rate_lyapunov_threshold;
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