#include "plan_env/extended_kalman.h"
#include <cmath>
#include <stdexcept>

ExtendedKalmanFilter::ExtendedKalmanFilter(double dt,
                                           const Eigen::MatrixXd& Q,
                                           const Eigen::MatrixXd& R,
                                           const Eigen::MatrixXd& P0)
: dt(dt), Q(Q), R(R), P(P0), n(5), initialized(false) // 5 states!
{
  I = Eigen::MatrixXd::Identity(n, n);
  x_hat = Eigen::VectorXd::Zero(n);
}

void ExtendedKalmanFilter::init(const Eigen::VectorXd& x0)
{
  if (x0.rows() != 4) throw std::invalid_argument("Expected 4 measurements [x,y,vx,vy].");

  double px = x0(0);
  double py = x0(1);
  double vx = x0(2);
  double vy = x0(3);

  // Convert Cartesian velocity to Polar (Speed and Yaw)
  double v = std::sqrt(vx * vx + vy * vy);
  double yaw = std::atan2(vy, vx);

  x_hat = Eigen::VectorXd::Zero(n);
  x_hat << px, py, v, yaw, 0.0; // Assume yaw_rate is initially 0

  initialized = true;
}

void ExtendedKalmanFilter::predict(double current_dt)
{
  if (!initialized) throw std::runtime_error("Filter not initialized!");
  dt = current_dt;

  double px = x_hat(0);
  double py = x_hat(1);
  double v = x_hat(2);
  double yaw = x_hat(3);
  double yawd = x_hat(4); // Yaw rate

  // 1. Predict State (Non-Linear CTRV Physics)
  double px_p, py_p;

  // Safeguard against division by zero when driving straight
  if (std::fabs(yawd) > 0.001) {
    px_p = px + (v / yawd) * (std::sin(yaw + yawd * dt) - std::sin(yaw));
    py_p = py + (v / yawd) * (std::cos(yaw) - std::cos(yaw + yawd * dt));
  } else {
    px_p = px + v * dt * std::cos(yaw);
    py_p = py + v * dt * std::sin(yaw);
  }

  x_hat(0) = px_p;
  x_hat(1) = py_p;
  // v (index 2) remains constant in CTRV
  x_hat(3) = yaw + yawd * dt;
  // yawd (index 4) remains constant in CTRV

  // 2. Calculate Jacobian Matrix A (5x5)
  Eigen::MatrixXd A = Eigen::MatrixXd::Identity(n, n);
  if (std::fabs(yawd) > 0.001) {
    A(0, 2) = (std::sin(yaw + yawd * dt) - std::sin(yaw)) / yawd;
    A(0, 3) = v * (std::cos(yaw + yawd * dt) - std::cos(yaw)) / yawd;
    A(0, 4) = v * dt * std::cos(yaw + yawd * dt) / yawd - v * (std::sin(yaw + yawd * dt) - std::sin(yaw)) / (yawd * yawd);

    A(1, 2) = (std::cos(yaw) - std::cos(yaw + yawd * dt)) / yawd;
    A(1, 3) = v * (std::sin(yaw + yawd * dt) - std::sin(yaw)) / yawd;
    A(1, 4) = v * dt * std::sin(yaw + yawd * dt) / yawd - v * (std::cos(yaw) - std::cos(yaw + yawd * dt)) / (yawd * yawd);
  } else {
    A(0, 2) = std::cos(yaw) * dt;
    A(0, 3) = -v * std::sin(yaw) * dt;
    A(1, 2) = std::sin(yaw) * dt;
    A(1, 3) = v * std::cos(yaw) * dt;
  }

  // 3. Update Covariance
  P = A * P * A.transpose() + Q;
}

void ExtendedKalmanFilter::update(double obs_x, double obs_y, double obs_vx, double obs_vy)
{
  if (!initialized) throw std::runtime_error("Filter not initialized!");

  double px = x_hat(0);
  double py = x_hat(1);
  double v = x_hat(2);
  double yaw = x_hat(3);

  // 1. Expected Measurement Function h(x)
  // Converting internal EKF state (Speed/Yaw) back into Cartesian (VX/VY)
  Eigen::VectorXd h_x(4);
  h_x << px, py, v * std::cos(yaw), v * std::sin(yaw);

  // 2. Measurement Jacobian H (Size 4x5)
  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, n);
  H(0, 0) = 1.0;
  H(1, 1) = 1.0;
  H(2, 2) = std::cos(yaw);
  H(2, 3) = -v * std::sin(yaw);
  H(3, 2) = std::sin(yaw);
  H(3, 3) = v * std::cos(yaw);

  // 3. Actual Sensor Measurement
  Eigen::VectorXd z(4);
  z << obs_x, obs_y, obs_vx, obs_vy;

  // 4. Standard EKF Update
  Eigen::VectorXd innovation = z - h_x;

  // Normalize innovation yaw angle (if we were directly measuring yaw, but we aren't, so this is safe)
  Eigen::MatrixXd S = H * P * H.transpose() + R;
  Eigen::MatrixXd K = P * H.transpose() * S.inverse();

  x_hat = x_hat + K * innovation;

  // Normalize internal yaw to keep it within -PI to PI
  while (x_hat(3) > M_PI)
    x_hat(3) -= 2. * M_PI;
  while (x_hat(3) < -M_PI)
    x_hat(3) += 2. * M_PI;

  P = (I - K * H) * P;
}

Eigen::VectorXd ExtendedKalmanFilter::getState() const
{
  return x_hat;
}