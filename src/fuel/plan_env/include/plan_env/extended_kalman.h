#ifndef EXTENDED_KALMAN_H
#define EXTENDED_KALMAN_H

#include <Eigen/Dense>

class ExtendedKalmanFilter
{
public:
  // Constructor
  ExtendedKalmanFilter(double dt,
                       const Eigen::MatrixXd& Q,
                       const Eigen::MatrixXd& R,
                       const Eigen::MatrixXd& P0);

  // Initialize the filter with raw sensor data [x, y, vx, vy]
  void init(const Eigen::VectorXd& x0);

  // Coast the obstacle forward using physics
  void predict(double current_dt);

  // Correct the obstacle using new sensor data
  void update(double obs_x, double obs_y, double obs_vx, double obs_vy);

  // Retrieve the 5-state vector: [X, Y, Speed, Yaw, Yaw Rate]
  Eigen::VectorXd getState() const;

  // Retrieve the 5x5 covariance matrix
  Eigen::MatrixXd getCovariance() const { return P; }
  Eigen::MatrixXd getProcessNoise() const { return Q; }

private:
  double dt;
  int n; // State size is now 5
  bool initialized;

  Eigen::VectorXd x_hat;
  Eigen::MatrixXd P;
  Eigen::MatrixXd Q;
  Eigen::MatrixXd R;
  Eigen::MatrixXd I;
};

#endif // EXTENDED_KALMAN_H