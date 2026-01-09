#pragma once
#include "utilities/common_types.h"

class LQR
{
public:
  LQR(const utilities::AllParams& params);
  Eigen::VectorXd getLQRCommand(const Eigen::VectorXd& current_state,
                                const Eigen::VectorXd& ref_state);

private:
  size_t yawToIdx(double yaw);
  std::vector<Eigen::MatrixXd> K_;
  double equilib_yaw_interval_;
};
