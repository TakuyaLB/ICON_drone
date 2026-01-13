#pragma once

#include "common_types.h"
#include <cmath> // for trig functions
#include <string>
#include <unsupported/Eigen/MatrixFunctions> // for matrix exponential
#include <yaml-cpp/yaml.h>

namespace utilities
{
  AllParams loadParamsFromYaml(const std::string& file_path);
  void loadTunningParams(AllParams& params, const YAML::Node& config);
  void loadSysParams(AllParams& params, const YAML::Node& config);
  void loadConstraints(AllParams& params, const YAML::Node& config);
  std::pair<Eigen::MatrixXd, Eigen::MatrixXd>
  solveLQR(const Eigen::MatrixXd& A,
           const Eigen::MatrixXd& B,
           const Eigen::MatrixXd& Q,
           const Eigen::MatrixXd& R,
           int state_dim,
           double tolerance = 1e-6,
           int max_iter = 1000);
  void computeMPCParams(AllParams& params);
  void loadMPCParams(AllParams& params, const YAML::Node& config);
  void loadGovernorParams(AllParams& params, const YAML::Node& config);
  void loadPathPlannerParams(AllParams& params, const YAML::Node& config);
  void loadSFCParams(AllParams& params, const YAML::Node& config);
} // namespace utilities
