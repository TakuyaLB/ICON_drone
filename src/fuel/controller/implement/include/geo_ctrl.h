#pragma once
#include "utilities/common_types.h"
#include <Eigen/Core>
#include <Eigen/Geometry>

// Geometric SE(3) safety-hover controller (Lee et al., CDC 2010).
//
// Outer loop: position + velocity error → desired force vector →
//   desired attitude (R_des).  Adapted from FUEL's SO3Control (outer loop only).
// Inner loop: attitude error on SO(3) (Eq. 9) → body-rate command.
//   Derived from Lee et al. 2010; not present in SO3Control (firmware handles it there).
//
// PX4's own rate controller closes the angular-rate loop, so this class
// only needs a P gain on attitude error (kR).  No angular-rate feedback
// is required from the state vector.
//
// Output convention matches the existing LQR / MPC output:
//   cmd = [thrust_deviation_N, omega_x, omega_y, omega_z]  (FLU body frame)
// where thrust_deviation_N is the deviation from hover thrust in Newtons.
// The px4_command_node adds mass*g and normalises before sending to PX4.

class GeoCtrl
{
public:
  explicit GeoCtrl(const utilities::AllParams& params);

  // current_state: [x, y, z, vx, vy, vz, roll, pitch, yaw]  (9-D)
  // ref_state:     [x, y, z,  0,  0,  0,    0,     0, yaw]  (hover target)
  // Returns 4-D [thrust_deviation_N, omega_x, omega_y, omega_z].
  Eigen::VectorXd getCommand(const Eigen::VectorXd& current_state,
                             const Eigen::VectorXd& ref_state) const;

private:
  double mass_, g_;
  Eigen::Vector3d kx_; // position gains  [N/m]
  Eigen::Vector3d kv_; // velocity gains  [N·s/m]
  Eigen::Vector3d kR_; // attitude gains  [rad/s per rad]
};
