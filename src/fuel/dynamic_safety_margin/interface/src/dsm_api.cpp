#include "dsm/dsm_api.h"
#include "dsm.h"
#include <iostream>

DynamicSafetyMargin::DynamicSafetyMargin(const utilities::AllParams& params, const std::shared_ptr<VoxelMap> voxel_map_ptr, const rclcpp::Logger& logger)
{
  dsm_ptr_ = std::make_shared<DSM>(params, voxel_map_ptr, logger);
}

/**
 * @brief calculate the dynamic safety margin of the state with respect to reference
 *
 * @param current_state state (position, position_dot, roll, pitch, yaw)
 * @param ref_state the target reference for state
 * @return double value of dyanmic safety margin
 */
double DynamicSafetyMargin::getDSM(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state, const std::vector<Eigen::Vector3d>& dynamic_obstacles)
{
  double dsm_value = dsm_ptr_->getDSM(current_state, ref_state, dynamic_obstacles);
  return dsm_value;
}

/**
 * @brief calculate Lyapunov threshold of the state with respect to reference
 *
 * @param current_state position, position_dot, roll, pitch, yaw
 * @param ref_state the target reference for state
 * @return double value of Lyapunov threshold
 */
double DynamicSafetyMargin::getLyapunovThreshold(const Eigen::VectorXd& current_state, const Eigen::VectorXd& ref_state)
{
  return dsm_ptr_->getLyapunovThreshold(current_state, ref_state);
}

double DynamicSafetyMargin::getLyapunovValue(const Eigen::VectorXd& current_state,
                                             const Eigen::VectorXd& ref_state) const
{
  dsm_ptr_->getLyapunovValue(current_state, ref_state);
}

void DynamicSafetyMargin::setSFCData(const std::vector<utilities::SFCPolyhedron>& sfc_polys)
{
  dsm_ptr_->setSFCData(sfc_polys);
}

int DynamicSafetyMargin::getBestSFCBoxIdx(const Eigen::Vector3d& ref_pos) const
{
  return dsm_ptr_->getBestSFCBoxIdx(ref_pos);
}