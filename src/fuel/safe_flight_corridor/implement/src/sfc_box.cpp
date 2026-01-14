#include "sfc_box.h"
#include <algorithm>
#include <cmath>

SFCBox::SFCBox(const utilities::AllParams& params,
               const std::shared_ptr<VoxelMap> voxel_map_ptr,
               const rclcpp::Logger& logger)
: params_(params), voxel_map_ptr_(voxel_map_ptr), logger_(logger)
{
  RCLCPP_INFO(logger_, "Initialized SFCBox (box-based algorithm from Btraj)");
  initializeBtrajParams();
}

void SFCBox::initializeBtrajParams()
{
  // Create enhanced Btraj parameters from ICON SFC parameters
  sfc_box::SFCBoxParams btraj_params;

  // Map ICON parameters to Btraj parameters
  btraj_params.resolution = params_.sfc_params.box_resolution;
  btraj_params.cloud_margin = params_.sfc_params.box_cloud_margin;
  btraj_params.cube_margin = params_.sfc_params.box_cube_margin;
  btraj_params.max_inflate_iter = params_.sfc_params.box_max_inflate_iter;
  btraj_params.step_length = params_.sfc_params.box_step_length;
  btraj_params.is_proj_cube = false; // Always use 3D cubes
  btraj_params.max_vel = params_.sfc_params.box_max_vel;
  btraj_params.max_acc = params_.sfc_params.box_max_acc;

  // Get map dimensions from voxel map
  Eigen::Vector3d map_size = voxel_map_ptr_->map_params_.map_max_boundary_ -
                             voxel_map_ptr_->map_params_.map_min_boundary_;
  btraj_params.x_size = map_size[0];
  btraj_params.y_size = map_size[1];
  btraj_params.z_size = map_size[2];

  // Initialize Btraj bridge with these parameters
  btraj_bridge_ = std::make_unique<BtrajSFCBridge>(params_, voxel_map_ptr_, logger_);
  btraj_bridge_->setBtrajParams(btraj_params);

  RCLCPP_INFO(logger_, "SFCBox parameters initialized:");
  RCLCPP_INFO(logger_, "  Resolution: %.3f m", btraj_params.resolution);
  RCLCPP_INFO(logger_, "  Cloud margin: %.3f m", btraj_params.cloud_margin);
  RCLCPP_INFO(logger_, "  Cube margin: %.3f m", btraj_params.cube_margin);
  RCLCPP_INFO(logger_, "  Max inflate iterations: %d", btraj_params.max_inflate_iter);
  RCLCPP_INFO(logger_, "  Max velocity: %.2f m/s", btraj_params.max_vel);
  RCLCPP_INFO(logger_, "  Max acceleration: %.2f m/s²", btraj_params.max_acc);
  RCLCPP_INFO(logger_, "  Map size: [%.1f, %.1f, %.1f] m",
              btraj_params.x_size, btraj_params.y_size, btraj_params.z_size);
}

bool SFCBox::getSFC(std::vector<utilities::SFCPolyhedronWithInterior>& sfcPolys,
                    const std::vector<Eigen::Vector3d>& path)
{
  sfcPolys.clear();

  if (path.empty()) {
    RCLCPP_WARN(logger_, "SFCBox generation failed - empty path provided");
    return false;
  }

  RCLCPP_INFO(logger_, "Generating SFC using SFCBox (box-based Btraj) algorithm for path with %zu waypoints",
              path.size());

  // Use the Btraj bridge to generate SFC
  bool success = btraj_bridge_->getSFC(sfcPolys, path);

  if (success && !sfcPolys.empty()) {
    RCLCPP_INFO(logger_, "Successfully generated SFC using SFCBox algorithm with %zu polyhedra",
                sfcPolys.size());
    return true;
  } else {
    RCLCPP_WARN(logger_, "SFCBox generation failed - no valid polyhedra generated");
    return false;
  }
}

const sfc_box::SFCBoxParams& SFCBox::getBtrajParams() const
{
  return btraj_bridge_->getBtrajParams();
}

void SFCBox::setBtrajParams(const sfc_box::SFCBoxParams& params)
{
  btraj_bridge_->setBtrajParams(params);
}
