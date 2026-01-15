#include "sfc_box.h"
#include <algorithm>
#include <cmath>

SFCBox::SFCBox(const utilities::AllParams& params,
               const std::shared_ptr<VoxelMap> voxel_map_ptr,
               const rclcpp::Logger& logger)
: params_(params), voxel_map_ptr_(voxel_map_ptr), logger_(logger)
{
  RCLCPP_INFO(logger_, "Initialized SFCBox (box-based algorithm from SFCBox)");
  initializeSFCBoxParams();
}

void SFCBox::initializeSFCBoxParams()
{
  // Create enhanced SFCBox parameters from ICON SFC parameters
  sfc_box::SFCBoxParams SFCBox_params;

  // Map ICON parameters to SFCBox parameters
  SFCBox_params.resolution = params_.sfc_params.box_resolution;
  SFCBox_params.cloud_margin = params_.sfc_params.box_cloud_margin;
  SFCBox_params.cube_margin = params_.sfc_params.box_cube_margin;
  SFCBox_params.max_inflate_iter = params_.sfc_params.box_max_inflate_iter;
  SFCBox_params.step_length = params_.sfc_params.box_step_length;
  SFCBox_params.is_proj_cube = false; // Always use 3D cubes
  SFCBox_params.max_vel = params_.sfc_params.box_max_vel;
  SFCBox_params.max_acc = params_.sfc_params.box_max_acc;

  // Get map dimensions from voxel map
  Eigen::Vector3d map_size = voxel_map_ptr_->map_params_.map_max_boundary_ -
                             voxel_map_ptr_->map_params_.map_min_boundary_;
  SFCBox_params.x_size = map_size[0];
  SFCBox_params.y_size = map_size[1];
  SFCBox_params.z_size = map_size[2];

  // Initialize SFCBox bridge with these parameters
  SFCBox_bridge_ = std::make_unique<SFCBoxBridge>(params_, voxel_map_ptr_, logger_);
  SFCBox_bridge_->setSFCBoxParams(SFCBox_params);

  RCLCPP_INFO(logger_, "SFCBox parameters initialized:");
  RCLCPP_INFO(logger_, "  Resolution: %.3f m", SFCBox_params.resolution);
  RCLCPP_INFO(logger_, "  Cloud margin: %.3f m", SFCBox_params.cloud_margin);
  RCLCPP_INFO(logger_, "  Cube margin: %.3f m", SFCBox_params.cube_margin);
  RCLCPP_INFO(logger_, "  Max inflate iterations: %d", SFCBox_params.max_inflate_iter);
  RCLCPP_INFO(logger_, "  Max velocity: %.2f m/s", SFCBox_params.max_vel);
  RCLCPP_INFO(logger_, "  Max acceleration: %.2f m/s²", SFCBox_params.max_acc);
  RCLCPP_INFO(logger_, "  Map size: [%.1f, %.1f, %.1f] m",
              SFCBox_params.x_size, SFCBox_params.y_size, SFCBox_params.z_size);
}

bool SFCBox::getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
                    const std::vector<Eigen::Vector3d>& path)
{
  sfcPolys.clear();

  if (path.empty()) {
    RCLCPP_WARN(logger_, "SFCBox generation failed - empty path provided");
    return false;
  }

  // Use the SFCBox bridge to generate SFC
  bool success = SFCBox_bridge_->getSFC(sfcPolys, path);

  if (success && !sfcPolys.empty()) {
    return true;
  } else {
    RCLCPP_WARN(logger_, "=== SFCBox FAILED: success=%s, polyhedra_count=%zu ===",
                success ? "true" : "false", sfcPolys.size());
    return false;
  }
}

const sfc_box::SFCBoxParams& SFCBox::getSFCBoxParams() const
{
  return SFCBox_bridge_->getSFCBoxParams();
}

void SFCBox::setSFCBoxParams(const sfc_box::SFCBoxParams& params)
{
  SFCBox_bridge_->setSFCBoxParams(params);
}
