#include "sfc_box.h"
#include <algorithm>
#include <cmath>

SFCBox::SFCBox(const utilities::AllParams& params,
               const std::shared_ptr<VoxelMap> map,
               const rclcpp::Logger& logger)
: params_(params), map_(map), logger_(logger), timeout_ms_(params.tunning_params.timeout_sfc_ms)
{
  initializeSFCBoxParams();
}

void SFCBox::initializeSFCBoxParams()
{
  // Map ICON parameters to SFCBox parameters
  sfc_box_params_.resolution = params_.sfc_params.box_resolution;
  sfc_box_params_.cloud_margin = params_.sfc_params.box_cloud_margin;
  sfc_box_params_.cube_margin = params_.sfc_params.box_cube_margin;
  sfc_box_params_.max_inflate_iter = params_.sfc_params.box_max_inflate_iter;
  sfc_box_params_.step_length = params_.sfc_params.box_step_length;
  sfc_box_params_.inflation_ordering_mode =
    static_cast<sfc_box::SFCBoxParams::InflationOrderingMode>(params_.sfc_params.box_inflation_ordering_mode);
  sfc_box_params_.is_proj_cube = false; // Always use 3D cubes
  sfc_box_params_.max_vel = params_.sfc_params.box_max_vel;
  sfc_box_params_.max_acc = params_.sfc_params.box_max_acc;
  sfc_box_params_.obstacle_distance_threshold =
    params_.path_planner_params.rrt_safety_margin + params_.sys_params.agent_size;
  sfc_box_params_.dyna_obs_clearance_radius = params_.path_planner_params.dyna_obs_clearance_radius;

  sfc_box_generator_ = std::make_unique<sfc_box::SFCBoxGenerator>(sfc_box_params_, map_, logger_);

  RCLCPP_INFO(logger_, "SFCBox parameters initialized:");
  RCLCPP_INFO(logger_, "  Resolution: %.3f m", sfc_box_params_.resolution);
  RCLCPP_INFO(logger_, "  Cloud margin: %.3f m", sfc_box_params_.cloud_margin);
  RCLCPP_INFO(logger_, "  Cube margin: %.3f m", sfc_box_params_.cube_margin);
  RCLCPP_INFO(logger_, "  Max inflate iterations: %d", sfc_box_params_.max_inflate_iter);
  RCLCPP_INFO(logger_, "  Inflation ordering: %s",
              sfc_box_params_.inflation_ordering_mode == sfc_box::SFCBoxParams::InflationOrderingMode::SINGLE
                ? "single YXZ"
                : sfc_box_params_.inflation_ordering_mode == sfc_box::SFCBoxParams::InflationOrderingMode::THREE_CYCLIC
                    ? "three cyclic (XYZ, YZX, ZXY)"
                    : "all six permutations");
  RCLCPP_INFO(logger_, "  Max velocity: %.2f m/s", sfc_box_params_.max_vel);
  RCLCPP_INFO(logger_, "  Max acceleration: %.2f m/s^2", sfc_box_params_.max_acc);
  RCLCPP_INFO(logger_, "  Obstacle distance threshold: %.3f m (rrt_safety_margin + agent_size)",
              sfc_box_params_.obstacle_distance_threshold);
}

utilities::SolveStatus SFCBox::getSFC(std::vector<utilities::SFCPolyhedron>& sfcPolys,
                                      const std::vector<Eigen::Vector3d>& path,
                                      const std::vector<Eigen::Vector3d>& dyna_obstacles)
{
  sfcPolys.clear();

  if (path.empty()) {
    RCLCPP_WARN(logger_, "SFCBox generation failed - empty path provided");
    return utilities::SolveStatus::FAILURE;
  }

  std::vector<sfc_box::Cube> cubes;
  utilities::SolveStatus gen_status = sfc_box_generator_->generateSFC(path, cubes, dyna_obstacles, timeout_ms_);

  if (gen_status == utilities::SolveStatus::TIMEOUT)
    return utilities::SolveStatus::TIMEOUT;

  // Convert cubes to ICON polyhedron format
  convertCubesToPolyhedra(cubes, sfcPolys);

  // Validate and filter the polyhedra
  size_t valid_count = validateAndFilterPolyhedra(sfcPolys);

  if (gen_status == utilities::SolveStatus::SUCCESS && valid_count > 0) {
    return utilities::SolveStatus::SUCCESS;
  } else {
    RCLCPP_WARN(logger_, "=== SFCBox FAILED: polyhedra_count=%zu ===", valid_count);
    return utilities::SolveStatus::FAILURE;
  }
}

void SFCBox::convertCubesToPolyhedra(const std::vector<sfc_box::Cube>& cubes,
                                     std::vector<utilities::SFCPolyhedron>& sfcPolys)
{
  sfcPolys.clear();
  sfcPolys.reserve(cubes.size());

  for (const auto& cube : cubes) {
    if (!cube.valid) {
      continue;
    }

    // Convert cube to H-representation
    Eigen::MatrixX4d hPoly = cube.toHRepresentation();

    // Use cube center as interior point, but validate and adjust if needed
    Eigen::Vector3d interiorPoint = cube.center;

    // Validate that the cube center satisfies all constraints
    bool centerValid = true;
    double maxViolation = 0.0;
    for (int i = 0; i < hPoly.rows(); ++i) {
      double value = hPoly(i, 0) * interiorPoint[0] +
                     hPoly(i, 1) * interiorPoint[1] +
                     hPoly(i, 2) * interiorPoint[2] +
                     hPoly(i, 3);
      if (value > 1e-10) { // Small tolerance for numerical precision
        centerValid = false;
        maxViolation = std::max(maxViolation, value);
      }
    }

    if (!centerValid) {
      // If center is not valid, try to find a better interior point
      // Use a simple approach: shrink the cube slightly and use that center
      RCLCPP_DEBUG(logger_, "Cube center violates constraints by %.6f, adjusting...", maxViolation);

      // Calculate a safer interior point by moving toward the cube center
      // from the boundaries by a small margin
      double margin = 0.01; // 1cm margin

      interiorPoint[0] = (cube.box[0].first + cube.box[0].second) / 2.0;
      interiorPoint[1] = (cube.box[1].first + cube.box[1].second) / 2.0;
      interiorPoint[2] = (cube.box[2].first + cube.box[2].second) / 2.0;

      // Shrink boundaries slightly
      double x_range = cube.box[0].second - cube.box[0].first;
      double y_range = cube.box[1].second - cube.box[1].first;
      double z_range = cube.box[2].second - cube.box[2].first;

      if (x_range > 2 * margin) {
        double x_shrink = std::min(margin, x_range * 0.1);
        if (interiorPoint[0] - cube.box[0].first < x_shrink) {
          interiorPoint[0] = cube.box[0].first + x_shrink;
        } else if (cube.box[0].second - interiorPoint[0] < x_shrink) {
          interiorPoint[0] = cube.box[0].second - x_shrink;
        }
      }

      if (y_range > 2 * margin) {
        double y_shrink = std::min(margin, y_range * 0.1);
        if (interiorPoint[1] - cube.box[1].first < y_shrink) {
          interiorPoint[1] = cube.box[1].first + y_shrink;
        } else if (cube.box[1].second - interiorPoint[1] < y_shrink) {
          interiorPoint[1] = cube.box[1].second - y_shrink;
        }
      }

      if (z_range > 2 * margin) {
        double z_shrink = std::min(margin, z_range * 0.1);
        if (interiorPoint[2] - cube.box[2].first < z_shrink) {
          interiorPoint[2] = cube.box[2].first + z_shrink;
        } else if (cube.box[2].second - interiorPoint[2] < z_shrink) {
          interiorPoint[2] = cube.box[2].second - z_shrink;
        }
      }

      // Validate the adjusted point
      bool adjustedValid = true;
      for (int i = 0; i < hPoly.rows(); ++i) {
        double value = hPoly(i, 0) * interiorPoint[0] +
                       hPoly(i, 1) * interiorPoint[1] +
                       hPoly(i, 2) * interiorPoint[2] +
                       hPoly(i, 3);
        if (value > 1e-8) {
          adjustedValid = false;
          break;
        }
      }

      if (!adjustedValid) {
        RCLCPP_WARN(logger_, "Failed to find valid interior point for cube, skipping");
        continue;
      } else {
        RCLCPP_DEBUG(logger_, "Successfully adjusted interior point");
      }
    }

    // Validate the H-representation
    if (hPoly.rows() >= 4 && hPoly.cols() == 4 &&
        hPoly.allFinite() && interiorPoint.allFinite()) {

      sfcPolys.emplace_back(hPoly, interiorPoint);
    } else {
      RCLCPP_WARN(logger_, "Invalid cube conversion - skipping (rows=%d, cols=%d)",
                  static_cast<int>(hPoly.rows()), static_cast<int>(hPoly.cols()));
    }
  }
}

size_t SFCBox::validateAndFilterPolyhedra(std::vector<utilities::SFCPolyhedron>& sfcPolys)
{
  std::vector<utilities::SFCPolyhedron> validPolys;
  validPolys.reserve(sfcPolys.size());

  for (size_t idx = 0; idx < sfcPolys.size(); ++idx) {
    auto& poly = sfcPolys[idx];

    // Check for finite values
    if (!poly.hPoly.allFinite() || !poly.interiorPoint.allFinite()) {
      continue;
    }

    // Check minimum dimensions
    if (poly.hPoly.rows() < 4 || poly.hPoly.cols() != 4) {
      continue;
    }

    // Estimate volume (approximate using bounding box)
    // Find min/max coordinates from half-space representation
    double x_min = -1e6, x_max = 1e6, y_min = -1e6, y_max = 1e6, z_min = -1e6, z_max = 1e6;

    for (int i = 0; i < poly.hPoly.rows(); ++i) {
      double a = poly.hPoly(i, 0);
      double b = poly.hPoly(i, 1);
      double c = poly.hPoly(i, 2);
      double d = poly.hPoly(i, 3);

      // Handle axis-aligned constraints
      if (std::abs(a) > 0.9 && std::abs(b) < 0.1 && std::abs(c) < 0.1) {
        if (a > 0)
          x_max = std::min(x_max, -d); // ax + by + cz + d <= 0 => ax <= -d => x <= -d/a
        else
          x_min = std::max(x_min, -d / a); // -ax + by + cz + d <= 0 => ax >= d => x >= d/a
      } else if (std::abs(b) > 0.9 && std::abs(a) < 0.1 && std::abs(c) < 0.1) {
        if (b > 0)
          y_max = std::min(y_max, -d);
        else
          y_min = std::max(y_min, -d / b);
      } else if (std::abs(c) > 0.9 && std::abs(a) < 0.1 && std::abs(b) < 0.1) {
        if (c > 0)
          z_max = std::min(z_max, -d);
        else
          z_min = std::max(z_min, -d / c);
      }
    }

    double volume = (x_max - x_min) * (y_max - y_min) * (z_max - z_min);

    // Filter by minimum volume if specified
    if (params_.sfc_params.min_polyhedron_volume > 0 &&
        volume < params_.sfc_params.min_polyhedron_volume) {
      continue;
    }

    validPolys.push_back(std::move(poly));
  }

  // Apply maximum count limit if specified
  if (params_.sfc_params.max_polyhedra_count > 0 &&
      validPolys.size() > static_cast<size_t>(params_.sfc_params.max_polyhedra_count)) {
    RCLCPP_WARN(logger_, "Limiting polyhedra from %zu to %d",
                validPolys.size(), params_.sfc_params.max_polyhedra_count);
    validPolys.resize(params_.sfc_params.max_polyhedra_count);
  }

  sfcPolys = std::move(validPolys);
  return sfcPolys.size();
}
