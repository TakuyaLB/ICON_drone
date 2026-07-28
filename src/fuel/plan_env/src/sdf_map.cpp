#include "plan_env/sdf_map.h"
#include "plan_env/map_ros.h"
#include <Eigen/Dense>
#include <iostream>
#include <plan_env/raycast.h>

namespace fast_planner
{
  SDFMap::SDFMap()
  {
  }

  SDFMap::~SDFMap()
  {
  }

  void SDFMap::initMap(std::shared_ptr<rclcpp::Node> nh)
  {
    nh_ = nh;
    mp_.reset(new MapParam);
    md_.reset(new MapData);
    mr_.reset(new MapROS);
    // Params of map properties
    double x_size, y_size, z_size;
    double local_map_size_x_, local_map_size_y_, local_map_size_z_;
    // nh->declare_parameter("sdf_map/resolution", -1.0);
    // nh->declare_parameter("sdf_map/map_size_x", -1.0);
    // nh->declare_parameter("sdf_map/map_size_y", -1.0);
    // nh->declare_parameter("sdf_map/map_size_z", -1.0);
    // nh->declare_parameter("sdf_map/obstacles_inflation", -1.0);
    // nh->declare_parameter("sdf_map/local_bound_inflate", 1.0);
    // nh->declare_parameter("sdf_map/local_map_margin", 1);
    // nh->declare_parameter("sdf_map/ground_height", 1.0);
    // nh->declare_parameter("sdf_map/default_dist", 5.0);
    // nh->declare_parameter("sdf_map/optimistic", true);
    // nh->declare_parameter("sdf_map/signed_dist", false);

    nh->get_parameter_or("sdf_map/resolution", mp_->resolution_, -1.0);
    nh->get_parameter_or("sdf_map/map_size_x", x_size, -1.0);
    nh->get_parameter_or("sdf_map/map_size_y", y_size, -1.0);
    nh->get_parameter_or("sdf_map/map_size_z", z_size, -1.0);
    nh->get_parameter_or("sdf_map/obstacles_inflation", mp_->obstacles_inflation_, -1.0);
    nh->get_parameter_or("sdf_map/local_bound_inflate", mp_->local_bound_inflate_, 1.0);
    nh->get_parameter_or("sdf_map/local_map_margin", mp_->local_map_margin_, 1);
    nh->get_parameter_or("sdf_map/ground_height", mp_->ground_height_, 1.0);
    // footprint free-seeding radius (0 = disabled). Opt-in; default off keeps the original behavior for drones that don't set it (e.g. x500).
    nh->get_parameter_or("sdf_map/footprint_clear_radius", mp_->footprint_clear_radius_, 0.0);
    nh->get_parameter_or("sdf_map/default_dist", mp_->default_dist_, 5.0);
    nh->get_parameter_or("sdf_map/optimistic", mp_->optimistic_, true);
    nh->get_parameter_or("sdf_map/signed_dist", mp_->signed_dist_, false);
    // dynamic obstacles
    nh->get_parameter_or("dynamic_obstacle_radius", mp_->dynamic_obstacle_radius_, 0.2);
    nh->get_parameter_or("dynamic_obstacle_height_min", mp_->dynamic_obstacle_height_min_, 0.0);
    nh->get_parameter_or("dynamic_obstacle_height_max", mp_->dynamic_obstacle_height_max_, 1.8);

    // prediction params
    nh->get_parameter_or("map_ros/time_step", mp_->time_step_, 0.1);
    nh->get_parameter_or("map_ros/KFiterations", mp_->KFiterations_, 10);

    mp_->local_bound_inflate_ = std::max(mp_->resolution_, mp_->local_bound_inflate_);
    mp_->resolution_inv_ = 1 / mp_->resolution_;
    mp_->map_origin_ = Eigen::Vector3d(-x_size / 2.0, -y_size / 2.0, mp_->ground_height_);
    mp_->map_size_ = Eigen::Vector3d(x_size, y_size, z_size);

    // Read local map region size (defaults to global map size if not specified)
    double local_x, local_y, local_z;
    nh->get_parameter_or("sdf_map/local_map_size_x", local_x, x_size);
    nh->get_parameter_or("sdf_map/local_map_size_y", local_y, y_size);
    nh->get_parameter_or("sdf_map/local_map_size_z", local_z, z_size);
    mp_->local_map_size_ = Eigen::Vector3d(local_x, local_y, local_z);

    RCLCPP_INFO(nh->get_logger(), "map_size: %.3f, %.3f, %.3f", x_size, y_size, z_size);
    RCLCPP_INFO(nh->get_logger(), "local_map_size: %.3f, %.3f, %.3f", local_x, local_y, local_z);

    for (int i = 0; i < 3; ++i)
      mp_->map_voxel_num_(i) = ceil(mp_->map_size_(i) / mp_->resolution_);
    for (int i = 0; i < 3; ++i)
      mp_->local_map_voxel_num_(i) = ceil(mp_->local_map_size_(i) / mp_->resolution_);

    mp_->map_min_boundary_ = mp_->map_origin_;
    mp_->map_max_boundary_ = mp_->map_origin_ + mp_->map_size_;
    // Params of raycasting-based fusion
    // nh->declare_parameter("sdf_map/p_hit", 0.70);
    // nh->declare_parameter("sdf_map/p_miss", 0.35);
    // nh->declare_parameter("sdf_map/p_min", 0.12);
    // nh->declare_parameter("sdf_map/p_max", 0.97);
    // nh->declare_parameter("sdf_map/p_occ", 0.80);
    // nh->declare_parameter("sdf_map/max_ray_length", -0.1);
    // nh->declare_parameter("sdf_map/virtual_ceil_height", -0.1);

    nh->get_parameter_or("sdf_map/p_hit", mp_->p_hit_, 0.70);
    nh->get_parameter_or("sdf_map/p_miss", mp_->p_miss_, 0.35);
    nh->get_parameter_or("sdf_map/p_min", mp_->p_min_, 0.12);
    nh->get_parameter_or("sdf_map/p_max", mp_->p_max_, 0.97);
    nh->get_parameter_or("sdf_map/p_occ", mp_->p_occ_, 0.80);
    nh->get_parameter_or("sdf_map/max_ray_length", mp_->max_ray_length_, -0.1);
    nh->get_parameter_or("sdf_map/virtual_ceil_height", mp_->virtual_ceil_height_, -0.1);
    nh->get_parameter_or("sdf_map/clearing_penalty_factor", mp_->clearing_penalty_factor_, 3.0);

    auto logit = [](const double& x) { return log(x / (1 - x)); };
    mp_->prob_hit_log_ = logit(mp_->p_hit_);
    mp_->prob_miss_log_ = logit(mp_->p_miss_);
    mp_->clamp_min_log_ = logit(mp_->p_min_);
    mp_->clamp_max_log_ = logit(mp_->p_max_);
    mp_->min_occupancy_log_ = logit(mp_->p_occ_);
    mp_->unknown_flag_ = 0.01;
    std::cout << "hit: " << mp_->prob_hit_log_ << ", miss: " << mp_->prob_miss_log_
              << ", min: " << mp_->clamp_min_log_ << ", max: " << mp_->clamp_max_log_
              << ", thresh: " << mp_->min_occupancy_log_ << std::endl;

    // Initialize data buffer of map
    int buffer_size = mp_->map_voxel_num_(0) * mp_->map_voxel_num_(1) * mp_->map_voxel_num_(2);
    md_->occupancy_buffer_ = std::vector<double>(buffer_size, mp_->clamp_min_log_ - mp_->unknown_flag_);
    md_->occupancy_buffer_inflate_ = std::vector<char>(buffer_size, 0);

    int local_buffer_size = mp_->local_map_voxel_num_(0) * mp_->local_map_voxel_num_(1) * mp_->local_map_voxel_num_(2);
    md_->occupancy_buffer_local_ = std::vector<double>(local_buffer_size, mp_->clamp_min_log_ - mp_->unknown_flag_);
    md_->occupancy_buffer_local_inflate_ = std::vector<char>(local_buffer_size, 0);

    md_->distance_buffer_local_ = std::vector<double>(local_buffer_size, mp_->default_dist_);
    md_->distance_buffer_local_neg_ = std::vector<double>(local_buffer_size, mp_->default_dist_);

    md_->distance_buffer_neg_ = std::vector<double>(buffer_size, mp_->default_dist_);
    md_->distance_buffer_ = std::vector<double>(buffer_size, mp_->default_dist_);
    md_->count_hit_and_miss_ = std::vector<short>(buffer_size, 0);
    md_->count_hit_ = std::vector<short>(buffer_size, 0);
    md_->count_miss_ = std::vector<short>(buffer_size, 0);
    md_->flag_rayend_ = std::vector<char>(buffer_size, -1);
    md_->flag_visited_ = std::vector<char>(buffer_size, -1);
    md_->tmp_buffer1_ = std::vector<double>(buffer_size, 0);
    md_->tmp_buffer2_ = std::vector<double>(buffer_size, 0);
    md_->raycast_num_ = 0;
    md_->reset_updated_box_ = true;
    md_->update_min_ = md_->update_max_ = Eigen::Vector3d(0, 0, 0);

    // Try retrieving bounding box of map, set box to map size if not specified
    std::vector<std::string> axis = {"x", "y", "z"};
    for (int i = 0; i < 3; ++i) {
      // nh->declare_parameter("sdf_map/box_min_" + axis[i], mp_->map_min_boundary_[i]);
      // nh->declare_parameter("sdf_map/box_max_" + axis[i], mp_->map_max_boundary_[i]);
      nh->get_parameter("sdf_map/box_min_" + axis[i], mp_->box_mind_[i]);
      nh->get_parameter("sdf_map/box_max_" + axis[i], mp_->box_maxd_[i]);
    }
    posToIndex(mp_->box_mind_, mp_->box_min_);
    posToIndex(mp_->box_maxd_, mp_->box_max_);
    // Initialize ROS2 wrapper
    mr_->setMap(this);
    mr_->node_ = nh;
    mr_->init();

    caster_.reset(new RayCaster);
    caster_->setParams(mp_->resolution_, mp_->map_origin_);
    std::cerr << "sdf_map initialized" << std::endl;
  }

  void SDFMap::resetBuffer()
  {
    resetBuffer(mp_->map_min_boundary_, mp_->map_max_boundary_);
    md_->local_bound_min_ = Eigen::Vector3i::Zero();
    md_->local_bound_max_ = mp_->map_voxel_num_ - Eigen::Vector3i::Ones();
  }

  void SDFMap::resetBuffer(const Eigen::Vector3d& min_pos, const Eigen::Vector3d& max_pos)
  {
    Eigen::Vector3i min_id, max_id;
    posToIndex(min_pos, min_id);
    posToIndex(max_pos, max_id);
    boundIndex(min_id);
    boundIndex(max_id);

    for (int x = min_id(0); x <= max_id(0); ++x)
      for (int y = min_id(1); y <= max_id(1); ++y)
        for (int z = min_id(2); z <= max_id(2); ++z) {
          md_->occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
          md_->distance_buffer_[toAddress(x, y, z)] = mp_->default_dist_;
        }
  }

  void SDFMap::updateDynamicObject(const std::string& name, const geometry_msgs::msg::Pose& pose, const geometry_msgs::msg::Twist& twist)
  {
    std::lock_guard<std::mutex> lock(obs_mutex_);
    dynamic_objects_[name] = std::make_pair(pose, twist);
  }

  void SDFMap::updatePredictedBearings()
  {
    std::lock_guard<std::mutex> lock(kf_data_mutex_);
    KFData kf_data{};

    // Lock map to safely read this frame's data
    std::lock_guard<std::mutex> lock_obs(obs_mutex_);

    // STEP 1: INITIALIZE NEW FILTERS
    for (const auto& [model_name, pose_twist] : dynamic_objects_) {
      int actor_id = std::stoi(model_name.substr(6));

      if (ekf_filters_.find(actor_id) == ekf_filters_.end()) {
        double dt = mp_->time_step_;

        // -- AGGRESSIVE TUNING FOR 90-DEGREE TURNS --
        Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(5, 5);
        Q(0, 0) = 0.1; // X position noise
        Q(1, 1) = 0.1; // Y position noise
        Q(2, 2) = 5.0; // High Speed noise (Allows sudden stops/acceleration)
        Q(3, 3) = 0.5; // Yaw noise       updateESDF3d

        Q(4, 4) = 10.0; // High Yaw Rate noise (Allows instant 90-degree snap turns)

        // R Matrix (4x4) because we measure 4 things [X, Y, VX, VY]
        Eigen::MatrixXd R = Eigen::MatrixXd::Identity(4, 4) * 0.05;

        // P Matrix (5x5) Initial Uncertainty
        Eigen::MatrixXd P0 = Eigen::MatrixXd::Identity(5, 5) * 1.0;

        ekf_filters_.emplace(std::piecewise_construct,
                             std::forward_as_tuple(actor_id),
                             std::forward_as_tuple(dt, Q, R, P0));

        // Feed initial raw data to the filter
        Eigen::VectorXd x0(4);
        x0 << pose_twist.first.position.x,
          pose_twist.first.position.y,
          pose_twist.second.linear.x,
          pose_twist.second.linear.y;
        ekf_filters_.at(actor_id).init(x0);
      }
    }

    // STEP 2: TRACKING & OCCLUSIONS
    for (auto& [actor_id, ekf] : ekf_filters_) {
      std::string model_name = "actor_" + std::to_string(actor_id);

      // A. PREDICT (Coast)
      ekf.predict(mp_->time_step_);

      // B. UPDATE IF VISIBLE
      if (dynamic_objects_.find(model_name) != dynamic_objects_.end()) {
        const auto& pose_twist = dynamic_objects_.at(model_name);
        ekf.update(pose_twist.first.position.x,
                   pose_twist.first.position.y,
                   pose_twist.second.linear.x,
                   pose_twist.second.linear.y);
      }

      // Extract smoothed 5-State CTRV Vector
      Eigen::VectorXd state = ekf.getState();
      double obs_px = state(0);
      double obs_py = state(1);
      double obs_v = state(2);
      double obs_yaw = state(3);
      double obs_yawd = state(4); // Turn rate!

      // STEP 3: PREDICT FUTURE HORIZON
      std::vector<double> obs_x_coords, obs_y_coords, obs_z_coords;
      std::vector<Eigen::MatrixXd> covariance_matrices;
      covariance_matrices.reserve(mp_->KFiterations_);

      // Get starting covariance and process noise for propagation
      Eigen::MatrixXd P_pred = ekf.getCovariance();
      Eigen::MatrixXd Q = ekf.getProcessNoise();

      double current_yaw = obs_yaw; // Used for step-by-step Jacobian calculation

      for (int i = 0; i < mp_->KFiterations_; ++i) {
        double dt_step = mp_->time_step_;
        double t = (i + 1) * dt_step;
        double pred_obs_x, pred_obs_y;

        // --- STATE PREDICTION (Closed-form from t=0) ---
        if (std::fabs(obs_yawd) > 0.001) {
          pred_obs_x = obs_px + (obs_v / obs_yawd) * (std::sin(obs_yaw + obs_yawd * t) - std::sin(obs_yaw));
          pred_obs_y = obs_py + (obs_v / obs_yawd) * (std::cos(obs_yaw) - std::cos(obs_yaw + obs_yawd * t));
        } else {
          pred_obs_x = obs_px + obs_v * std::cos(obs_yaw) * t;
          pred_obs_y = obs_py + obs_v * std::sin(obs_yaw) * t;
        }

        obs_x_coords.push_back(pred_obs_x);
        obs_y_coords.push_back(pred_obs_y);
        obs_z_coords.push_back(0.5); // Fixed Z height for RViz

        // --- COVARIANCE PREDICTION (Step-by-step Recursive) ---
        Eigen::MatrixXd A = Eigen::MatrixXd::Identity(5, 5);
        if (std::fabs(obs_yawd) > 0.001) {
          A(0, 2) = (std::sin(current_yaw + obs_yawd * dt_step) - std::sin(current_yaw)) / obs_yawd;
          A(0, 3) = obs_v * (std::cos(current_yaw + obs_yawd * dt_step) - std::cos(current_yaw)) / obs_yawd;
          A(0, 4) = obs_v * dt_step * std::cos(current_yaw + obs_yawd * dt_step) / obs_yawd -
                    obs_v * (std::sin(current_yaw + obs_yawd * dt_step) - std::sin(current_yaw)) / (obs_yawd * obs_yawd);

          A(1, 2) = (std::cos(current_yaw) - std::cos(current_yaw + obs_yawd * dt_step)) / obs_yawd;
          A(1, 3) = obs_v * (std::sin(current_yaw + obs_yawd * dt_step) - std::sin(current_yaw)) / obs_yawd;
          A(1, 4) = obs_v * dt_step * std::sin(current_yaw + obs_yawd * dt_step) / obs_yawd -
                    obs_v * (std::cos(current_yaw) - std::cos(current_yaw + obs_yawd * dt_step)) / (obs_yawd * obs_yawd);
        } else {
          A(0, 2) = std::cos(current_yaw) * dt_step;
          A(0, 3) = -obs_v * std::sin(current_yaw) * dt_step;
          A(1, 2) = std::sin(current_yaw) * dt_step;
          A(1, 3) = obs_v * std::cos(current_yaw) * dt_step;
        }

        // Project covariance forward one step: P = A*P*A^T + Q
        P_pred = A * P_pred * A.transpose() + Q;
        covariance_matrices.push_back(P_pred);

        // Update yaw for the next iteration's Jacobian calculation
        current_yaw += obs_yawd * dt_step;
      }

      // Outputs the Obstacle's exact future coordinates and growing uncertainties!
      kf_data.push_back(std::make_pair(std::make_tuple(obs_x_coords, obs_y_coords, obs_z_coords), covariance_matrices));
    }

    // Clear map so occlusions are processed properly next frame
    dynamic_objects_.clear();
    predicted_kf_data_ = kf_data;
  }

  const SDFMap::KFData& SDFMap::getPredictedBearings() const
  {
    std::lock_guard<std::mutex> lock(kf_data_mutex_);
    return predicted_kf_data_;
  }

  void SDFMap::updateBearing(int actor_id, double world_bearing, const Eigen::Vector2d& drone_pos, const Eigen::Vector2d& drone_vel)
  {
    std::lock_guard<std::mutex> lock(bearing_mutex_);
    dynamic_object_bearings_[actor_id] = std::make_tuple(world_bearing, drone_pos, drone_vel);
  }

  // f_get_val and f_set_val are lambda functions
  template <typename F_get_val, typename F_set_val>
  void SDFMap::fillESDF(F_get_val f_get_val, F_set_val f_set_val, int start, int end, int dim)
  {
    std::vector<int> v(mp_->map_voxel_num_(dim));
    std::vector<double> z(mp_->map_voxel_num_(dim) + 1);

    int k = start;
    v[start] = start;
    z[start] = -std::numeric_limits<double>::max();
    z[start + 1] = std::numeric_limits<double>::max();

    for (int q = start + 1; q <= end; q++) {
      k++;
      double s;

      do {
        k--;
        s = ((f_get_val(q) + q * q) - (f_get_val(v[k]) + v[k] * v[k])) / (2 * q - 2 * v[k]);
      } while (s <= z[k]);

      k++;

      v[k] = q;
      z[k] = s;
      z[k + 1] = std::numeric_limits<double>::max();
    }

    k = start;

    for (int q = start; q <= end; q++) {
      while (z[k + 1] < q)
        k++;
      double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
      f_set_val(q, val);
    }
  }

  // this is based on the paper "Distance Transforms of Sampled Functions" by Felzenszwalb and Huttenlocher
  void SDFMap::updateESDF3d()
  {
    // local_bound_min_ and local_bound_max_ are usually just the entire map
    Eigen::Vector3i min_esdf = md_->local_bound_min_;
    Eigen::Vector3i max_esdf = md_->local_bound_max_;

    // our best guess is that optimistic_ determines whether or not to trust unexplored areas,
    // so if it's true, then unknown territory will not be treated as an obstacle, but if false,
    // then unknown territory will be accounted for during the computation of the SDF
    if (mp_->optimistic_) {
      // this loop is theoretically very inefficient since it creates 2 lambda function on each iteration
      for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
        for (int y = min_esdf[1]; y <= max_esdf[1]; y++) {
          // here fillESDF computes the SDF for a column of points (varying z, fixed x and y)
          fillESDF(
            [&](int z) {
              // the following is the only part that's different from the other branch
              bool in_inflated_obstacle = md_->occupancy_buffer_inflate_[toAddress(x, y, z)] == 1;
              return in_inflated_obstacle ? 0 : std::numeric_limits<double>::max();
            },
            [&](int z, double val) { md_->tmp_buffer1_[toAddress(x, y, z)] = val; },
            min_esdf[2],
            max_esdf[2],
            2); // 2 denotes the z-axis
        }
    } else {
      for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
        for (int y = min_esdf[1]; y <= max_esdf[1]; y++) {
          fillESDF(
            [&](int z) {
              // the following is the only part that's different from the other branch
              int adr = toAddress(x, y, z);
              bool in_inflated_obstacle = md_->occupancy_buffer_inflate_[adr] == 1;
              bool in_unknown = md_->occupancy_buffer_[adr] < mp_->clamp_min_log_ - 1e-3;
              return (in_inflated_obstacle || in_unknown ? 0 : std::numeric_limits<double>::max());
            },
            [&](int z, double val) { md_->tmp_buffer1_[toAddress(x, y, z)] = val; },
            min_esdf[2],
            max_esdf[2],
            2);
        }
    }

    // repeat the same steps, but instead loop over x and z and use the buffer
    // that was computed by the above code (i.e., tmp_buffer1_)
    for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
      for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
        fillESDF(
          [&](int y) { return md_->tmp_buffer1_[toAddress(x, y, z)]; },
          [&](int y, double val) { md_->tmp_buffer2_[toAddress(x, y, z)] = val; },
          min_esdf[1],
          max_esdf[1],
          1);

    // same steps again, but loop over y and z and use tmp_buffer2_;
    // since we have been computing the squared distance measured in terms of the side length of
    // a voxel (the resolution), we also have to square root it and multiply it by the resolution
    for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
      for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
        fillESDF(
          [&](int x) { return md_->tmp_buffer2_[toAddress(x, y, z)]; },
          [&](int x, double val) { md_->distance_buffer_[toAddress(x, y, z)] = mp_->resolution_ * std::sqrt(val); },
          min_esdf[0],
          max_esdf[0],
          0);

    // so far we have only been computing positive values;
    // if we want negative values, set signed_dist_;
    // we do it by treating the free space (everything that isn't an obstacle or unknown
    // territory) as "obstacles" and use the same method as we did for the positive distances

    // loop over x and y
    if (mp_->signed_dist_) {
      for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
        for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
          fillESDF(
            [&](int z) {
              bool safe = md_->occupancy_buffer_inflate_[toAddress(x, y, z)] == 0;
              return safe ? 0 : std::numeric_limits<double>::max();
            },
            [&](int z, double val) { md_->tmp_buffer1_[toAddress(x, y, z)] = val; },
            min_esdf[2],
            max_esdf[2],
            2);

      // loop over x and z and use tmp_buffer1_
      for (int x = min_esdf[0]; x <= max_esdf[0]; x++)
        for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
          fillESDF(
            [&](int y) { return md_->tmp_buffer1_[toAddress(x, y, z)]; },
            [&](int y, double val) { md_->tmp_buffer2_[toAddress(x, y, z)] = val; },
            min_esdf[1],
            max_esdf[1],
            1);

      // loop over y and z and use tmp_buffer2_
      for (int y = min_esdf[1]; y <= max_esdf[1]; y++)
        for (int z = min_esdf[2]; z <= max_esdf[2]; z++)
          fillESDF(
            [&](int x) { return md_->tmp_buffer2_[toAddress(x, y, z)]; },
            [&](int x, double val) { md_->distance_buffer_neg_[toAddress(x, y, z)] = mp_->resolution_ * std::sqrt(val); },
            min_esdf[0],
            max_esdf[0],
            0);

      // merge the negative distances with the positive ones
      for (int x = min_esdf(0); x <= max_esdf(0); ++x)
        for (int y = min_esdf(1); y <= max_esdf(1); ++y)
          for (int z = min_esdf(2); z <= max_esdf(2); ++z) {
            int idx = toAddress(x, y, z);
            if (md_->distance_buffer_neg_[idx] > 1e-3)
              md_->distance_buffer_[idx] += -md_->distance_buffer_neg_[idx] + mp_->resolution_;
          }
    }
  }

  void SDFMap::updateLocalESDF3d()
  {
    Eigen::Vector3i min_esdf = Eigen::Vector3i(0, 0, 0);
    Eigen::Vector3i max_esdf = mp_->local_map_voxel_num_ - Eigen::Vector3i(1, 1, 1);

    // Create a temporary inflated occupancy buffer for the local map
    std::vector<char> occupancy_buffer_local_inflate(md_->occupancy_buffer_local_.size(), 0);
    int inf_step = ceil(mp_->obstacles_inflation_ / mp_->resolution_);

    for (int x = min_esdf(0); x <= max_esdf(0); ++x) {
      for (int y = min_esdf(1); y <= max_esdf(1); ++y) {
        for (int z = min_esdf(2); z <= max_esdf(2); ++z) {
          if (md_->occupancy_buffer_local_[toLocalAddress({x, y, z})] > mp_->min_occupancy_log_) {
            for (int ix = -inf_step; ix <= inf_step; ++ix) {
              for (int iy = -inf_step; iy <= inf_step; ++iy) {
                for (int iz = -inf_step; iz <= inf_step; ++iz) {
                  Eigen::Vector3i inf_idx(x + ix, y + iy, z + iz);
                  if (inf_idx.x() >= 0 && inf_idx.x() < mp_->local_map_voxel_num_.x() &&
                      inf_idx.y() >= 0 && inf_idx.y() < mp_->local_map_voxel_num_.y() &&
                      inf_idx.z() >= 0 && inf_idx.z() < mp_->local_map_voxel_num_.z()) {
                    occupancy_buffer_local_inflate[toLocalAddress(inf_idx)] = 1;
                  }
                }
              }
            }
          }
        }
      }
    }

    // Temporary buffers for ESDF calculation, sized for the local map
    std::vector<double> tmp_buffer1(md_->occupancy_buffer_local_.size());
    std::vector<double> tmp_buffer2(md_->occupancy_buffer_local_.size());

    // Lambda functions for ESDF calculation, adapted for local map
    auto fill_local_esdf = [&](auto f_get_val, auto f_set_val, int dim) {
      std::vector<int> v(mp_->local_map_voxel_num_(dim));
      std::vector<double> z(mp_->local_map_voxel_num_(dim) + 1);
      int k = 0;
      v[0] = 0;
      z[0] = -std::numeric_limits<double>::max();
      z[1] = std::numeric_limits<double>::max();

      for (int q = 1; q < mp_->local_map_voxel_num_(dim); ++q) {
        k++;
        double s;
        do {
          k--;
          s = ((f_get_val(q) + q * q) - (f_get_val(v[k]) + v[k] * v[k])) / (2 * q - 2 * v[k]);
        } while (s <= z[k]);
        k++;
        v[k] = q;
        z[k] = s;
        z[k + 1] = std::numeric_limits<double>::max();
      }
      k = 0;
      for (int q = 0; q < mp_->local_map_voxel_num_(dim); ++q) {
        while (z[k + 1] < q)
          k++;
        double val = (q - v[k]) * (q - v[k]) + f_get_val(v[k]);
        f_set_val(q, val);
      }
    };

    for (int x = 0; x < mp_->local_map_voxel_num_(0); ++x) {
      for (int y = 0; y < mp_->local_map_voxel_num_(1); ++y) {
        fill_local_esdf(
          [&](int z) { return occupancy_buffer_local_inflate[toLocalAddress({x, y, z})] == 1 ? 0 : std::numeric_limits<double>::max(); },
          [&](int z, double val) { tmp_buffer1[toLocalAddress({x, y, z})] = val; }, 2);
      }
    }

    for (int x = 0; x < mp_->local_map_voxel_num_(0); ++x) {
      for (int z = 0; z < mp_->local_map_voxel_num_(2); ++z) {
        fill_local_esdf(
          [&](int y) { return tmp_buffer1[toLocalAddress({x, y, z})]; },
          [&](int y, double val) { tmp_buffer2[toLocalAddress({x, y, z})] = val; }, 1);
      }
    }

    // Free cells are seeded with DBL_MAX. No point inside the box can be farther than its diagonal from anything, so clamp here
    const double max_local_dist = mp_->local_map_size_.norm();

    for (int y = 0; y < mp_->local_map_voxel_num_(1); ++y) {
      for (int z = 0; z < mp_->local_map_voxel_num_(2); ++z) {
        fill_local_esdf(
          [&](int x) { return tmp_buffer2[toLocalAddress({x, y, z})]; },
          [&](int x, double val) { md_->distance_buffer_local_[toLocalAddress({x, y, z})] = std::min(mp_->resolution_ * std::sqrt(val), max_local_dist); }, 0);
      }
    }
  }

  void SDFMap::setCacheOccupancy(const int& adr, const int& occ)
  {
    // Add to update list if first visited
    if (md_->count_hit_[adr] == 0 && md_->count_miss_[adr] == 0)
      md_->cache_voxel_.push(adr);

    if (occ == 0)
      md_->count_miss_[adr] = 1;
    else if (occ == 1)
      md_->count_hit_[adr] += 1;
  }

  // Convert a global map voxel index to a local map voxel index
  bool SDFMap::globalToLocalIndex(const Eigen::Vector3i& global_idx, const Eigen::Vector3d& local_map_origin, Eigen::Vector3i& local_idx)
  {
    Eigen::Vector3d global_pos;
    indexToPos(global_idx, global_pos);

    for (int i = 0; i < 3; ++i) {
      local_idx(i) = floor((global_pos(i) - local_map_origin(i)) * mp_->resolution_inv_);
    }

    // Check if the index is within the local map bounds
    for (int i = 0; i < 3; ++i) {
      if (local_idx(i) < 0 || local_idx(i) >= mp_->local_map_voxel_num_(i)) {
        return false;
      }
    }
    return true;
  }

  // Convert a local map voxel index to its 1D address
  int SDFMap::toLocalAddress(const Eigen::Vector3i& id)
  {
    return id[0] * mp_->local_map_voxel_num_(1) * mp_->local_map_voxel_num_(2) +
           id[1] * mp_->local_map_voxel_num_(2) +
           id[2];
  }

  void SDFMap::inputPointCloud(
    const pcl::PointCloud<pcl::PointXYZ>& points, const int& point_num,
    const Eigen::Vector3d& camera_pos)
  {
    // Collect dynamic obstacle positions once per call to avoid repeated locking
    std::vector<Eigen::Vector3d> dyn_obs_pos;
    {
      std::lock_guard<std::mutex> lock(obs_mutex_);
      for (const auto& obs_pair : dynamic_objects_) {
        const auto& obs_pose = obs_pair.second.first;
        dyn_obs_pos.emplace_back(obs_pose.position.x, obs_pose.position.y, obs_pose.position.z);
      }
    }

    auto is_dynamic = [&](const Eigen::Vector3d& pt) {
      for (const auto& obs_pos : dyn_obs_pos) {
        double dist_xy = std::sqrt(std::pow(pt.x() - obs_pos.x(), 2) +
                                   std::pow(pt.y() - obs_pos.y(), 2));
        if (dist_xy <= mp_->dynamic_obstacle_radius_ &&
            pt.z() >= mp_->dynamic_obstacle_height_min_ &&
            pt.z() <= mp_->dynamic_obstacle_height_max_) {
          return true;
        }
      }
      return false;
    };

    if (point_num == 0)
      return;
    md_->raycast_num_ += 1;

    // 1. Refresh the entire local map by resetting it to UNKNOWN.
    std::fill(md_->occupancy_buffer_local_.begin(), md_->occupancy_buffer_local_.end(), mp_->clamp_min_log_ - mp_->unknown_flag_);

    // 2. Define the origin of the drone-centered local map for this frame.
    if (md_->reset_updated_box_) {
      md_->update_min_ = camera_pos;
      md_->update_max_ = camera_pos;
      md_->reset_updated_box_ = false;
    }

    Eigen::Vector3d update_min = camera_pos;
    Eigen::Vector3d update_max = camera_pos;

    // Pre-calculate the local map origin for this frame so it can be used in the point loop.
    Eigen::Vector3d local_map_origin = camera_pos - (mp_->local_map_size_ * 0.5);

    // Store local addresses of dynamic points to stamp them AFTER the global map sync
    std::vector<int> dynamic_local_addresses;
    dynamic_local_addresses.reserve(point_num);

    Eigen::Vector3d pt_w, tmp;
    Eigen::Vector3i idx;
    int vox_adr;
    double length;
    for (int i = 0; i < point_num; ++i) {
      auto& pt = points.points[i];
      pt_w << pt.x, pt.y, pt.z;

      bool is_dyn = is_dynamic(pt_w);

      if (is_dyn) {
        // Calculate local index for the raw dynamic point
        Eigen::Vector3i local_idx;
        for (int j = 0; j < 3; ++j) {
          local_idx(j) = static_cast<int>(std::floor((pt_w(j) - local_map_origin(j)) * mp_->resolution_inv_));
        }

        // Ensure the point is within the bounds of the local map
        if (local_idx(0) >= 0 && local_idx(0) < mp_->local_map_voxel_num_(0) &&
            local_idx(1) >= 0 && local_idx(1) < mp_->local_map_voxel_num_(1) &&
            local_idx(2) >= 0 && local_idx(2) < mp_->local_map_voxel_num_(2)) {

          dynamic_local_addresses.push_back(toLocalAddress(local_idx));
        }
      }

      int tmp_flag;
      // Set flag for projected point
      if (!isInMap(pt_w)) {
        // Find closest point in map and set free
        pt_w = closetPointInMap(pt_w, camera_pos);
        length = (pt_w - camera_pos).norm();
        if (length > mp_->max_ray_length_)
          pt_w = (pt_w - camera_pos) / length * mp_->max_ray_length_ + camera_pos;
        if (pt_w[2] < 0.2)
          continue;
        tmp_flag = 0;
      } else {
        length = (pt_w - camera_pos).norm();
        if (length > mp_->max_ray_length_) {
          pt_w = (pt_w - camera_pos) / length * mp_->max_ray_length_ + camera_pos;
          if (pt_w[2] < 0.2)
            continue;
          tmp_flag = 0;
        } else {
          // CRUCIAL: If dynamic, treat the endpoint as free in the global map (0).
          // If static, treat it as an occupied hit (1).
          tmp_flag = is_dyn ? 0 : 1;
        }
      }
      posToIndex(pt_w, idx);

      // Defense in depth: strictly clamp index to array bounds
      boundIndex(idx);
      vox_adr = toAddress(idx);
      setCacheOccupancy(vox_adr, tmp_flag);

      for (int k = 0; k < 3; ++k) {
        update_min[k] = std::min(update_min[k], pt_w[k]);
        update_max[k] = std::max(update_max[k], pt_w[k]);
      }
      // Raycasting between camera center and point
      if (md_->flag_rayend_[vox_adr] == md_->raycast_num_)
        continue;
      else
        md_->flag_rayend_[vox_adr] = md_->raycast_num_;

      // Raycast clears free space up to pt_w for ALL points (static and dynamic)
      caster_->input(pt_w, camera_pos);
      caster_->nextId(idx);
      while (caster_->nextId(idx)) {
        boundIndex(idx); // Safely clamp raycast steps
        setCacheOccupancy(toAddress(idx), 0);
      }
    }

    Eigen::Vector3d bound_inf(mp_->local_bound_inflate_, mp_->local_bound_inflate_, 0);
    posToIndex(update_max + bound_inf, md_->local_bound_max_);
    posToIndex(update_min - bound_inf, md_->local_bound_min_);
    boundIndex(md_->local_bound_min_);
    boundIndex(md_->local_bound_max_);
    mr_->local_updated_ = true;

    // Bounding box for subsequent updating
    for (int k = 0; k < 3; ++k) {
      md_->update_min_[k] = std::min(update_min[k], md_->update_min_[k]);
      md_->update_max_[k] = std::max(update_max[k], md_->update_max_[k]);
    }

    // 3. Update the global map, and sync it to the local map
    while (!md_->cache_voxel_.empty()) {
      int adr = md_->cache_voxel_.front();
      md_->cache_voxel_.pop();

      double log_odds_update;
      if (md_->count_hit_[adr] >= md_->count_miss_[adr]) {
        log_odds_update = mp_->prob_hit_log_;
      } else {
        log_odds_update = mp_->prob_miss_log_;
        if (md_->occupancy_buffer_[adr] > mp_->min_occupancy_log_) {
          log_odds_update *= mp_->clearing_penalty_factor_;
        }
      }

      md_->count_hit_[adr] = md_->count_miss_[adr] = 0;

      if (md_->occupancy_buffer_[adr] < mp_->clamp_min_log_ - 1e-3)
        md_->occupancy_buffer_[adr] = mp_->min_occupancy_log_;

      md_->occupancy_buffer_[adr] = std::min(
        std::max(md_->occupancy_buffer_[adr] + log_odds_update, mp_->clamp_min_log_),
        mp_->clamp_max_log_);

      Eigen::Vector3i global_idx, local_idx;
      addressToGlobalIndex(adr, global_idx);
      if (globalToLocalIndex(global_idx, local_map_origin, local_idx)) {
        md_->occupancy_buffer_local_[toLocalAddress(local_idx)] = md_->occupancy_buffer_[adr];
      }
    }

    // 4. Inject the raw dynamic points into the local map.
    // Doing this here guarantees the global map sync above doesn't overwrite them.
    for (int adr : dynamic_local_addresses) {
      md_->occupancy_buffer_local_[adr] = mp_->clamp_max_log_;
    }

    // 5. Update the local ESDF based on the new local occupancy grid.
    updateLocalESDF3d();
    // 6. Seed guaranteed-free space at the drone's footprint (gated; 0 = off).
    clearFootprint(camera_pos);
  }

  // void SDFMap::inputPointCloud(
  //   const pcl::PointCloud<pcl::PointXYZ>& points, const int& point_num,
  //   const Eigen::Vector3d& camera_pos)
  // {
  //   if (point_num == 0)
  //     return;
  //   md_->raycast_num_ += 1;

  //   // 1. Refresh the entire local map by resetting it to UNKNOWN.
  //   std::fill(md_->occupancy_buffer_local_.begin(), md_->occupancy_buffer_local_.end(), mp_->clamp_min_log_ - mp_->unknown_flag_);
  //   // 2. Define the origin of the drone-centered local map for this frame.
  //   if (md_->reset_updated_box_) {
  //     md_->update_min_ = camera_pos;
  //     md_->update_max_ = camera_pos;
  //     md_->reset_updated_box_ = false;
  //   }

  //   Eigen::Vector3d update_min = camera_pos;
  //   Eigen::Vector3d update_max = camera_pos;

  //   Eigen::Vector3d pt_w, tmp;
  //   Eigen::Vector3i idx;
  //   int vox_adr;
  //   double length;
  //   for (int i = 0; i < point_num; ++i) {
  //     auto& pt = points.points[i];
  //     pt_w << pt.x, pt.y, pt.z;
  //     int tmp_flag;
  //     // Set flag for projected point
  //     if (!isInMap(pt_w)) {
  //       // Find closest point in map and set free
  //       pt_w = closetPointInMap(pt_w, camera_pos);
  //       length = (pt_w - camera_pos).norm();
  //       if (length > mp_->max_ray_length_)
  //         pt_w = (pt_w - camera_pos) / length * mp_->max_ray_length_ + camera_pos;
  //       if (pt_w[2] < 0.2)
  //         continue;
  //       tmp_flag = 0;
  //     } else {
  //       length = (pt_w - camera_pos).norm();
  //       if (length > mp_->max_ray_length_) {
  //         pt_w = (pt_w - camera_pos) / length * mp_->max_ray_length_ + camera_pos;
  //         if (pt_w[2] < 0.2)
  //           continue;
  //         tmp_flag = 0;
  //       } else
  //         tmp_flag = 1;
  //     }
  //     posToIndex(pt_w, idx);

  //     // Defense in depth: strictly clamp index to array bounds
  //     boundIndex(idx);
  //     vox_adr = toAddress(idx);
  //     setCacheOccupancy(vox_adr, tmp_flag);

  //     for (int k = 0; k < 3; ++k) {
  //       update_min[k] = std::min(update_min[k], pt_w[k]);
  //       update_max[k] = std::max(update_max[k], pt_w[k]);
  //     }
  //     // Raycasting between camera center and point
  //     if (md_->flag_rayend_[vox_adr] == md_->raycast_num_)
  //       continue;
  //     else
  //       md_->flag_rayend_[vox_adr] = md_->raycast_num_;

  //     caster_->input(pt_w, camera_pos);
  //     caster_->nextId(idx);
  //     while (caster_->nextId(idx)) {
  //       boundIndex(idx); // Safely clamp raycast steps
  //       setCacheOccupancy(toAddress(idx), 0);
  //     }
  //   }

  //   Eigen::Vector3d bound_inf(mp_->local_bound_inflate_, mp_->local_bound_inflate_, 0);
  //   posToIndex(update_max + bound_inf, md_->local_bound_max_);
  //   posToIndex(update_min - bound_inf, md_->local_bound_min_);
  //   boundIndex(md_->local_bound_min_);
  //   boundIndex(md_->local_bound_max_);
  //   mr_->local_updated_ = true;

  //   // Bounding box for subsequent updating
  //   for (int k = 0; k < 3; ++k) {
  //     md_->update_min_[k] = std::min(update_min[k], md_->update_min_[k]);
  //     md_->update_max_[k] = std::max(update_max[k], md_->update_max_[k]);
  //   }

  //   // Pre-calculate the local map origin for this frame.
  //   Eigen::Vector3d local_map_origin = camera_pos - (mp_->local_map_size_ * 0.5);

  //   while (!md_->cache_voxel_.empty()) {
  //     int adr = md_->cache_voxel_.front();
  //     md_->cache_voxel_.pop();

  //     // Re-introduce aggressive clearing for dynamic obstacles by adding a penalty
  //     // to misses on currently occupied voxels. This is now a tunable parameter.
  //     double log_odds_update;
  //     if (md_->count_hit_[adr] >= md_->count_miss_[adr]) {
  //       log_odds_update = mp_->prob_hit_log_;
  //     } else {
  //       log_odds_update = mp_->prob_miss_log_;
  //       // If a ray traverses an occupied voxel, multiply the penalty to clear it faster.
  //       if (md_->occupancy_buffer_[adr] > mp_->min_occupancy_log_) {
  //         log_odds_update *= mp_->clearing_penalty_factor_;
  //       }
  //     }

  //     md_->count_hit_[adr] = md_->count_miss_[adr] = 0;

  //     // Restore instant-occupancy for faster static obstacle detection.
  //     // This was previously modified to filter dynamic obstacles by starting from a
  //     // neutral probability, which introduced latency.
  //     if (md_->occupancy_buffer_[adr] < mp_->clamp_min_log_ - 1e-3)
  //       md_->occupancy_buffer_[adr] = mp_->min_occupancy_log_;

  //     // ensure the occupancy_buffer is always smaller than clamp_max_log_ and larger than clamp_min_log_
  //     md_->occupancy_buffer_[adr] = std::min(
  //       std::max(md_->occupancy_buffer_[adr] + log_odds_update, mp_->clamp_min_log_),
  //       mp_->clamp_max_log_);

  //     // 3. Update the local map buffer using an efficient, transformed index.
  //     Eigen::Vector3i global_idx, local_idx;
  //     addressToGlobalIndex(adr, global_idx);
  //     if (globalToLocalIndex(global_idx, local_map_origin, local_idx)) md_->occupancy_buffer_local_[toLocalAddress(local_idx)] = md_->occupancy_buffer_[adr];
  //   }

  //   // 4. Update the local ESDF based on the new local occupancy grid.
  //   updateLocalESDF3d();

  //   // seed guaranteed-free space at the drone's footprint (gated; 0 = off).
  //   clearFootprint(camera_pos);
  // }

  // Seed FREE space at the drone's own footprint. Only UNKNOWN voxels are touched, so real observed obstacles/free are never overwritten. Disabled when the radius <= 0, leaving the original behavior unchanged for other drones.
  void SDFMap::clearFootprint(const Eigen::Vector3d& center)
  {
    const double r = mp_->footprint_clear_radius_;
    if (r <= 0.0)
      return;

    Eigen::Vector3d rvec(r, r, r);
    Eigen::Vector3i lo, hi;
    posToIndex(center - rvec, lo);
    posToIndex(center + rvec, hi);
    boundIndex(lo);
    boundIndex(hi);

    const double r2 = r * r;
    Eigen::Vector3d vox;
    Eigen::Vector3i id;
    for (id[0] = lo[0]; id[0] <= hi[0]; ++id[0])
      for (id[1] = lo[1]; id[1] <= hi[1]; ++id[1])
        for (id[2] = lo[2]; id[2] <= hi[2]; ++id[2]) {
          const int adr = toAddress(id);
          // occupancy_buffer_ log-odds states: UNKNOWN = below clamp_min_log_ (sentinel); FREE = [clamp_min_log_, min_occupancy_log_]; OCCUPIED = above min_occupancy_log_ (up to clamp_max_log_ ceiling).
          const bool is_unknown = md_->occupancy_buffer_[adr] < mp_->clamp_min_log_ - 1e-3;
          if (!is_unknown)
            continue;
          indexToPos(id, vox);
          if ((vox - center).squaredNorm() > r2)
            continue;
          md_->occupancy_buffer_[adr] = mp_->clamp_min_log_; // mark known FREE
        }
  }

  Eigen::Vector3d
  SDFMap::closetPointInMap(const Eigen::Vector3d& pt, const Eigen::Vector3d& camera_pt)
  {
    Eigen::Vector3d diff = pt - camera_pt;
    Eigen::Vector3d max_tc = mp_->map_max_boundary_ - camera_pt;
    Eigen::Vector3d min_tc = mp_->map_min_boundary_ - camera_pt;
    double min_t = 1000000;
    for (int i = 0; i < 3; ++i) {
      if (fabs(diff[i]) > 0) {
        double t1 = max_tc[i] / diff[i];
        if (t1 > 0 && t1 < min_t)
          min_t = t1;
        double t2 = min_tc[i] / diff[i];
        if (t2 > 0 && t2 < min_t)
          min_t = t2;
      }
    }
    // Convert the 1mm step-back into parametric space safely based on actual length
    double step_back = 1e-3 / diff.norm();
    double t = min_t > step_back ? min_t - step_back : 0.0;
    return camera_pt + t * diff;
  }

  void SDFMap::clearAndInflateLocalMap()
  {
    int inf_step = ceil(mp_->obstacles_inflation_ / mp_->resolution_);
    std::vector<Eigen::Vector3i> inf_pts(pow(2 * inf_step + 1, 3));

    for (int x = md_->local_bound_min_(0); x <= md_->local_bound_max_(0); ++x)
      for (int y = md_->local_bound_min_(1); y <= md_->local_bound_max_(1); ++y)
        for (int z = md_->local_bound_min_(2); z <= md_->local_bound_max_(2); ++z) {
          md_->occupancy_buffer_inflate_[toAddress(x, y, z)] = 0;
        }

    // inflate newest occupied cells
    for (int x = md_->local_bound_min_(0); x <= md_->local_bound_max_(0); ++x)
      for (int y = md_->local_bound_min_(1); y <= md_->local_bound_max_(1); ++y)
        for (int z = md_->local_bound_min_(2); z <= md_->local_bound_max_(2); ++z) {
          int id1 = toAddress(x, y, z);
          if (md_->occupancy_buffer_[id1] > mp_->min_occupancy_log_) {
            inflatePoint(Eigen::Vector3i(x, y, z), inf_step, inf_pts);

            for (auto inf_pt : inf_pts) {
              int idx_inf = toAddress(inf_pt);
              if (idx_inf >= 0 &&
                  idx_inf <
                    mp_->map_voxel_num_(0) * mp_->map_voxel_num_(1) * mp_->map_voxel_num_(2)) {
                md_->occupancy_buffer_inflate_[idx_inf] = 1;
              }
            }
          }
        }

    // add virtual ceiling to limit flight height
    if (mp_->virtual_ceil_height_ > -0.5) {
      int ceil_id = floor((mp_->virtual_ceil_height_ - mp_->map_origin_(2)) * mp_->resolution_inv_);
      for (int x = md_->local_bound_min_(0); x <= md_->local_bound_max_(0); ++x)
        for (int y = md_->local_bound_min_(1); y <= md_->local_bound_max_(1); ++y) {
          md_->occupancy_buffer_[toAddress(x, y, ceil_id)] = mp_->clamp_max_log_;
        }
    }
  }

  double SDFMap::getResolution()
  {
    return mp_->resolution_;
  }

  int SDFMap::getVoxelNum()
  {
    return mp_->map_voxel_num_[0] * mp_->map_voxel_num_[1] * mp_->map_voxel_num_[2];
  }

  void SDFMap::getRegion(Eigen::Vector3d& ori, Eigen::Vector3d& size)
  {
    ori = mp_->map_origin_, size = mp_->map_size_;
  }

  Eigen::Vector3d SDFMap::getCameraPos() const
  {
    return mr_->camera_pos_;
  }

  void SDFMap::getBox(Eigen::Vector3d& bmin, Eigen::Vector3d& bmax)
  {
    bmin = mp_->box_mind_;
    bmax = mp_->box_maxd_;
  }

  void SDFMap::getUpdatedBox(Eigen::Vector3d& bmin, Eigen::Vector3d& bmax, bool reset)
  {
    bmin = md_->update_min_;
    bmax = md_->update_max_;
    if (reset)
      md_->reset_updated_box_ = true;
  }

  double SDFMap::getDistWithGrad(const Eigen::Vector3d& pos, Eigen::Vector3d& grad)
  {
    if (!isInMap(pos)) {
      grad.setZero();
      return 0;
    }

    /* trilinear interpolation */
    Eigen::Vector3d pos_m = pos - 0.5 * mp_->resolution_ * Eigen::Vector3d::Ones();
    Eigen::Vector3i idx;
    posToIndex(pos_m, idx);
    Eigen::Vector3d idx_pos, diff;
    indexToPos(idx, idx_pos);
    diff = (pos - idx_pos) * mp_->resolution_inv_;

    double values[2][2][2];
    for (int x = 0; x < 2; x++)
      for (int y = 0; y < 2; y++)
        for (int z = 0; z < 2; z++) {
          Eigen::Vector3i current_idx = idx + Eigen::Vector3i(x, y, z);
          values[x][y][z] = getDistance(current_idx);
        }

    double v00 = (1 - diff[0]) * values[0][0][0] + diff[0] * values[1][0][0];
    double v01 = (1 - diff[0]) * values[0][0][1] + diff[0] * values[1][0][1];
    double v10 = (1 - diff[0]) * values[0][1][0] + diff[0] * values[1][1][0];
    double v11 = (1 - diff[0]) * values[0][1][1] + diff[0] * values[1][1][1];
    double v0 = (1 - diff[1]) * v00 + diff[1] * v10;
    double v1 = (1 - diff[1]) * v01 + diff[1] * v11;
    double dist = (1 - diff[2]) * v0 + diff[2] * v1;

    // RCLCPP_INFO(nh_->get_logger(), "time: %ld, sdf_map getDistWithGrad(): dist: %.3f, at: (%.3f, %.3f, %.3f)",
    //             std::chrono::duration_cast<std::chrono::milliseconds>(
    //               std::chrono::system_clock::now().time_since_epoch())
    //               .count(),
    //             dist, pos[0], pos[1], pos[2]);

    // // !!!
    // Eigen::Vector3d pos_temp = Eigen::Vector3d::Zero();
    // pos_temp[2] = 0.5;
    // double dist_temp = getDistance(pos_temp);
    // RCLCPP_INFO(nh_->get_logger(), "time: %ld, sdf_map getDistWithGrad(): dist: %.3f, at: (%.3f, %.3f, %.3f)",
    //             std::chrono::duration_cast<std::chrono::milliseconds>(
    //               std::chrono::system_clock::now().time_since_epoch())
    //               .count(),
    //             dist_temp, pos_temp[0], pos_temp[1], pos_temp[2]);

    grad[2] = (v1 - v0) * mp_->resolution_inv_;
    grad[1] = ((1 - diff[2]) * (v10 - v00) + diff[2] * (v11 - v01)) * mp_->resolution_inv_;
    grad[0] = (1 - diff[2]) * (1 - diff[1]) * (values[1][0][0] - values[0][0][0]);
    grad[0] += (1 - diff[2]) * diff[1] * (values[1][1][0] - values[0][1][0]);
    grad[0] += diff[2] * (1 - diff[1]) * (values[1][0][1] - values[0][0][1]);
    grad[0] += diff[2] * diff[1] * (values[1][1][1] - values[0][1][1]);
    grad[0] *= mp_->resolution_inv_;

    return dist;
  }
} // namespace fast_planner
// SDFMap
