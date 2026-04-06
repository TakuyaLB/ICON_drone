#include "controller_manager.h"
#include <atomic>
#include <chrono>
#include <iomanip>
#include <mutex>
#include <thread>

namespace ctrl_manager
{
  ControllerManager::ControllerManager(std::shared_ptr<rclcpp::Node> node, const utilities::AllParams& params)
  : node_(node),
    next_pos_and_yaw_(Eigen::VectorXd::Zero(params.sys_params.equilib_dim)),
    current_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    current_status_(ctrl_manager::INIT),
    ref_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    ctrl_cmd_(Eigen::VectorXd::Zero(params.sys_params.ctrl_input_dim)),
    ctrl_freq_(params.tunning_params.ctrl_freq),
    map_update_freq_(params.tunning_params.map_update_freq),
    timeout_threshold_(static_cast<int>(params.tunning_params.MPC_max_time * 1000)),
    tolerance_(params.tunning_params.target_reached_tolerance),
    print_time_flag_(params.tunning_params.print_time_flag),
    MPC_safety_margin_after_init(params.tunning_params.MPC_safety_margin),
    row_format_(3, Eigen::DontAlignCols, ",", ",", "", "", "(", ")")
  {
    node_->set_parameter(rclcpp::Parameter("use_sim_time", true));
    actor_trajectory_ptr_ = std::make_shared<ActorTrajectory>();
    topic_manager_ptr_ = std::make_shared<TopicManager>(node);

    RCLCPP_INFO_NODE("Topic manager instantiated");
    service_manager_ptr_ = std::make_shared<ServiceManager>(node, params);
    RCLCPP_INFO_NODE("Service manager instantiated");
    voxel_map_ptr_ = std::make_shared<VoxelMap>(node->get_logger(), params.tunning_params);
    map_visual_ptr_ = std::make_shared<MapVisual>(node, voxel_map_ptr_);
    service_manager_ptr_->updateMapParam(voxel_map_ptr_);
    service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
    RCLCPP_INFO_NODE("Voxel map and Map visualization instantiated");
    path_planner_ptr_ = std::make_shared<PathPlanner>(params, voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Path planner instantiated");
    sfc_ptr_ = std::make_shared<SafeFlightCorridor>(params, voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Safe flight corridor instantiated");
    controller_ptr_ = std::make_shared<Controller>(params, voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Controller instantiated");
    governor_ptr_ = std::make_shared<Governor>(params, voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Governor instantiated");

    local_path_.push_back(Eigen::Vector3d::Zero());
    prior_local_path_ = local_path_;
    ref_state_hover_ = Eigen::VectorXd::Zero(params.sys_params.state_dim);

    dyna_obstacles_.clear();
    square_path_.clear();
    square_path_ = {
      // Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(M_PI, M_PI)),
      // Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(M_PI + 2 * M_PI / 3, M_PI)),
      // Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(M_PI / 3, M_PI + 2 * M_PI / 3)),
      // Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(M_PI, M_PI / 3)),

      Eigen::Vector4d(4.0, 0.0, 1.0, 0),
      Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(2 * M_PI / 3, 0)),
      Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(4 * M_PI / 3, 2 * M_PI / 3)),
      Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(6 * M_PI / 3, 4 * M_PI / 3)),
      Eigen::Vector4d(4.0, 0.0, 1.0, wrapTargetYaw(M_PI, 6 * M_PI / 3)),

      Eigen::Vector4d(-4.0, 0.0, 1.0, 0),
      Eigen::Vector4d(-4.0, 0.0, 1.0, wrapTargetYaw(2 * M_PI / 3, 0)),
      Eigen::Vector4d(-4.0, 0.0, 1.0, wrapTargetYaw(4 * M_PI / 3, 2 * M_PI / 3)),
      Eigen::Vector4d(-4.0, 0.0, 1.0, wrapTargetYaw(6 * M_PI / 3, 4 * M_PI / 3)),
      Eigen::Vector4d(-4.0, 0.0, 1.0, wrapTargetYaw(0, 6 * M_PI / 3)),

      Eigen::Vector4d(0.0, 4.0, 1.0, -M_PI / 2),
      Eigen::Vector4d(0.0, 4.0, 1.0, wrapTargetYaw(-M_PI / 2 + 2 * M_PI / 3, -M_PI / 2)),
      Eigen::Vector4d(0.0, 4.0, 1.0, wrapTargetYaw(-M_PI / 2 + 4 * M_PI / 3, -M_PI / 2 + 2 * M_PI / 3)),
      Eigen::Vector4d(0.0, 4.0, 1.0, wrapTargetYaw(-M_PI / 2 + 6 * M_PI / 3, -M_PI / 2 + 4 * M_PI / 3)),

      Eigen::Vector4d(0.0, -4.0, 1.0, M_PI / 2),
      Eigen::Vector4d(0.0, -4.0, 1.0, wrapTargetYaw(M_PI / 2 + 2 * M_PI / 3, M_PI / 2)),
      Eigen::Vector4d(0.0, -4.0, 1.0, wrapTargetYaw(M_PI / 2 + 4 * M_PI / 3, M_PI / 2 + 2 * M_PI / 3)),
      Eigen::Vector4d(0.0, -4.0, 1.0, wrapTargetYaw(M_PI / 2 + 6 * M_PI / 3, M_PI / 2 + 4 * M_PI / 3))};
  }

  void ControllerManager::start()
  {
    running_flag_ = true;
    map_thread_ = std::thread(&ControllerManager::startMapUpdateLoop, this);
    ctrl_thread_ = std::thread(&ControllerManager::startControlLoop, this);
  }

  void ControllerManager::stop()
  {
    running_flag_ = false;
    if (ctrl_thread_.joinable()) ctrl_thread_.join();
    if (map_thread_.joinable()) map_thread_.join();
  }

  void ControllerManager::startControlLoop()
  {
    RCLCPP_INFO_NODE("[FSM] Started at %.1fHz", ctrl_freq_);
    rclcpp::Rate rate(ctrl_freq_);
    map_flag_ = service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);

    while (running_flag_ && rclcpp::ok()) {
      auto loop_start = std::chrono::steady_clock::now();
      current_state_ = topic_manager_ptr_->getOdom();
      current_state_(8) = normalizeYaw(current_state_(8));

      if (topic_manager_ptr_->getNewTargetFlag())
        current_status_ = ctrl_manager::NEW_TARGET;

      switch (current_status_.load()) {
      case ctrl_manager::INIT:
        handleInitState();
        break;
      case ctrl_manager::NEW_TARGET:
        handleNewTargetState();
        break;
      case ctrl_manager::EXECUTING:
        handleExecutingState();
        break;
      case ctrl_manager::SAFETY_HOVERING:
        handleSafetyHoveringState();
        break;
      case ctrl_manager::LANDING:
        handleLandingState();
        break;
      default:
        break;
      }

      // Check if map is valid
      if (map_flag_) {
        prior_planner_flag_ = true;
      } else {
        RCLCPP_WARN_NODE("[FSM] No valid map, hover at current position");
        if (prior_planner_flag_) {
          ref_state_hover_ << current_state_(0),
            current_state_(1),
            current_state_(2),
            0.0, 0.0, 0.0,
            0.0, 0.0, current_state_(8);
          prior_planner_flag_ = false;
        }
        hover(ref_state_hover_);
        rate.sleep();
        continue;
      }

      const auto start_timer = std::chrono::steady_clock::now();

      // compute local path (choose getAstarPath or getPotentialFieldPath)
      local_planner_flag_ = path_planner_ptr_->getAstarPath(current_state_.head<3>(), next_pos_and_yaw_.head<3>(), local_path_, dyna_obstacles_);
      if (local_planner_flag_) {
        prior_planner_flag_ = true;
        prior_local_path_ = local_path_;
        prior_s_ = 0.0;
        if (current_status_ != ctrl_manager::INIT) {
          // if (sfc_ptr_->getSFC(sfc_polys_, local_path_)) {
          // } else {
          //   sfc_polys_.clear();
          // }
        }
      } else {
        if (current_status_ != ctrl_manager::INIT) {
          // first time planner fails
          if (prior_planner_flag_) {
            local_path_.clear();
            local_path_.push_back(current_state_.head<3>());
            prior_local_path_ = local_path_;
            prior_planner_flag_ = false;
          }
          local_path_ = prior_local_path_;
          sfc_polys_.clear();
          RCLCPP_WARN_NODE("Local path planning failed at %.1f, %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(8));
        }
      }

      // visualizeSFC(sfc_polys_);

      // path9d_ = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3)); // add yaw to path by interpolation
      path9d_ = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3)); // !!! add yaw to path using the target yaw
      path_planning_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_timer).count() * 1000.0;

      // compute the next auxiliary target reference
      std::tie(s_, ref_state_) = governor_ptr_->getGovernorRef(path9d_, current_state_, prior_s_, dyna_obstacles_);
      governor_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_timer).count() * 1000.0 - path_planning_timer_;

      // MPC to get control command
      if (current_status_ == ctrl_manager::NEW_TARGET) {
        MPC_safety_margin_ = MPC_safety_margin_after_init; // larger safety margin after initialization
      }
      std::tie(ctrl_cmd_, predicted_poses_, MPC_flag_) = controller_ptr_->getMPCCommand(current_state_, ref_state_, MPC_safety_margin_);
      controller_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_timer).count() * 1000.0 - path_planning_timer_ - governor_timer_;
      if (MPC_flag_) {
        prior_controller_flag_ = true;
      } else {
        if (prior_controller_flag_ && current_status_ != ctrl_manager::INIT) {
          // ref_state_hover_ << current_state_(0),
          //   current_state_(1),
          //   current_state_(2),
          //   0.0, 0.0, 0.0,
          //   0.0, 0.0, current_state_(8);
          ref_state_hover_ << ref_state_;
          prior_controller_flag_ = false;
        }
        hover(ref_state_hover_);
        prior_s_ = 0.0;
        if (current_status_ != ctrl_manager::INIT) {
          checkOccupancy(current_state_, "Current state");
          checkOccupancy(next_pos_and_yaw_, "Next target");
          checkCollision();
          RCLCPP_WARN_NODE("MPC failed at %.1f, %.1f, %.1f, %.1f, hover at %.1f, %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(8), ref_state_hover_(0), ref_state_hover_(1), ref_state_hover_(2), ref_state_hover_(8));
        }
      }

      topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
      plotTraj();
      checkLoopTiming(loop_start, ctrl_freq_);
      rate.sleep();
    }

    RCLCPP_INFO_NODE("[FSM] Stopped");
  }

  void ControllerManager::startMapUpdateLoop()
  {
    RCLCPP_INFO_NODE("[Map update thread] Started at %.1fHz", map_update_freq_);
    rclcpp::Rate rate(map_update_freq_);
    while (running_flag_ && rclcpp::ok()) {
      auto loop_start = std::chrono::steady_clock::now();
      map_flag_ = service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
      if (service_manager_ptr_->hasNewMap(last_used_map_version_)) {
        last_used_map_version_ = service_manager_ptr_->currentVersion();
      }
      // Get poses of moving obstacles (based on calculation)
      if (actor_trajectory_ptr_->anyActiveActor()) {
        dyna_obstacles_ = actor_trajectory_ptr_->getCurrentPositions(node_->now().seconds());
        voxel_map_ptr_->updateMovingObstacles(dyna_obstacles_);
      }
      checkLoopTiming(loop_start, map_update_freq_);
      rate.sleep();
    }
    RCLCPP_INFO_NODE("[Map update thread] Stopped");
  }

  bool ControllerManager::handleNewTargetState()
  {
    // // ---------TODO!!! Temp for testing, make the drone fly in a square path--------------
    // if ((current_state_.head(3) - square_path_[current_index_].head(3)).norm() < tolerance_ &&
    //     std::abs(normalizeYaw(current_state_(8) - square_path_[current_index_](3))) < tolerance_) {
    //   current_index_ = (current_index_ + 1) % square_path_.size();
    // }
    // next_pos_and_yaw_ = square_path_[current_index_];
    // topic_manager_ptr_->setNewTargetFlag(false);
    // return true;
    // // ------------------------------------------------------------------------------------

    next_pos_and_yaw_ = topic_manager_ptr_->getNewTarget();
    next_pos_and_yaw_(3) = normalizeYaw(next_pos_and_yaw_(3));
    next_pos_and_yaw_(3) = wrapTargetYaw(next_pos_and_yaw_(3), current_state_(8));
    checkInsideMap(next_pos_and_yaw_.head<3>());
    bool global_planner_flag = true; // TODO add global planner later
    if (global_planner_flag) {
      topic_manager_ptr_->setNewTargetFlag(false);
      return true;
    }
    return false;
  }

  void ControllerManager::handleInitState()
  {
    // initial rotation
    if (count_init_rotation_ < 7) {
      double target_yaw = 2 * M_PI / 6 * static_cast<double>(count_init_rotation_);
      target_yaw = wrapTargetYaw(target_yaw, current_state_(8));
      next_pos_and_yaw_ = Eigen::Vector4d(0.0, 0.0, 1.0, target_yaw);
      ref_state_hover_ = next_pos_and_yaw_;
      if (
        (abs(normalizeYaw(current_state_(8) - next_pos_and_yaw_(3))) + (current_state_.head<3>() - next_pos_and_yaw_.head<3>()).norm()) < 0.1) {
        count_init_rotation_++;
      }
    } else {
      // move forward into free space after init rotation
      next_pos_and_yaw_ = Eigen::Vector4d(0.5, 0.0, 1.0, 0.0);
      ref_state_hover_ = next_pos_and_yaw_;
    }

    local_path_.clear();
    local_path_.push_back(next_pos_and_yaw_.head<3>());
    prior_local_path_ = local_path_;
    path9d_ = pathTo9D(local_path_, next_pos_and_yaw_(3), next_pos_and_yaw_(3));
    local_planner_flag_ = true;
  }

  void ControllerManager::handleExecutingState() {}
  void ControllerManager::handleSafetyHoveringState() {}
  void ControllerManager::handleLandingState() {}

  void ControllerManager::hover(const Eigen::VectorXd& ref_state_hover)
  {
    ctrl_cmd_ = controller_ptr_->getLQRCommand(current_state_, ref_state_hover);
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
  }

  bool ControllerManager::checkInsideMap(Eigen::Vector3d pos)
  {
    Eigen::Vector3i idx;
    voxel_map_ptr_->posToIndex(pos, idx);
    if (!voxel_map_ptr_->isInMap(idx)) {
      RCLCPP_WARN_NODE("outside map pos: (%.2f, %.2f, %.2f), idx: [%d, %d, %d]", pos(0), pos(1), pos(2), idx(0), idx(1), idx(2));
      return false;
    }
    return true;
  }

  double ControllerManager::normalizeYaw(double yaw)
  {
    while (yaw < -M_PI)
      yaw += 2 * M_PI;
    while (yaw > M_PI)
      yaw -= 2 * M_PI;
    return yaw;
  }

  double ControllerManager::wrapTargetYaw(double target_yaw, double current_yaw)
  {
    double diff = target_yaw - current_yaw;
    diff = normalizeYaw(diff); // ensures shortest rotation
    return current_yaw + diff; // equivalent yaw, nearest to current
  }

  void ControllerManager::checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start, double control_freq)
  {
    // if (print_time_flag_) {
    //   RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[FSM] Timing: path planning %.3fms, governor %.3fms, controller %.3fms",
    //                        path_planning_timer_,
    //                        governor_timer_,
    //                        controller_timer_);
    // }

    if (path_planning_timer_ > timeout_threshold_ || governor_timer_ > timeout_threshold_ || controller_timer_ > timeout_threshold_) {
      RCLCPP_WARN_NODE("OVERRUN: path planning %.3fms, governor %.3fms, controller %.3fms",
                       path_planning_timer_,
                       governor_timer_,
                       controller_timer_);
    }
    const double period_s = 1.0 / control_freq;
    const auto loop_end = std::chrono::steady_clock::now();
    const double loop_time_s = std::chrono::duration<double>(loop_end - loop_start).count();
    const double utilization = loop_time_s / period_s;

    if (utilization >= 1.0) {
      RCLCPP_WARN_NODE("OVERRUN, took %.3fms (period %.3fms)", loop_time_s * 1000.0, period_s * 1000.0);
    } else {
      // RCLCPP_WARN_NODE("Loop OK, took %.3fms (period %.3fms, %.1f%%)", loop_time_s * 1000.0, period_s * 1000.0, utilization * 100.0);
    }
  }

  void ControllerManager::printCurrentTime()
  {
    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S") << '.' << std::setfill('0') << std::setw(3) << ms.count();
    RCLCPP_INFO_NODE("[FSM] now: %s", ss.str().c_str());
  }

  std::vector<Eigen::VectorXd> ControllerManager::pathTo9D(
    const std::vector<Eigen::Vector3d>& path,
    const double yaw_start,
    const double yaw_target)
  {
    std::vector<Eigen::VectorXd> path9d;
    if (path.empty()) return path9d;

    size_t N = path.size();
    path9d.reserve(N);

    double delta_yaw = yaw_target - yaw_start;

    for (size_t i = 0; i < N; ++i) {
      double t = (N == 1) ? 0.0 : static_cast<double>(i) / (N - 1);
      double yaw_i = yaw_start + t * delta_yaw;

      Eigen::VectorXd wp(9);
      wp << path[i].x(), path[i].y(), path[i].z(),
        0.0, 0.0, 0.0,   // velocities
        0.0, 0.0, yaw_i; // roll, pitch, yaw
      path9d.push_back(wp);
    }

    return path9d;
  }

  void ControllerManager::plotTraj()
  {
    std::vector<Eigen::Vector4d> agent_vec;
    Eigen::Vector4d current_state_4d;
    current_state_4d << current_state_.head<3>(), current_state_(8);
    agent_vec.push_back(current_state_4d);
    topic_manager_ptr_->displayTrajWithColor(agent_vec, 0.20, Eigen::Vector4d(1, 0, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_AGENT));

    std::vector<Eigen::Vector4d> local_path_vec;
    for (const auto& pos : path9d_) {
      Eigen::Vector4d pos_4d;
      pos_4d << pos.head<3>(), pos(8);
      local_path_vec.push_back(pos_4d);
    }

    travelled_traj_.push_back(current_state_4d);
    topic_manager_ptr_->displayTrajWithColor(travelled_traj_, 0.05, Eigen::Vector4d(0, 0, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_TRAVELLED_TRAJ));

    topic_manager_ptr_->displayTrajWithColor(local_path_vec, 0.05, Eigen::Vector4d(1, 1, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_PLANNED_PATH));

    std::vector<Eigen::Vector4d> next_pos_and_yaw_vec;
    next_pos_and_yaw_vec.push_back(next_pos_and_yaw_);
    topic_manager_ptr_->displayTrajWithColor(next_pos_and_yaw_vec, 0.20, Eigen::Vector4d(0, 1, 0, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_NEXT_POS_AND_YAW));

    topic_manager_ptr_->displayTrajWithColor(predicted_poses_, 0.05, Eigen::Vector4d(1, 1, 0, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_PREDICTED_POSES));

    std::vector<Eigen::Vector4d> auxi_ref_vec;
    Eigen::Vector4d ref_state_4d;
    ref_state_4d << ref_state_.head<3>(), ref_state_(8);
    auxi_ref_vec.push_back(ref_state_4d);
    topic_manager_ptr_->displayTrajWithColor(auxi_ref_vec, 0.20, Eigen::Vector4d(0.5, 0.5, 0.5, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_AUXI_REF));
  }

  void ControllerManager::checkOccupancy(const Eigen::VectorXd& position, const std::string& caller)
  {
    Eigen::Vector3d pos_3d = position.head<3>();
    int occ = voxel_map_ptr_->getOccupancy(pos_3d);
    if (occ == 0) {
      RCLCPP_WARN_NODE("Unknown %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
    } else if (occ == 2) {
      RCLCPP_WARN_NODE("Occupied %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
    }

    int occ_inflated = voxel_map_ptr_->getInflateOccupancy(pos_3d);
    if (occ_inflated == -1) {
      RCLCPP_WARN_NODE("Not in map %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
    } else if (occ_inflated == 1) {
      RCLCPP_WARN_NODE("Inflated Occupied %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
    }

    double dist = voxel_map_ptr_->getDistance(pos_3d);
    if (dist <= MPC_safety_margin_after_init + 1e-2) {
      RCLCPP_WARN_NODE("dist to obs for %s [%.1f, %.1f, %.1f] is %.1f!", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z(), dist);
    }
  }

  void ControllerManager::checkCollision()
  {
    for (const auto& obs : dyna_obstacles_) {
      Eigen::Vector3d obs_vec(obs[0], obs[1], obs[2]);
      double dist = (current_state_.head<3>() - obs_vec).norm();
      if (dist < 0.3) {
        RCLCPP_WARN_NODE("Collision with moving obstacle at [%.1f, %.1f, %.1f], dist %.2f", current_state_(0), current_state_(1), current_state_(2), dist);
      }
    }
  }

  void ControllerManager::visualizeSFC(const std::vector<utilities::SFCPolyhedron>& sfcPolysWithInterior)
  {
    if (map_visual_ptr_ && current_status_ != ctrl_manager::INIT) {
      map_visual_ptr_->publishSFCPolyhedra(sfcPolysWithInterior);
    }
  }

} // namespace ctrl_manager
