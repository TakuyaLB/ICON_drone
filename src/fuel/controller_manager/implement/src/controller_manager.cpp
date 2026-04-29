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
    agent_size_(params.sys_params.agent_size),
    next_pos_and_yaw_(Eigen::VectorXd::Zero(params.sys_params.equilib_dim)),
    current_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    current_status_(ctrl_manager::INIT),
    ref_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    ctrl_cmd_(Eigen::VectorXd::Zero(params.sys_params.ctrl_input_dim)),
    ctrl_freq_(params.tunning_params.ctrl_freq),
    global_map_update_freq_(params.tunning_params.global_map_update_freq),
    local_map_update_freq_(params.tunning_params.local_map_update_freq),
    global_plan_freq_(params.tunning_params.global_plan_freq),
    use_local_map_(params.tunning_params.use_local_map),
    last_global_plan_time_(std::chrono::steady_clock::now()),
    timeout_global_planner_ms_(params.tunning_params.timeout_global_planner_ms),
    timeout_local_planner_ms_(params.tunning_params.timeout_local_planner_ms),
    timeout_sfc_ms_(params.tunning_params.timeout_sfc_ms),
    timeout_governor_ms_(params.tunning_params.timeout_governor_ms),
    timeout_controller_ms_(params.tunning_params.timeout_controller_ms),
    tolerance_(params.tunning_params.target_reached_tolerance),
    MPC_safety_margin_after_init_(params.tunning_params.MPC_safety_margin),
    dyna_obs_clearance_radius_(params.path_planner_params.dyna_obs_clearance_radius),
    repulsion_weight_after_init_(params.MPC_params.repulsion_weight),
    global_planner_choice_(params.tunning_params.global_planner_choice),
    local_planner_choice_(params.tunning_params.local_planner_choice),
    row_format_(3, Eigen::DontAlignCols, ",", ",", "", "", "(", ")")
  {
    node_->set_parameter(rclcpp::Parameter("use_sim_time", true));
    actor_trajectory_ptr_ = std::make_shared<ActorTrajectory>();
    topic_manager_ptr_ = std::make_shared<TopicManager>(node);

    RCLCPP_INFO_NODE("Topic manager instantiated");
    service_manager_ptr_ = std::make_shared<ServiceManager>(node, params);
    RCLCPP_INFO_NODE("Service manager instantiated");
    voxel_map_ptr_ = std::make_shared<VoxelMap>(node->get_logger(), params.tunning_params);
    RCLCPP_INFO_NODE("voxel_map_ptr_ instantiated");
    local_voxel_map_ptr_ = std::make_shared<VoxelMap>(node->get_logger(), params.tunning_params);
    RCLCPP_INFO_NODE("local_voxel_map_ptr_ instantiated");
    service_manager_ptr_->updateMapParam(voxel_map_ptr_, local_voxel_map_ptr_);
    map_visual_ptr_ = std::make_shared<MapVisual>(node_, voxel_map_ptr_, local_voxel_map_ptr_);
    RCLCPP_INFO_NODE("Map visualization instantiated");
    global_path_planner_ptr_ = std::make_shared<PathPlanner>(params, voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Global path planner instantiated");
    local_path_planner_ptr_ = std::make_shared<PathPlanner>(params, local_voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Local path planner instantiated");

    auto sfc_map = params.sfc_params.use_local_map ? local_voxel_map_ptr_ : voxel_map_ptr_;
    sfc_ptr_ = std::make_shared<SafeFlightCorridor>(params, sfc_map, node->get_logger());
    RCLCPP_INFO_NODE("Safe flight corridor instantiated (using %s map)", params.sfc_params.use_local_map ? "local" : "global");
    dsm_ptr_ = std::make_shared<DynamicSafetyMargin>(params, local_voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Shared DSM instantiated");
    controller_ptr_ = std::make_shared<Controller>(params, local_voxel_map_ptr_, dsm_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Controller instantiated");
    governor_ptr_ = std::make_shared<Governor>(params, local_voxel_map_ptr_, dsm_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Governor instantiated");

    init_hover_pos_and_yaw_ = Eigen::Vector4d(0.75, 0.0, 1.0, 0.0);
    global_path_.clear();
    global_path_.push_back(init_hover_pos_and_yaw_.head<3>());
    prior_global_path_ = global_path_;
    local_path_.clear();
    local_path_.push_back(init_hover_pos_and_yaw_.head<3>());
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

    start();
    RCLCPP_INFO(node->get_logger(), "Controller manager started");
  }

  void ControllerManager::start()
  {
    running_flag_ = true;
    map_thread_ = std::thread(&ControllerManager::startMapUpdateLoop, this);
    local_map_thread_ = std::thread(&ControllerManager::startLocalMapUpdateLoop, this);
    ctrl_thread_ = std::thread(&ControllerManager::startControlLoop, this);
  }

  void ControllerManager::stop()
  {
    running_flag_ = false;
    if (ctrl_thread_.joinable()) ctrl_thread_.join();
    if (map_thread_.joinable()) map_thread_.join();
    if (local_map_thread_.joinable()) local_map_thread_.join();
  }

  void ControllerManager::startControlLoop()
  {
    RCLCPP_INFO_NODE("[FSM] Started at %.1fHz", ctrl_freq_);
    rclcpp::Rate rate(ctrl_freq_);

    while (!global_map_flag_ || !local_map_flag_) {
      RCLCPP_WARN_NODE("[FSM] Waiting for valid map...");
      rate.sleep();
      continue;
    }

    while (running_flag_ && rclcpp::ok()) {

      auto loop_start = std::chrono::steady_clock::now();
      current_state_ = topic_manager_ptr_->getOdom();
      current_state_(8) = normalizeYaw(current_state_(8));

      if (topic_manager_ptr_->getNewTargetFlag())
        current_status_ = ctrl_manager::NEW_TARGET;

      // Check if map is valid
      if (!global_map_flag_ || !local_map_flag_) {
        hover(first_time_map_fail_flag_);
        rate.sleep();
        continue;
      } else {
        first_time_map_fail_flag_ = true;
      }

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

      if (current_status_ == ctrl_manager::INIT) {
        rate.sleep();
        continue;
      }

      // ---- Safety Check for current position ----
      const Eigen::Vector3d current_pos = current_state_.head<3>();
      double dist_to_obs_ = voxel_map_ptr_->getDistance(current_pos);
      // current_pos_valid_flag_ = dist_to_obs_ > MPC_safety_margin_after_init_ + agent_size_ - 1e-2 ? true : false;
      current_pos_valid_flag_ = voxel_map_ptr_->getInflateOccupancy(current_pos) == 0 ? true : false; // TODO!!!: For safety, use distance map instead.
      if (!current_pos_valid_flag_) {
        hover(first_time_current_pos_invalid_flag_);
        rate.sleep();
        continue;
      } else {
        first_time_current_pos_invalid_flag_ = true;
      }

      const auto start_timer = std::chrono::steady_clock::now();

      // ---- Global Planner ----
      bool global_target_changed = (next_pos_and_yaw_ - prior_global_target_).norm() > 1e-3;
      double sec_since_last_global = std::chrono::duration<double>(
                                       start_timer - last_global_plan_time_)
                                       .count();
      bool periodic_trigger = (sec_since_last_global >= 1.0 / global_plan_freq_);
      need_replan_global_ = global_target_changed || periodic_trigger || global_replan_requested_.load();

      if (need_replan_global_) {
        const auto gp_start = std::chrono::steady_clock::now();
        global_path_flag_ = global_path_planner_ptr_->getPath(
          global_planner_choice_, current_state_.head<3>(), next_pos_and_yaw_.head<3>(),
          global_path_, dyna_obstacles_, timeout_global_planner_ms_);
        global_planner_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - gp_start).count() * 1000.0;
        if (global_path_flag_ && !global_path_.empty()) {
          prior_global_path_ = global_path_;
          global_replan_requested_ = false;
          need_replan_global_ = false;
          need_replan_local_ = true;
          first_time_global_planner_fail_flag_ = true;
          prior_global_target_ = next_pos_and_yaw_;
          last_global_plan_time_ = gp_start;
        } else {
          RCLCPP_WARN_NODE("[Global planner] Failed, hover");
          if (first_time_global_planner_fail_flag_) {
            prior_global_path_.clear();
            prior_global_path_.push_back(current_state_.head<3>());
            first_time_global_planner_fail_flag_ = false;
          }
          global_path_ = prior_global_path_;
        }
      }

      // ---- Local Planner ----
      const auto local_start = std::chrono::steady_clock::now();
      if (use_local_map_) {
        Eigen::Vector3d local_target;
        std::vector<Eigen::Vector3d> planned_local_path;
        bool goal_found = selectLocalGoal(current_state_.head<3>(), local_target, planned_local_path);
        local_planner_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - local_start).count() * 1000.0;

        if (goal_found) {
          local_path_flag_ = true;
          first_time_local_planner_fail_flag_ = true;
          if ((local_target - prior_local_target_).norm() > 0.1) {
            need_replan_local_ = true;
          } else {
            if (!isPriorLocalPathValid(prior_local_path_, 0.1)) {
              need_replan_local_ = true;
            }
          }

          if (need_replan_local_) {
            prior_local_target_ = local_target;
            local_path_ = planned_local_path;
            prior_local_path_ = local_path_;
            prior_s_ = 0.0;
            need_replan_local_ = false;

            // ---- SFC ---- (only on new path)
            const auto sfc_start = std::chrono::steady_clock::now();
            if (sfc_ptr_->getSFC(sfc_polys_, local_path_, dyna_obstacles_)) {
              dsm_ptr_->setSFCData(sfc_polys_);
            } else {
              RCLCPP_WARN_NODE("SFC failed"); // TODO: need to handle failure of SFC
              sfc_polys_.clear();
              dsm_ptr_->setSFCData(sfc_polys_);
            }
            sfc_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - sfc_start).count() * 1000.0;
          }
        } else {
          RCLCPP_WARN_NODE("No valid local goal on global path");
          local_path_flag_ = false;
          need_replan_local_ = true;
          sfc_polys_.clear();
          dsm_ptr_->setSFCData(sfc_polys_);
          if (first_time_local_planner_fail_flag_) {
            prior_local_path_.clear();
            prior_local_path_.push_back(current_state_.head<3>());
            first_time_local_planner_fail_flag_ = false;
          }
          local_path_ = prior_local_path_;
          prior_local_target_ = local_path_.back();
        }
      } else {
        local_path_ = global_path_; // use global path as the local path
      }

      // ---- Governor ----
      path9d_ = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3));
      const auto governor_start = std::chrono::steady_clock::now();
      std::tie(s_, ref_state_) = governor_ptr_->getGovernorRef(path9d_, current_state_, prior_s_, dyna_obstacles_);
      prior_s_ = s_;
      governor_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - governor_start).count() * 1000.0;

      // ---- Controller ----
      const auto controller_start = std::chrono::steady_clock::now();
      std::tie(ctrl_cmd_, predicted_poses_, MPC_flag_) = controller_ptr_->getMPCCommand(current_state_, ref_state_, MPC_safety_margin_, repulsion_weight_);
      controller_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - controller_start).count() * 1000.0;
      if (!MPC_flag_) {
        hover(first_time_controller_fail_flag_);
        checkOccupancy(ref_state_, "Auxiliary Reference");
        checkOccupancy(next_pos_and_yaw_, "Next Target");
        checkCollision();
        rate.sleep();
        continue;
      } else {
        first_time_controller_fail_flag_ = true;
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
    RCLCPP_INFO_NODE("[Global map update thread] Started at %.1fHz", global_map_update_freq_);
    rclcpp::Rate rate(global_map_update_freq_);

    // First map: block until we have a valid map (needed before control loop can start)
    while (running_flag_ && rclcpp::ok() && !global_map_flag_) {
      global_map_flag_ = service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
      if (!global_map_flag_) {
        RCLCPP_WARN_NODE("[Global map update thread] Waiting for first valid map...");
        rate.sleep();
      }
    }

    // Subsequent maps: non-blocking request/poll
    while (running_flag_ && rclcpp::ok()) {
      auto loop_start = std::chrono::steady_clock::now();

      service_manager_ptr_->requestMapData();
      global_map_flag_ = service_manager_ptr_->pollMapData(voxel_map_ptr_);

      map_version_ = service_manager_ptr_->currentVersion();

      // Get poses of moving obstacles (based on calculation)
      if (actor_trajectory_ptr_->anyActiveActor()) {
        dyna_obstacles_ = actor_trajectory_ptr_->getCurrentPositions(node_->now().seconds());
        voxel_map_ptr_->updateMovingObstacles(dyna_obstacles_);
      }
      checkLoopTiming(loop_start, global_map_update_freq_);
      rate.sleep();
    }
    RCLCPP_INFO_NODE("[Global map update thread] Stopped");
  }

  void ControllerManager::startLocalMapUpdateLoop()
  {
    RCLCPP_INFO_NODE("[Local map update thread] Started at %.1fHz", local_map_update_freq_);
    rclcpp::Rate rate(local_map_update_freq_);

    while (running_flag_ && rclcpp::ok()) {

      auto loop_start = std::chrono::steady_clock::now();

      service_manager_ptr_->requestLocalMapData();
      local_map_flag_ = service_manager_ptr_->pollLocalMapData(local_voxel_map_ptr_);

      checkLoopTiming(loop_start, local_map_update_freq_);
      rate.sleep();
    }
    RCLCPP_INFO_NODE("[Local map update thread] Stopped");
  }

  bool ControllerManager::selectLocalGoal(const Eigen::Vector3d& current_pos, Eigen::Vector3d& local_target,
                                          std::vector<Eigen::Vector3d>& local_path_out)
  {
    // Take a snapshot of the global path under the lock
    std::vector<Eigen::Vector3d> gpath;
    gpath = global_path_;

    if (gpath.empty() || global_path_flag_ == false) {
      global_replan_requested_ = true;
      return false;
    }

    // Walk the global path FORWARD from the agent and find
    // the farthest point that is inside local map and FREE.
    constexpr double INTERP_STEP = 0.2; // interpolation resolution along segments (m)
    Eigen::Vector3d best_candidate = Eigen::Vector3d::Zero();
    bool found_any = false;

    for (size_t i = 0; i < gpath.size(); ++i) {
      const Eigen::Vector3d& wp = gpath[i];

      bool wp_in_map = local_voxel_map_ptr_->isInMap(wp);
      bool wp_free = wp_in_map && (local_voxel_map_ptr_->getInflateOccupancy(wp) == 0);

      if (wp_free) {
        best_candidate = wp;
        found_any = true;
      } else if (found_any && i > 0) {
        // Previous waypoint was inside, this one is outside or occupied. Interpolate along the segment [gpath[i-1] → gpath[i]].
        const Eigen::Vector3d& from = gpath[i - 1];
        const Eigen::Vector3d& to = wp;
        Eigen::Vector3d dir = to - from;
        double seg_len = dir.norm();
        if (seg_len < 1e-6) break;
        dir /= seg_len;

        Eigen::Vector3d last_good = from;
        for (double d = INTERP_STEP; d < seg_len; d += INTERP_STEP) {
          Eigen::Vector3d pt = from + d * dir;
          if (!local_voxel_map_ptr_->isInMap(pt))
            break;
          if (local_voxel_map_ptr_->getInflateOccupancy(pt) != 0)
            break;
          last_good = pt;
        }
        best_candidate = last_good;
        break; // path has exited the local map, no need to continue
      }
    }

    if (!found_any) {
      RCLCPP_WARN_NODE("[selectLocalGoal] No global path waypoint inside local map, requesting replan");
      global_replan_requested_ = true;
      return false;
    }

    // Try to plan a local path to the best candidate
    std::vector<Eigen::Vector3d> test_path;
    bool planner_ok = local_path_planner_ptr_->getPath(
      local_planner_choice_, current_pos, best_candidate, test_path, dyna_obstacles_, timeout_local_planner_ms_);
    if (planner_ok) {
      local_target = best_candidate;
      local_path_out = test_path;
      return true;
    }

    RCLCPP_WARN_NODE("[selectLocalGoal] Local planner failed to reach best candidate (%.2f, %.2f, %.2f)",
                     best_candidate.x(), best_candidate.y(), best_candidate.z());
    global_replan_requested_ = true;
    return false;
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

    MPC_safety_margin_ = MPC_safety_margin_after_init_; // larger safety margin after initialization
    repulsion_weight_ = repulsion_weight_after_init_;   // enable repulsion cost after initialization
    next_pos_and_yaw_ = topic_manager_ptr_->getNewTarget();
    // next_pos_and_yaw_ = Eigen::Vector4d(2.0, 0.0, 0.5, 0.0);

    // Reject degenerate targets (all zeros = no valid target received)
    if (next_pos_and_yaw_.head<3>().norm() < 1e-6) {
      RCLCPP_WARN_NODE("[FSM] Rejecting zero target — exploration node may not have published a valid goal");
      topic_manager_ptr_->setNewTargetFlag(false);
      return false;
    }

    next_pos_and_yaw_(3) = normalizeYaw(next_pos_and_yaw_(3));
    next_pos_and_yaw_(3) = wrapTargetYaw(next_pos_and_yaw_(3), current_state_(8));
    checkInsideMap(next_pos_and_yaw_.head<3>());
    // RCLCPP_INFO_NODE("[FSM] New target accepted: (%.1f, %.1f, %.1f, %.1f)",
    //                  next_pos_and_yaw_(0), next_pos_and_yaw_(1), next_pos_and_yaw_(2), next_pos_and_yaw_(3));
    topic_manager_ptr_->setNewTargetFlag(false);
    return true;
  }

  void ControllerManager::handleInitState()
  {
    // initial rotation
    if (count_init_rotation_ < 7) {
      //   double target_yaw = 2 * M_PI / 6 * static_cast<double>(count_init_rotation_);
      //   target_yaw = wrapTargetYaw(target_yaw, current_state_(8));
      //   next_pos_and_yaw_ = Eigen::Vector4d(0.0, 0.0, 1.0, target_yaw);
      //   ref_state_ << next_pos_and_yaw_(0), next_pos_and_yaw_(1), next_pos_and_yaw_(2),
      //     0.0, 0.0, 0.0,
      //     0.0, 0.0, next_pos_and_yaw_(3);
      //   if (
      //     (abs(normalizeYaw(current_state_(8) - next_pos_and_yaw_(3))) + (current_state_.head<3>() - next_pos_and_yaw_.head<3>()).norm()) < 0.1) {
      //     count_init_rotation_++;
      //   }
      count_init_rotation_++;
    } else {
      // move forward into free space after init rotation
      next_pos_and_yaw_ = init_hover_pos_and_yaw_;
      ref_state_ << next_pos_and_yaw_(0), next_pos_and_yaw_(1), next_pos_and_yaw_(2),
        0.0, 0.0, 0.0,
        0.0, 0.0, next_pos_and_yaw_(3);
    }

    // std::tie(ctrl_cmd_, predicted_poses_, MPC_flag_) = controller_ptr_->getMPCCommand(current_state_, ref_state_, 0.0, 0.0);  // MPC is more stable but sensitive to unknown region/inflated map
    ctrl_cmd_ = controller_ptr_->getLQRCommand(current_state_, ref_state_);
    // checkOccupancy(current_state_, "Current State");
    // RCLCPP_WARN_NODE("[FSM] Initializing! current_state_: %.1f, %.1f, %.1f, %.1f; ref_state_: %.1f, %.1f, %.1f, %.1f; ctrl_cmd_: %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(3), ref_state_(0), ref_state_(1), ref_state_(2), ref_state_(3), ctrl_cmd_(0), ctrl_cmd_(1), ctrl_cmd_(2));
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
    plotTraj();
  }

  void ControllerManager::handleExecutingState() {}
  void ControllerManager::handleSafetyHoveringState() {}
  void ControllerManager::handleLandingState() {}

  void ControllerManager::hover(std::atomic<bool>& flag)
  {
    if (!global_map_flag_)
      RCLCPP_WARN_NODE("[FSM] No valid global map, hover at: %.1f, %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(3));
    if (!local_map_flag_)
      RCLCPP_WARN_NODE("[FSM] No valid local map, hover at: %.1f, %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(3));
    if (!current_pos_valid_flag_)
      RCLCPP_WARN_NODE("[FSM] Invalid current position, dist to obs: %.1f, hover at: %.1f, %.1f, %.1f, %.1f", dist_to_obs_, current_state_(0), current_state_(1), current_state_(2), current_state_(3));
    if (!local_path_flag_)
      RCLCPP_WARN_NODE("[FSM] planner failed, hover at: %.1f, %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(3));
    if (!MPC_flag_)
      RCLCPP_WARN_NODE("[FSM] controller failed, hover at: %.1f, %.1f, %.1f, %.1f", current_state_(0), current_state_(1), current_state_(2), current_state_(3));

    if (flag) {
      ref_state_hover_ = getPosAndYaw(current_state_);
      flag = false;
    }

    // TODO!!!: For safety, comment below to hover at current state.
    if (!MPC_flag_) {
      ref_state_hover_ = ref_state_;
    }

    ctrl_cmd_ = controller_ptr_->getLQRCommand(current_state_, ref_state_hover_);
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
    plotTraj();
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
    // if (global_planner_timer_ > timeout_global_planner_ms_ || local_planner_timer_ > timeout_local_planner_ms_ ||
    //     sfc_timer_ > timeout_sfc_ms_ ||
    //     governor_timer_ > timeout_governor_ms_ ||
    //     controller_timer_ > timeout_controller_ms_)
    //   RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 200,
    //                        "[OVERRUN]: global_planner %.3fms (lim %.0f), local_planner %.3fms (lim %.0f), "
    //                        "sfc %.3fms (lim %.0f), governor %.3fms (lim %.0f), controller %.3fms (lim %.0f)",
    //                        global_planner_timer_, timeout_global_planner_ms_,
    //                        local_planner_timer_, timeout_local_planner_ms_,
    //                        sfc_timer_, timeout_sfc_ms_,
    //                        governor_timer_, timeout_governor_ms_,
    //                        controller_timer_, timeout_controller_ms_);

    if (global_planner_timer_ > timeout_global_planner_ms_)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 100, "[OVERRUN]: global_planner %.3fms (lim %.0f)", global_planner_timer_, timeout_global_planner_ms_);

    if (local_planner_timer_ > timeout_local_planner_ms_)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 200, "[OVERRUN]: local_planner %.3fms (lim %.0f)", local_planner_timer_, timeout_local_planner_ms_);

    if (sfc_timer_ > timeout_sfc_ms_)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 200, "[OVERRUN]: sfc %.3fms (lim %.0f)", sfc_timer_, timeout_sfc_ms_);

    if (governor_timer_ > timeout_governor_ms_)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 200, "[OVERRUN]: governor %.3fms (lim %.0f)", governor_timer_, timeout_governor_ms_);

    if (controller_timer_ > timeout_controller_ms_)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 200, "[OVERRUN]: controller %.3fms (lim %.0f)", controller_timer_, timeout_controller_ms_);

    const double period_s = 1.0 / control_freq;
    const auto loop_end = std::chrono::steady_clock::now();
    const double loop_time_s = std::chrono::duration<double>(loop_end - loop_start).count();
    const double utilization = loop_time_s / period_s;

    if (utilization >= 1.0) {
      RCLCPP_WARN_NODE("[Control Loop OVERRUN], took %.3fms (period %.3fms)", loop_time_s * 1000.0, period_s * 1000.0);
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

    // Compute cumulative arc lengths for uniform yaw interpolation
    std::vector<double> cum_len(N, 0.0);
    for (size_t i = 1; i < N; ++i)
      cum_len[i] = cum_len[i - 1] + (path[i] - path[i - 1]).norm();
    double total_len = cum_len.back();

    double delta_yaw = yaw_target - yaw_start;

    for (size_t i = 0; i < N; ++i) {
      double t = (total_len > 1e-6) ? cum_len[i] / total_len : 0.0;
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
    // ---- Safe Flight Corridor ----
    visualizeSFC(sfc_polys_, dsm_ptr_->getBestSFCBoxIdx(ref_state_.head<3>()));

    // ---- Agent (magenta sphere) ----
    std::vector<Eigen::Vector4d> agent_vec;
    Eigen::Vector4d current_state_4d;
    current_state_4d << current_state_.head<3>(), current_state_(8);
    agent_vec.push_back(current_state_4d);
    topic_manager_ptr_->displayTrajWithColor(agent_vec, 0.20, Eigen::Vector4d(1, 0, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_AGENT));

    // ---- Local planned path (green) ----
    if (!path9d_.empty()) {
      std::vector<Eigen::Vector4d> local_path_vec;
      constexpr double VIS_SPACING = 0.1;
      for (size_t i = 0; i < path9d_.size(); ++i) {
        Eigen::Vector4d wp;
        wp << path9d_[i].head<3>(), path9d_[i](8);
        local_path_vec.push_back(wp);

        if (i + 1 < path9d_.size()) {
          Eigen::Vector3d seg = path9d_[i + 1].head<3>() - path9d_[i].head<3>();
          double seg_len = seg.norm();
          int n_interp = static_cast<int>(std::floor(seg_len / VIS_SPACING));
          for (int k = 1; k <= n_interp; ++k) {
            double t = static_cast<double>(k) / (n_interp + 1);
            Eigen::Vector4d interp;
            interp.head<3>() = path9d_[i].head<3>() + t * seg;
            interp(3) = path9d_[i](8) + t * (path9d_[i + 1](8) - path9d_[i](8));
            local_path_vec.push_back(interp);
          }
        }
      }
      topic_manager_ptr_->displayTrajWithColor(local_path_vec, 0.05, Eigen::Vector4d(0, 1, 0, 1), 4,
                                               static_cast<int>(ctrl_manager::PUBTYPE::PUB_LOCAL_PATH));
    }

    // ---- Travelled trajectory (blue) ----
    travelled_traj_.push_back(current_state_4d);
    topic_manager_ptr_->displayTrajWithColor(travelled_traj_, 0.05, Eigen::Vector4d(0, 0, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_TRAVELLED_TRAJ));

    // ---- Global planned path (white) ----
    {
      if (!global_path_.empty()) {
        std::vector<Eigen::Vector4d> global_path_vec;
        constexpr double GP_SPACING = 0.1;

        // Compute cumulative arc lengths for yaw interpolation
        std::vector<double> cum_len(global_path_.size(), 0.0);
        for (size_t i = 1; i < global_path_.size(); ++i)
          cum_len[i] = cum_len[i - 1] + (global_path_[i] - global_path_[i - 1]).norm();
        double total_len = cum_len.back();

        double yaw_start = current_state_(8);
        double yaw_end = next_pos_and_yaw_(3);

        for (size_t i = 0; i < global_path_.size(); ++i) {
          double t = (total_len > 1e-6) ? cum_len[i] / total_len : 0.0;
          Eigen::Vector4d wp;
          wp << global_path_[i], yaw_start + t * (yaw_end - yaw_start);
          global_path_vec.push_back(wp);

          if (i + 1 < global_path_.size()) {
            Eigen::Vector3d seg = global_path_[i + 1] - global_path_[i];
            double seg_len = seg.norm();
            int n_interp = static_cast<int>(std::floor(seg_len / GP_SPACING));
            for (int k = 1; k <= n_interp; ++k) {
              double tk = static_cast<double>(k) / (n_interp + 1);
              double arc = cum_len[i] + tk * seg_len;
              double ta = (total_len > 1e-6) ? arc / total_len : 0.0;
              Eigen::Vector4d interp;
              interp.head<3>() = global_path_[i] + tk * seg;
              interp(3) = yaw_start + ta * (yaw_end - yaw_start);
              global_path_vec.push_back(interp);
            }
          }
        }
        topic_manager_ptr_->displayTrajWithColor(global_path_vec, 0.05, Eigen::Vector4d(1, 1, 1, 1), 4,
                                                 static_cast<int>(ctrl_manager::PUBTYPE::PUB_GLOBAL_PATH));
      }
    }

    // ---- Local target (green sphere) ----
    if (prior_local_target_.norm() > 1e-6) {
      std::vector<Eigen::Vector4d> local_target_vec;
      Eigen::Vector4d lt;
      lt << prior_local_target_, next_pos_and_yaw_(3); // use global target yaw
      local_target_vec.push_back(lt);
      topic_manager_ptr_->displayTrajWithColor(local_target_vec, 0.15, Eigen::Vector4d(0, 1, 0, 1), 4,
                                               static_cast<int>(ctrl_manager::PUBTYPE::PUB_LOCAL_TARGET));
    }

    // ---- Global target / next_pos_and_yaw (green sphere) ----
    std::vector<Eigen::Vector4d> next_pos_and_yaw_vec;
    next_pos_and_yaw_vec.push_back(next_pos_and_yaw_);
    topic_manager_ptr_->displayTrajWithColor(next_pos_and_yaw_vec, 0.20, Eigen::Vector4d(1, 1, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_NEXT_POS_AND_YAW));

    // ---- MPC predicted poses (yellow) ----
    if (!predicted_poses_.empty()) {
      topic_manager_ptr_->displayTrajWithColor(predicted_poses_, 0.05, Eigen::Vector4d(1, 1, 0, 1), 4,
                                               static_cast<int>(ctrl_manager::PUBTYPE::PUB_PREDICTED_POSES));
    }

    // ---- Auxiliary reference (grey) ----
    std::vector<Eigen::Vector4d> auxi_ref_vec;
    Eigen::Vector4d ref_state_4d;
    ref_state_4d << ref_state_.head<3>(), ref_state_(8);
    auxi_ref_vec.push_back(ref_state_4d);
    topic_manager_ptr_->displayTrajWithColor(auxi_ref_vec, 0.20, Eigen::Vector4d(0.5, 0.5, 0.5, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_AUXI_REF));
  }

  bool ControllerManager::checkOccupancy(const Eigen::VectorXd& position, const std::string& caller)
  {
    Eigen::Vector3d pos_3d = position.head<3>();
    int occ = voxel_map_ptr_->getOccupancy(pos_3d);
    if (occ == 0) {
      RCLCPP_WARN_NODE("Unknown %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
      return false;
    } else if (occ == 2) {
      RCLCPP_WARN_NODE("Occupied %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
      return false;
    }

    int occ_inflated = voxel_map_ptr_->getInflateOccupancy(pos_3d);
    if (occ_inflated == -1) {
      RCLCPP_WARN_NODE("Not in map %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
      return false;
    } else if (occ_inflated == 1) {
      RCLCPP_WARN_NODE("Inflated Occupied %s [%.1f, %.1f, %.1f]", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z());
      return false;
    }

    double dist = voxel_map_ptr_->getDistance(pos_3d);
    if (dist <= MPC_safety_margin_after_init_ + agent_size_ + 1e-2) {
      RCLCPP_WARN_NODE("dist to obs for %s [%.1f, %.1f, %.1f] is %.1f!", caller.c_str(), pos_3d.x(), pos_3d.y(), pos_3d.z(), dist);
      return false;
    }
    return true;
  }

  bool ControllerManager::isPriorLocalPathValid(const std::vector<Eigen::Vector3d>& path, double sample_resolution) const
  {
    if (path.empty()) return false;
    if (!local_map_flag_) return false; // no local map available

    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const Eigen::Vector3d& a = path[i];
      const Eigen::Vector3d& b = path[i + 1];
      Eigen::Vector3d seg = b - a;
      double seg_len = seg.norm();
      if (seg_len < 1e-6) {
        if (!local_voxel_map_ptr_->isInMap(a)) return false;
        if (local_voxel_map_ptr_->getDistance(a) < MPC_safety_margin_ + agent_size_) return false;
        for (const auto& o : dyna_obstacles_)
          if ((a - o).norm() < dyna_obs_clearance_radius_) return false;
        continue;
      }

      Eigen::Vector3d dir = seg / seg_len;
      int n = static_cast<int>(std::ceil(seg_len / sample_resolution));
      for (int k = 0; k <= n; ++k) {
        double t = static_cast<double>(k) / static_cast<double>(n);
        Eigen::Vector3d pt = a + t * seg;
        if (!local_voxel_map_ptr_->isInMap(pt)) return false;
        double d = local_voxel_map_ptr_->getDistance(pt);
        if (d < MPC_safety_margin_ + agent_size_) return false;
        for (const auto& o : dyna_obstacles_)
          if ((pt - o).norm() < dyna_obs_clearance_radius_) return false;
      }
    }

    // final waypoint
    const Eigen::Vector3d& last = path.back();
    if (!local_voxel_map_ptr_->isInMap(last)) return false;
    if (local_voxel_map_ptr_->getDistance(last) < MPC_safety_margin_ + agent_size_) return false;
    for (const auto& o : dyna_obstacles_)
      if ((last - o).norm() < dyna_obs_clearance_radius_) return false;

    return true;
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

  void ControllerManager::visualizeSFC(const std::vector<utilities::SFCPolyhedron>& sfcPolysWithInterior, int ref_box_idx)
  {
    if (map_visual_ptr_ && current_status_ != ctrl_manager::INIT) {
      map_visual_ptr_->publishSFCPolyhedra(sfcPolysWithInterior, ref_box_idx);
    }
  }

  Eigen::VectorXd ControllerManager::getPosAndYaw(const Eigen::VectorXd& state)
  {
    Eigen::VectorXd full_state(9);
    full_state << state(0),
      state(1),
      state(2),
      0.0, 0.0, 0.0,
      0.0, 0.0, state(8);
    return full_state;
  }
} // namespace ctrl_manager
