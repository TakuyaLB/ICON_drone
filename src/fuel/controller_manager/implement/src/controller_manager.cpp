#include "controller_manager.h"
#include "utilities/common_functions.h"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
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
    last_global_eval_time_(std::chrono::steady_clock::now()),
    tolerance_(params.tunning_params.target_reached_tolerance),
    path_planner_goal_tolerance_(params.path_planner_params.path_planner_goal_tolerance),
    escape_margin_(params.sys_params.escape_margin),
    escape_exit_clearance_(params.sys_params.escape_exit_clearance),
    repulsion_weight_after_init_(params.MPC_params.repulsion_weight),
    MPC_safety_margin_max_(params.MPC_params.MPC_safety_margin_max),
    MPC_safety_margin_gap_(params.MPC_params.MPC_safety_margin_gap),
    MPC_safety_margin_min_(params.MPC_params.MPC_safety_margin_min),
    use_exploration_path_(params.tunning_params.use_exploration_path),
    global_planner_choice_(params.tunning_params.global_planner_choice),
    local_planner_choice_(params.tunning_params.local_planner_choice),
    row_format_(3, Eigen::DontAlignCols, ",", ",", "", "", "(", ")"),
    latch_target_until_reached_(params.tunning_params.latch_target_until_reached),
    latch_release_timeout_s_(params.tunning_params.latch_release_timeout_s),
    latch_progress_epsilon_m_(params.tunning_params.latch_progress_epsilon_m),
    latch_progress_epsilon_rad_(params.tunning_params.latch_progress_epsilon_rad),
    last_progress_time_(std::chrono::steady_clock::now()),
    travelled_traj_plot_min_spacing_(params.tunning_params.travelled_traj_plot_min_spacing),
    travelled_traj_plot_max_points_(static_cast<size_t>(params.tunning_params.travelled_traj_plot_max_points)),
    travelled_traj_vis_freq_(params.tunning_params.travelled_traj_vis_freq),
    last_travelled_traj_vis_time_(std::chrono::steady_clock::now())
  {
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
    map_visual_ptr_ = std::make_shared<MapVisual>(node_, voxel_map_ptr_, local_voxel_map_ptr_, params.map_vis_params);
    RCLCPP_INFO_NODE("Map visualization instantiated");
    global_path_planner_ptr_ = std::make_shared<PathPlanner>(params, voxel_map_ptr_, node->get_logger(), node->get_clock(), params.tunning_params.timeout_global_planner_ms, "global");
    RCLCPP_INFO_NODE("Global path planner instantiated");
    local_path_planner_ptr_ = std::make_shared<PathPlanner>(params, local_voxel_map_ptr_, node->get_logger(), node->get_clock(), params.tunning_params.timeout_local_planner_ms, "local");
    RCLCPP_INFO_NODE("Local path planner instantiated");

    auto sfc_map = params.sfc_params.use_local_map ? local_voxel_map_ptr_ : voxel_map_ptr_;
    sfc_ptr_ = std::make_shared<SafeFlightCorridor>(params, sfc_map, node->get_logger());
    RCLCPP_INFO_NODE("Safe flight corridor instantiated (using %s map)", params.sfc_params.use_local_map ? "local" : "global");
    dsm_ptr_ = std::make_shared<DynamicSafetyMargin>(params, local_voxel_map_ptr_, node->get_logger());
    RCLCPP_INFO_NODE("Shared DSM instantiated");
    controller_ptr_ = std::make_shared<Controller>(params, local_voxel_map_ptr_, dsm_ptr_, node->get_logger(), node->get_clock());
    RCLCPP_INFO_NODE("Controller instantiated");
    governor_ptr_ = std::make_shared<Governor>(params, local_voxel_map_ptr_, dsm_ptr_, node->get_logger(), node->get_clock());
    RCLCPP_INFO_NODE("Governor instantiated");

    init_hover_pos_and_yaw_ = params.tunning_params.init_hover_pos_and_yaw;
    global_path_.clear();
    global_path_.push_back(init_hover_pos_and_yaw_.head<3>());
    prior_global_path_ = global_path_;
    local_path_.clear();
    local_path_.push_back(init_hover_pos_and_yaw_.head<3>());
    prior_local_path_ = local_path_;
    ref_state_hover_ = Eigen::VectorXd::Zero(params.sys_params.state_dim);
    dyna_obstacles_.clear();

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

      loop_start_ = std::chrono::steady_clock::now();
      sfc_timer_ = governor_timer_ = controller_timer_ = 0.0;
      current_state_ = topic_manager_ptr_->getOdom();
      if (!current_state_.allFinite()) {
        RCLCPP_ERROR_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_, "[FSM] FAIL: odom not finite, no command published");
        checkLatchTimeout();
        rate.sleep();
        continue;
      }
      current_state_(8) = normalizeYaw(current_state_(8));

      checkLatchTimeout();

      if (topic_manager_ptr_->getNewTargetFlag())
        current_status_ = ctrl_manager::NEW_TARGET;

      if (topic_manager_ptr_->isExplorationFinished())
        current_status_ = ctrl_manager::TASK_COMPLETE;

      // Check if map is valid
      if (!global_map_flag_ || !local_map_flag_) {
        const char* which = (!global_map_flag_ && !local_map_flag_) ? "global+local" : (!global_map_flag_ ? "global" : "local");
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_, "[FSM] FAIL: %s map invalid, hovering", which);
        hover(first_time_map_fail_flag_);
        rate.sleep();
        continue;
      } else {
        first_time_map_fail_flag_ = true;
      }

      bool valid_next_pos_and_yaw = true;
      switch (current_status_.load()) {
      case ctrl_manager::INIT:
        handleInitState();
        break;
      case ctrl_manager::NEW_TARGET:
        valid_next_pos_and_yaw = handleNewTargetState();
        break;
      case ctrl_manager::EXECUTING:
        handleExecutingState();
        break;
      case ctrl_manager::TASK_COMPLETE:
        handleTaskCompleteState();
        break;
      case ctrl_manager::LANDING:
        handleLandingState();
        break;
      default:
        break;
      }

      if (current_status_ == ctrl_manager::INIT || current_status_ == ctrl_manager::TASK_COMPLETE) {
        rate.sleep();
        continue;
      }

      // --- Safety Check for global target ----
      if (!valid_next_pos_and_yaw) {
        hover(first_time_map_fail_flag_);
        rate.sleep();
        continue;
      }

      // ---- Safety Check for current position ----
      const Eigen::Vector3d current_pos = current_state_.head<3>();
      const bool in_map = voxel_map_ptr_->isInMap(current_pos);
      const bool in_obstacle = !voxel_map_ptr_->isClear(current_pos, 0.0);
      const bool mpc_solvable = local_voxel_map_ptr_->isClear(current_pos, MPC_safety_margin_min_);
      current_pos_valid_flag_ = in_map && !in_obstacle && mpc_solvable;
      if (!current_pos_valid_flag_) {
        if (!in_map)
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_, "[FSM] Current position (%.2f, %.2f, %.2f) outside map, hovering", current_pos.x(), current_pos.y(), current_pos.z());
        else if (in_obstacle)
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_, "[FSM] Current position (%.2f, %.2f, %.2f) inside inflated obstacle, dist to obs %.2f m, hovering", current_pos.x(), current_pos.y(), current_pos.z(), voxel_map_ptr_->getDistance(current_pos));
        else
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_, "[FSM] Current position (%.2f, %.2f, %.2f) local clearance %.2f m is below the %.2f m floor the MPC can solve at, hovering", current_pos.x(), current_pos.y(), current_pos.z(), local_voxel_map_ptr_->getDistance(current_pos), MPC_safety_margin_min_);
        hover(first_time_current_pos_invalid_flag_);
        rate.sleep();
        continue;
      } else {
        first_time_current_pos_invalid_flag_ = true;
      }

      {
        std::lock_guard<std::mutex> lock(dyna_obstacles_mtx_);
        dyna_obstacles_ = dyna_obstacles_shared_;
      }

      // ---- Escape mode ----
      updateEscapeState(current_pos);

      MPC_safety_margin_ = effectiveMPCMargin(current_pos);

      // ---- Global Planner ----
      need_replan_global_ = !escaping_ && globalPathNeedsReplan();

      if (need_replan_global_) {
        const bool adopted = use_exploration_path_ && !pending_exploration_path_.empty() && adoptExplorationPath(current_pos);
        pending_exploration_path_.clear();
        const utilities::PlanResult gp_result =
          adopted ? utilities::PlanResult::Success
                  : global_path_planner_ptr_->getPath(global_planner_choice_, current_state_.head<3>(), next_pos_and_yaw_.head<3>(), global_path_, dyna_obstacles_);
        global_path_flag_ = (gp_result == utilities::PlanResult::Success) && !global_path_.empty();
        RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                              "[GlobalPlan] %s | trig %-3s | target (%.3f, %.3f, %.3f) yaw %.3f | "
                              "prior (%.3f, %.3f, %.3f) yaw %.3f | d_pos %.4f d_yaw %.4f | cur_yaw %.3f | "
                              "%zu wpts | d_goal %.2f | latched %d | src %s",
                              utilities::toString(gp_result), last_global_replan_reason_.c_str(),
                              next_pos_and_yaw_(0), next_pos_and_yaw_(1), next_pos_and_yaw_(2), next_pos_and_yaw_(3),
                              prior_global_target_(0), prior_global_target_(1), prior_global_target_(2), prior_global_target_(3),
                              (next_pos_and_yaw_.head<3>() - prior_global_target_.head<3>()).norm(),
                              normalizeYaw(next_pos_and_yaw_(3) - prior_global_target_(3)),
                              current_state_(8),
                              global_path_.size(),
                              (current_state_.head<3>() - next_pos_and_yaw_.head<3>()).norm(),
                              static_cast<int>(has_latched_target_),
                              adopted ? "exploration" : global_planner_choice_.c_str());
        if (global_path_flag_) {
          prior_global_path_ = global_path_;
          global_path_from_exploration_ = adopted;
          need_replan_global_ = false;
          need_replan_local_ = true;
          last_local_target_idx_ = 0;
          first_time_global_planner_fail_flag_ = true;
          prior_global_target_ = next_pos_and_yaw_;
        } else {
          checkLatchRelease(gp_result);
          if (first_time_global_planner_fail_flag_) {
            prior_global_path_.clear();
            prior_global_path_.push_back(current_state_.head<3>());
            first_time_global_planner_fail_flag_ = false;
          }
          global_path_ = prior_global_path_;
        }
      }

      // The latch timeout measures PROGRESS toward the latched target
      if (has_latched_target_) {
        const double dist_to_target = (current_state_.head<3>() - latched_target_.head<3>()).norm();
        const double yaw_err = std::abs(normalizeYaw(latched_target_(3) - current_state_(8)));
        const bool closing_pos = dist_to_target < best_dist_to_target_ - latch_progress_epsilon_m_;
        const bool closing_yaw = yaw_err < best_yaw_err_to_target_ - latch_progress_epsilon_rad_;
        if (closing_pos) best_dist_to_target_ = dist_to_target;
        if (closing_yaw) best_yaw_err_to_target_ = yaw_err;
        if (closing_pos || closing_yaw) {
          last_progress_time_ = std::chrono::steady_clock::now();
        }
      }

      // ---- Local Planner ----
      const char* replan_reason = nullptr;
      if (escaping_)
        replan_reason = "escaping";
      else if (!latch_target_until_reached_)
        replan_reason = "no-latch";
      else if (need_replan_local_.load())
        replan_reason = "global-replanned";
      else if ((current_state_.head<3>() - local_target_).norm() < tolerance_)
        replan_reason = "target-reached";
      else if (!isPriorPathValid(prior_local_path_, local_voxel_map_ptr_, local_target_))
        replan_reason = "prior-path-invalid";
      const bool recompute_local = (replan_reason != nullptr);
      if (recompute_local) {
        RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                              "[LocalReplan] %s | margin %.2f", replan_reason, escape_margin_);
        bool goal_found = selectLocalGoal(current_state_.head<3>(), local_target_, local_path_);
        if (goal_found) {
          first_time_local_planner_fail_flag_ = true;
          prior_local_path_ = local_path_;
          prior_s_ = 0.0;
          need_replan_local_ = false;

          // ---- SFC ---- (only on new path)
          const auto sfc_start = std::chrono::steady_clock::now();
          {
            utilities::SolveStatus sfc_status = sfc_ptr_->getSFC(sfc_polys_, local_path_, dyna_obstacles_);
            if (sfc_status != utilities::SolveStatus::SUCCESS)
              sfc_polys_.clear();
            dsm_ptr_->setSFCData(sfc_polys_);
          }
          sfc_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - sfc_start).count() * 1000.0;
        } else {
          need_replan_local_ = true;
          sfc_polys_.clear();
          dsm_ptr_->setSFCData(sfc_polys_);
          if (first_time_local_planner_fail_flag_) {
            prior_local_path_.clear();
            prior_local_path_.push_back(current_state_.head<3>());
            first_time_local_planner_fail_flag_ = false;
          }
          local_path_ = prior_local_path_;
          local_target_ = local_path_.back();
        }
      } else {
        local_path_ = prior_local_path_;
      }

      // ---- Governor ----
      path9d_ = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3));
      std::tie(std::ignore, s_, ref_state_, governor_timer_) = governor_ptr_->getGovernorRef(path9d_, current_state_, prior_s_, dyna_obstacles_);
      prior_s_ = s_;

      // ---- Controller ----
      std::tie(ctrl_cmd_, predicted_poses_, MPC_flag_, controller_timer_) = controller_ptr_->getMPCCommand(current_state_, ref_state_, MPC_safety_margin_, repulsion_weight_);
      if (!MPC_flag_) {
        global_replan_requested_ = true;
        need_replan_local_ = true;
        hover(first_time_controller_fail_flag_, governor_timer_, controller_timer_);
        checkLoopTiming(loop_start_, ctrl_freq_, "Control", /*detailed=*/true);
        rate.sleep();
        continue;
      } else {
        first_time_controller_fail_flag_ = true;
      }

      publishAndPlot();
      checkLoopTiming(loop_start_, ctrl_freq_, "Control", /*detailed=*/true);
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

      // Get poses of moving obstacles (based on calculation)
      if (actor_trajectory_ptr_->anyActiveActor()) {
        auto positions = actor_trajectory_ptr_->getCurrentPositions(node_->now().seconds());
        voxel_map_ptr_->updateMovingObstacles(positions);
        std::lock_guard<std::mutex> lock(dyna_obstacles_mtx_);
        dyna_obstacles_shared_ = std::move(positions);
      }
      checkLoopTiming(loop_start, global_map_update_freq_, "GlobalMap");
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

      checkLoopTiming(loop_start, local_map_update_freq_, "LocalMap");
      rate.sleep();
    }
    RCLCPP_INFO_NODE("[Local map update thread] Stopped");
  }

  // Between the inflated obstacle (hard constraint) and escape_margin_ the agent is flyable but the planner would reject its own start state. Suspend global planning and let the local planner take it out to escape_exit_clearance_ at the MPC's own margin instead.
  void ControllerManager::updateEscapeState(const Eigen::Vector3d& current_pos)
  {
    const double clearance = voxel_map_ptr_->getDistance(current_pos);

    if (escaping_) {
      if (clearance > escape_exit_clearance_) {
        RCLCPP_INFO_NODE("[FSM] Escape complete, clearance %.2f m > %.2f m, resuming normal planning", clearance, escape_exit_clearance_);
        escaping_ = false;
        global_replan_requested_ = true;
      }
    } else if (clearance < escape_margin_) {
      RCLCPP_WARN_NODE("[FSM] Entering escape mode at (%.2f, %.2f, %.2f), clearance %.2f m < %.2f m", current_pos.x(), current_pos.y(), current_pos.z(), clearance, escape_margin_);
      escaping_ = true;
    }
  }

  bool ControllerManager::selectEscapeGoal(const Eigen::Vector3d& current_pos, Eigen::Vector3d& local_target,
                                           std::vector<Eigen::Vector3d>& local_path_out)
  {
    const Eigen::Vector3d goal = next_pos_and_yaw_.head<3>();
    const Eigen::Vector3d goal_hint = goal.norm() > 1e-6 ? goal : current_pos;

    std::vector<Eigen::Vector3d> escape_path;
    const utilities::PlanResult result =
      global_path_planner_ptr_->findEscapePath(current_pos, goal_hint, escape_exit_clearance_, MPC_safety_margin_, escape_path, dyna_obstacles_);
    if (result != utilities::PlanResult::Success || escape_path.size() < 2) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                           "[FSM] Escape FAIL: %s, no cell clearing %.2f m reachable from (%.2f, %.2f, %.2f), hovering",
                           utilities::toString(result), escape_exit_clearance_, current_pos.x(), current_pos.y(), current_pos.z());
      return false;
    }

    const Eigen::Vector3d escape_target = escape_path.back();
    local_target = escape_target;
    local_path_out = escape_path;
    RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                          "[FSM] Escaping to (%.2f, %.2f, %.2f), clearance %.2f -> %.2f m",
                          escape_target.x(), escape_target.y(), escape_target.z(),
                          voxel_map_ptr_->getDistance(current_pos), voxel_map_ptr_->getDistance(escape_target));
    return true;
  }

  bool ControllerManager::selectLocalGoal(const Eigen::Vector3d& current_pos, Eigen::Vector3d& local_target,
                                          std::vector<Eigen::Vector3d>& local_path_out)
  {
    if (escaping_) return selectEscapeGoal(current_pos, local_target, local_path_out);

    // Take a snapshot of the global path under the lock
    std::vector<Eigen::Vector3d> gpath;
    gpath = global_path_;

    if (gpath.empty() || global_path_flag_ == false) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                           "[selectLocalGoal] FAIL: no global path (%s), requesting replan",
                           gpath.empty() ? "empty" : "last global plan failed");
      global_replan_requested_ = true;
      return false;
    }

    // Pick the FARTHEST waypoint that is inside the local map and free, searching backwards from the edge of the local map down to the last local_target.
    Eigen::Vector3d best_candidate = Eigen::Vector3d::Zero();
    bool found_any = false;

    Eigen::Vector3d local_origin, local_size;
    local_voxel_map_ptr_->getRegion(local_origin, local_size);
    const double local_reach = local_size.norm() * 0.5;

    // Guard 1: the path can get shorter (a nearer target replans to fewer waypoints). Never index past its end, regardless of whether the reset fired.
    if (last_local_target_idx_ >= gpath.size()) last_local_target_idx_ = 0;
    // Guard 2: the anchor is farther away than the local map can reach
    if ((gpath[last_local_target_idx_] - current_pos).norm() > local_reach) {
      RCLCPP_WARN_NODE("[selectLocalGoal] anchor %zu is %.2f m away (> %.2f m reach), requesting global replan",
                       last_local_target_idx_, (gpath[last_local_target_idx_] - current_pos).norm(), local_reach);
      last_local_target_idx_ = 0;
      global_replan_requested_ = true;
      return false;
    }

    // Search the whole path from its far end down to the anchor, and take the first waypoint that is
    // inside the local map and clear — which is the farthest such waypoint.
    //
    // This used to be bounded above by an arclength walk that stopped once the accumulated path
    // length exceeded local_reach. It was dropped for two reasons. It saved nothing measurable: the
    // walk it avoided is ~120 isInMap calls, all bounds checks that short-circuit before the map
    // read, against a loop budget the MPC already spends 50 ms of. And arclength is only an UPPER
    // bound on distance, so a path that doubles back could have a later waypoint genuinely inside
    // the local map and be skipped; scanning to the end finds it and shortcuts the redundant loop.
    // Going backwards past the agent is still impossible — last_local_target_idx_ is monotone and
    // bounds the scan from below.
    size_t dbg_idx = 0;                               // waypoint index the candidate came from
    const size_t anchor_idx = last_local_target_idx_; // the loop overwrites it; keep it for the log

    for (size_t i = gpath.size(); i-- > last_local_target_idx_;) {
      const Eigen::Vector3d& wp = gpath[i];
      if (!local_voxel_map_ptr_->isInMap(wp)) continue;
      if (!local_voxel_map_ptr_->isClear(wp, escape_margin_)) continue;

      best_candidate = wp;
      found_any = true;
      dbg_idx = i;
      last_local_target_idx_ = i;
      break;
    }

    if (!found_any) {
      RCLCPP_WARN_NODE("[selectLocalGoal] FAIL: no global path waypoint inside local map, requesting replan");
      global_replan_requested_ = true;
      return false;
    }

    // DIAGNOSIS ONLY
    {
      const Eigen::Vector3d to_goal = gpath.back() - current_pos;
      const Eigen::Vector3d to_cand = best_candidate - current_pos;
      const double ahead = (to_goal.norm() > 1e-6 && to_cand.norm() > 1e-6)
                             ? to_cand.normalized().dot(to_goal.normalized())
                             : 0.0;
      RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                            "[LocalGoal] (%.2f, %.2f, %.2f) | idx %zu anchor %zu / %zu | "
                            "d_cand %.2f d_start %.2f ahead %+.2f | margin %.2f",
                            best_candidate.x(), best_candidate.y(), best_candidate.z(),
                            dbg_idx, anchor_idx, gpath.size() - 1,
                            to_cand.norm(), (current_pos - gpath.front()).norm(), ahead,
                            escape_margin_);
    }

    // Try to plan a local path to the best candidate
    std::vector<Eigen::Vector3d> test_path;
    bool planner_ok = local_path_planner_ptr_->getPath(local_planner_choice_, current_pos, best_candidate, test_path, dyna_obstacles_) == utilities::PlanResult::Success;
    if (planner_ok) {
      local_target = best_candidate;
      local_path_out = test_path;
      return true;
    }

    global_replan_requested_ = true;
    return false;
  }

  bool ControllerManager::handleNewTargetState()
  {
    repulsion_weight_ = repulsion_weight_after_init_; // enable repulsion cost after initialization
    std::vector<Eigen::Vector3d> incoming_path;
    next_pos_and_yaw_ = topic_manager_ptr_->getNewTarget(incoming_path);

    // Reject degenerate targets (all zeros = no valid target received)
    if (next_pos_and_yaw_.head<3>().norm() < 1e-6) {
      RCLCPP_WARN_NODE("[FSM] Rejecting zero target — exploration node may not have published a valid goal");
      topic_manager_ptr_->setNewTargetFlag(false);
      return false;
    }

    if (latch_target_until_reached_) {
      const bool reached = has_latched_target_ && (current_state_.head<3>() - latched_target_.head<3>()).norm() < tolerance_;
      if (!has_latched_target_ || reached) {
        latched_target_ = next_pos_and_yaw_;
        pending_exploration_path_ = incoming_path; // latched together, from the same message
        has_latched_target_ = true;
        if (use_exploration_path_ && incoming_path.empty())
          RCLCPP_INFO_NODE("[Latch] Exploration published no route to (%.2f, %.2f, %.2f), planning with %s", latched_target_(0), latched_target_(1), latched_target_(2), global_planner_choice_.c_str());
        last_progress_time_ = std::chrono::steady_clock::now(); // new target: start its clock fresh
        best_dist_to_target_ = std::numeric_limits<double>::max();
        best_yaw_err_to_target_ = std::numeric_limits<double>::max();
        if (reached) {
          RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000, "[Latch] Viewpoint reached, re-targeting to latest");
        }
      }
      if (has_latched_target_)
        next_pos_and_yaw_ = latched_target_;
    } else {
      pending_exploration_path_ = incoming_path;
    }

    next_pos_and_yaw_(3) = normalizeYaw(next_pos_and_yaw_(3));
    next_pos_and_yaw_(3) = wrapTargetYaw(next_pos_and_yaw_(3), current_state_(8));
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

    ctrl_cmd_ = controller_ptr_->getGeoCommand(current_state_, ref_state_);
    RCLCPP_DEBUG_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                          "[DBG INIT] odom pos=(%.3f,%.3f,%.3f) vel=(%.3f,%.3f,%.3f) | ref=(%.3f,%.3f,%.3f) | cmd T=%.3f w=(%.3f,%.3f,%.3f)",
                          current_state_(0), current_state_(1), current_state_(2),
                          current_state_(3), current_state_(4), current_state_(5),
                          ref_state_(0), ref_state_(1), ref_state_(2),
                          ctrl_cmd_(0), ctrl_cmd_(1), ctrl_cmd_(2), ctrl_cmd_(3));
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
    plotTraj();
  }

  void ControllerManager::handleExecutingState() {}

  void ControllerManager::handleTaskCompleteState()
  {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 5000,
                         "[FSM] Exploration complete, hovering at (%.2f, %.2f, %.2f)",
                         current_state_(0), current_state_(1), current_state_(2));
    has_latched_target_ = false; // nothing to chase; stops the latch machinery from re-arming
    hover(first_time_task_complete_flag_);
  }
  void ControllerManager::handleLandingState() {}

  void ControllerManager::hover(std::atomic<bool>& flag, double t_gov, double t_mpc)
  {
    if (flag) {
      ref_state_hover_ = getPosAndYaw(current_state_);
      flag = false;
    }

    ctrl_cmd_ = controller_ptr_->getGeoCommand(current_state_, ref_state_hover_);
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
    const double total_ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start_).count() * 1000.0;
    topic_manager_ptr_->publishDebug(current_state_, ref_state_hover_, s_pct_, ctrl_cmd_, t_gov, t_mpc, total_ms);
    plotTraj();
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

  std::string ControllerManager::describePointValidity(const Eigen::Vector3d& pos)
  {
    if (!voxel_map_ptr_->isInMap(pos)) return "outside map";
    const int occ = voxel_map_ptr_->getOccupancy(pos);
    const char* occ_str = "FREE";
    if (occ == VoxelMap::OCCUPIED) occ_str = "OCCUPIED";
    if (occ == VoxelMap::UNKNOWN) occ_str = "UNKNOWN";
    char buf[128];
    snprintf(buf, sizeof(buf), "%s, dist_to_obs %.2f m vs margin %.2f m", occ_str, voxel_map_ptr_->getDistance(pos), escape_margin_);
    return buf;
  }

  // Only called after a failed global plan. The time-based release lives in checkLatchTimeout() instead
  void ControllerManager::checkLatchRelease(utilities::PlanResult gp_result)
  {
    if (!latch_target_until_reached_ || !has_latched_target_) return;

    if (gp_result == utilities::PlanResult::InvalidGoal ||
        gp_result == utilities::PlanResult::Unreachable) {
      RCLCPP_WARN_NODE("[Latch] Target %s, releasing. target (%.2f, %.2f, %.2f) %s | drone %s", utilities::toString(gp_result), latched_target_(0), latched_target_(1), latched_target_(2), describePointValidity(latched_target_.head<3>()).c_str(), describePointValidity(current_state_.head<3>()).c_str());
      has_latched_target_ = false;
    }
  }

  void ControllerManager::checkLatchTimeout()
  {
    if (!latch_target_until_reached_ || !has_latched_target_) return;

    const double s_stuck = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_progress_time_).count();
    if (s_stuck > latch_release_timeout_s_) {
      RCLCPP_WARN_NODE("[Latch] No path to target for %.1f s, releasing. target (%.2f, %.2f, %.2f) %s | drone %s", s_stuck, latched_target_(0), latched_target_(1), latched_target_(2), describePointValidity(latched_target_.head<3>()).c_str(), describePointValidity(current_state_.head<3>()).c_str());
      has_latched_target_ = false;
    }
  }

  bool ControllerManager::globalPathNeedsReplan()
  {
    // Check if new target received (next_pos_and_yaw_ is always frozen in latch mode in handleNewTargetState), or periodic update due or on explicit request.
    const auto now = std::chrono::steady_clock::now();
    const bool target_changed =
      (next_pos_and_yaw_.head<3>() - prior_global_target_.head<3>()).norm() > 1e-3 ||
      std::abs(normalizeYaw(next_pos_and_yaw_(3) - prior_global_target_(3))) > 1e-3;
    const double sec_since_last = std::chrono::duration<double>(now - last_global_eval_time_).count();
    const bool periodic_due = sec_since_last >= 1.0 / global_plan_freq_;
    if (!target_changed && !periodic_due && !global_replan_requested_.load()) return false;

    last_global_eval_time_ = now;
    const bool explicit_request = global_replan_requested_.exchange(false);

    last_global_replan_reason_.clear();
    if (target_changed) last_global_replan_reason_ += 'T';
    if (periodic_due) last_global_replan_reason_ += 'P';
    if (explicit_request) last_global_replan_reason_ += 'R';
    if (explicit_request) return true;

    if (target_changed || !latch_target_until_reached_) return true; // new target or dynamic mode: always replan

    // A target may become invalide due to newly discovered obstacles.
    const Eigen::Vector3d latched_pos = latched_target_.head<3>();
    if (has_latched_target_ && !voxel_map_ptr_->isClear(latched_pos, escape_margin_)) {
      RCLCPP_WARN_NODE("[Latch] Target (%.2f, %.2f, %.2f) now inside inflated obstacle, releasing: %s", latched_target_(0), latched_target_(1), latched_target_(2), describePointValidity(latched_pos).c_str());
      has_latched_target_ = false;
      return true;
    }

    // Replan unless the existing path still ends at the target and is still collision-free.
    const Eigen::Vector3d target_pos = next_pos_and_yaw_.head<3>();
    return !isPriorPathValid(global_path_, voxel_map_ptr_, target_pos);
  }

  void ControllerManager::publishAndPlot()
  {
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
    s_pct_ = path9d_.size() > 1 ? 100.0 * s_ / static_cast<double>(path9d_.size() - 1) : 0.0;
    const double total_ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start_).count() * 1000.0;
    topic_manager_ptr_->publishDebug(current_state_, ref_state_, s_pct_, ctrl_cmd_, governor_timer_, controller_timer_, total_ms);
    plotTraj();
  }

  void ControllerManager::checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start, double freq, const char* label, bool detailed)
  {
    const double loop_ms = std::chrono::duration<double>(std::chrono::steady_clock::now() - loop_start).count() * 1000.0;
    const double period_ms = 1000.0 / freq;
    if (loop_ms < period_ms) return;

    if (detailed) {
      const double sum_ms = sfc_timer_ + governor_timer_ + controller_timer_;
      RCLCPP_WARN_NODE("[OVERRUN %s] FAIL: loop %.1f/%.1fms over budget | sfc %.1f gov %.1f mpc %.1f | untimed %.1f",
                       label, loop_ms, period_ms,
                       sfc_timer_, governor_timer_, controller_timer_, loop_ms - sum_ms);
    } else {
      RCLCPP_WARN_NODE("[OVERRUN %s] FAIL: loop %.1f/%.1fms over budget", label, loop_ms, period_ms);
    }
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
    if (map_visual_ptr_ && current_status_ != ctrl_manager::INIT)
      map_visual_ptr_->publishSFCPolyhedra(sfc_polys_, dsm_ptr_->getBestSFCBoxIdx(ref_state_.head<3>()));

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
      // pale green while escaping
      const Eigen::Vector4d local_path_colour = escaping_ ? Eigen::Vector4d(0.6, 1.0, 0.6, 1.0) : Eigen::Vector4d(0, 1, 0, 1);
      topic_manager_ptr_->displayTrajWithColor(local_path_vec, 0.05, local_path_colour, 4,
                                               static_cast<int>(ctrl_manager::PUBTYPE::PUB_LOCAL_PATH));
    }

    // ---- Travelled trajectory (blue) ----
    if (travelled_traj_.empty() ||
        (current_state_4d.head<3>() - travelled_traj_.back().head<3>()).norm() > travelled_traj_plot_min_spacing_) {
      travelled_traj_.push_back(current_state_4d);
      if (travelled_traj_.size() > travelled_traj_plot_max_points_)
        travelled_traj_.erase(travelled_traj_.begin(), travelled_traj_.begin() + travelled_traj_plot_max_points_ / 4);
    }

    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - last_travelled_traj_vis_time_).count() >= 1.0 / travelled_traj_vis_freq_) {
      last_travelled_traj_vis_time_ = now;
      topic_manager_ptr_->displayTrajWithColor(travelled_traj_, 0.05, Eigen::Vector4d(0, 0, 1, 1), 4, static_cast<int>(ctrl_manager::PUBTYPE::PUB_TRAVELLED_TRAJ), false);
    }

    // ---- Global planned path (white) ----
    {
      std::vector<Eigen::Vector4d> global_path_vec;
      if (!escaping_ && !global_path_.empty()) {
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
      }
      // pale cyan when the route came from exploration, plain white when we planned it ourselves
      const Eigen::Vector4d global_path_colour = global_path_from_exploration_ ? Eigen::Vector4d(0.6, 1.0, 1.0, 1.0) : Eigen::Vector4d(1, 1, 1, 1);
      topic_manager_ptr_->displayTrajWithColor(global_path_vec, 0.05, global_path_colour, 4,
                                               static_cast<int>(ctrl_manager::PUBTYPE::PUB_GLOBAL_PATH));
    }

    // ---- Local target (green sphere) ----
    if (local_target_.norm() > 1e-6) {
      std::vector<Eigen::Vector4d> local_target_vec;
      Eigen::Vector4d lt;
      lt << local_target_, next_pos_and_yaw_(3); // use global target yaw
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

  // Sample a stored path against the given map and report whether it is still collision-free and arrive at the target.
  bool ControllerManager::isPriorPathValid(const std::vector<Eigen::Vector3d>& path, const std::shared_ptr<VoxelMap>& map, const Eigen::Vector3d& goal) const
  {
    if (path.empty()) return false;

    if ((path.back() - goal).norm() > path_planner_goal_tolerance_ + 1e-3) return false;

    const double sample_resolution = map->getResolution();
    for (size_t i = 0; i + 1 < path.size(); ++i) {
      const Eigen::Vector3d& a = path[i];
      const Eigen::Vector3d seg = path[i + 1] - a;
      const int n = std::max(1, static_cast<int>(std::ceil(seg.norm() / sample_resolution)));
      for (int k = 0; k <= n; ++k)
        if (!map->isClear(a + (static_cast<double>(k) / n) * seg, escape_margin_)) return false;
    }

    // Covers the single-waypoint path
    return map->isClear(path.back(), escape_margin_);
  }

  // The hard SDF constraint has to be satisfiable at the current state or the whole NLP is infeasible. Relaxing it to below the clearance we already have keeps it binding yet reachable, and it tightens back to nominal on its own as the drone regains room.
  double ControllerManager::effectiveMPCMargin(const Eigen::Vector3d& current_pos)
  {
    const double clearance = local_voxel_map_ptr_->getDistance(current_pos);
    const double margin = std::clamp(clearance - MPC_safety_margin_gap_, MPC_safety_margin_min_, MPC_safety_margin_max_);

    if (margin < MPC_safety_margin_max_ - 1e-9)
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000.0 / ctrl_freq_,
                           "[FSM] MPC margin relaxed to %.2f m (nominal %.2f m): local clearance %.2f m at (%.2f, %.2f, %.2f)",
                           margin, MPC_safety_margin_max_, clearance, current_pos.x(), current_pos.y(), current_pos.z());
    return margin;
  }

  // Take exploration's own route to the latched viewpoint instead of searching for one.
  bool ControllerManager::adoptExplorationPath(const Eigen::Vector3d& current_pos)
  {
    if (pending_exploration_path_.size() < 2) {
      RCLCPP_WARN_NODE("[GlobalPlan] exploration path rejected: only %zu waypoint(s)", pending_exploration_path_.size());
      return false;
    }

    const Eigen::Vector3d goal = next_pos_and_yaw_.head<3>();
    const double goal_gap = (pending_exploration_path_.back() - goal).norm();
    if (goal_gap > path_planner_goal_tolerance_ + 1e-3) {
      RCLCPP_WARN_NODE("[GlobalPlan] exploration path rejected: ends %.2f m from target (tolerance %.2f m)", goal_gap, path_planner_goal_tolerance_);
      return false;
    }

    if (!isPriorPathValid(pending_exploration_path_, voxel_map_ptr_, goal)) {
      for (const auto& wp : pending_exploration_path_)
        if (!voxel_map_ptr_->isClear(wp, escape_margin_)) {
          RCLCPP_WARN_NODE("[GlobalPlan] exploration path rejected: waypoint (%.2f, %.2f, %.2f) %s", wp.x(), wp.y(), wp.z(), describePointValidity(wp).c_str());
          return false;
        }
      RCLCPP_WARN_NODE("[GlobalPlan] exploration path rejected: all %zu waypoints clear but a segment between them is blocked at margin %.2f m", pending_exploration_path_.size(), escape_margin_);
      return false;
    }

    // The path starts where the drone was when exploration planned it, which can be metres behind.
    size_t nearest = 0;
    double nearest_dist = std::numeric_limits<double>::max();
    for (size_t i = 0; i < pending_exploration_path_.size(); ++i) {
      const double d = (pending_exploration_path_[i] - current_pos).norm();
      if (d < nearest_dist) {
        nearest_dist = d;
        nearest = i;
      }
    }

    Eigen::Vector3d local_origin, local_size;
    local_voxel_map_ptr_->getRegion(local_origin, local_size);
    if (nearest_dist > local_size.norm() * 0.5) {
      RCLCPP_WARN_NODE("[GlobalPlan] exploration path rejected: nearest waypoint %.2f m away, beyond local reach %.2f m", nearest_dist, local_size.norm() * 0.5);
      return false;
    }

    // Drop the part already behind us, so the stored path is the part we will actually fly — what gets published, validated and scanned all stay the same thing.
    std::vector<Eigen::Vector3d> trimmed(pending_exploration_path_.begin() + nearest, pending_exploration_path_.end());
    if (trimmed.size() < 2) {
      RCLCPP_WARN_NODE("[GlobalPlan] exploration path rejected: only the final waypoint is ahead of the drone");
      return false;
    }

    global_path_ = std::move(trimmed);
    return true;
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
