#include "controller_manager.h"
#include "controller_manager/topic_manager.h"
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
    current_status_(ctrl_manager::IDLE),
    ref_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    ctrl_cmd_(Eigen::VectorXd::Zero(params.sys_params.ctrl_input_dim)),
    ctrl_freq_(params.tunning_params.ctrl_freq),
    map_update_freq_(params.tunning_params.map_update_freq),
    timeout_threshold_(static_cast<int>(params.tunning_params.MPC_max_time * 1000)),
    tolerance_(params.tunning_params.target_reached_tolerance),
    print_time_flag_(params.tunning_params.print_time_flag),
    row_format_(3, Eigen::DontAlignCols, ",", ",", "", "", "(", ")")
  {
    topic_manager_ptr_ = std::make_shared<TopicManager>(node);
    RCLCPP_INFO_NODE("Topic manager instantiated");
    service_manager_ptr_ = std::make_shared<ServiceManager>(node, params);
    RCLCPP_INFO_NODE("Service manager instantiated");
    voxel_map_ptr_ = std::make_shared<VoxelMap>(node->get_logger());
    service_manager_ptr_->updateMapParam(voxel_map_ptr_);
    service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
    RCLCPP_INFO_NODE("Voxel map instantiated");
    path_planner_ptr_ = std::make_shared<PathPlanner>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO_NODE("Path planner instantiated");
    controller_ptr_ = std::make_shared<Controller>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO_NODE("Controller instantiated");
    governor_ptr_ = std::make_shared<Governor>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO_NODE("Governor instantiated");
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
      if (topic_manager_ptr_->getNewTargetFlag())
        current_status_ = ctrl_manager::NEW_TARGET;

      switch (current_status_.load()) {
      case ctrl_manager::IDLE:
        handleIdleState();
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
      if (!map_flag_) {
        RCLCPP_WARN_NODE("[FSM] No valid map, hover at current position");
        hover();
        rate.sleep();
        continue;
      }

      const auto start_timer = std::chrono::steady_clock::now();

      // compute local path (choose getAstarPath or getPotentialFieldPath)
      local_planner_flag_ = path_planner_ptr_->getAstarPath(current_state_.head<3>(), next_pos_and_yaw_.head<3>(), local_path_);
      if (local_planner_flag_) {
        prior_local_path_ = local_path_;
        prior_s_ = 0.0;
      } else {
        RCLCPP_WARN_NODE("Local path planning failed at %.1f, %.1f, %.1f, %.1f, use prior local path and replan next iteration", current_state_(0), current_state_(1), current_state_(2), current_state_(8));
        local_path_ = prior_local_path_;
      }

      // path9d_ = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3)); // add yaw to path by interpolation
      path9d_ = pathTo9D(local_path_, next_pos_and_yaw_(3), next_pos_and_yaw_(3)); // !!! add yaw to path using the target yaw
      path_planning_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_timer).count() * 1000.0;

      // compute the next auxiliary target reference
      std::tie(s_, ref_state_) = governor_ptr_->getGovernorRef(path9d_, current_state_, prior_s_);
      governor_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_timer).count() * 1000.0 - path_planning_timer_;

      // MPC to get control command
      std::tie(ctrl_cmd_, predicted_poses_, MPC_flag_) = controller_ptr_->getMPCCommand(current_state_, ref_state_);
      controller_timer_ = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_timer).count() * 1000.0 - path_planning_timer_ - governor_timer_;
      if (!MPC_flag_) {
        RCLCPP_WARN_NODE("[FSM] MPC failed at %.1f, %.1f, %.1f, %.1f, switching to hover", current_state_(0), current_state_(1), current_state_(2), current_state_(8));
        hover();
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
      checkLoopTiming(loop_start, map_update_freq_);
      rate.sleep();
    }
    RCLCPP_INFO_NODE("[Map update thread] Stopped");
  }

  bool ControllerManager::handleNewTargetState()
  {
    next_pos_and_yaw_ = topic_manager_ptr_->getNewTarget();
    normalizeYaw(next_pos_and_yaw_);
    checkInsideMap(next_pos_and_yaw_.head<3>());
    bool global_planner_flag = true; // TODO add global planner later
    if (global_planner_flag) {
      topic_manager_ptr_->setNewTargetFlag(false);
      return true;
    }
    return false;
  }

  void ControllerManager::handleIdleState()
  {
    next_pos_and_yaw_ = Eigen::Vector4d(0.0, 0.0, 0.0, 0.0);
    local_path_.clear();
    local_path_.push_back(next_pos_and_yaw_.head<3>());
    prior_local_path_ = local_path_;
    path9d_ = pathTo9D(local_path_, next_pos_and_yaw_(3), next_pos_and_yaw_(3));
    local_planner_flag_ = true;
  }

  void ControllerManager::handleExecutingState() {}
  void ControllerManager::handleSafetyHoveringState() {}
  void ControllerManager::handleLandingState() {}

  void ControllerManager::hover()
  {
    Eigen::VectorXd ref_state_hover(9);
    ref_state_hover << current_state_(0),
      current_state_(1),
      current_state_(2),
      0.0, 0.0, 0.0,
      0.0, 0.0, current_state_(8);

    ctrl_cmd_ = controller_ptr_->getLQRCommand(current_state_, ref_state_hover);
    topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);
  }

  bool ControllerManager::checkInsideMap(Eigen::Vector3d pos)
  {
    Eigen::Vector3i idx;
    voxel_map_ptr_->posToIndex(pos, idx);
    if (!voxel_map_ptr_->isInMap(idx)) {
      RCLCPP_WARN_NODE("[FSM] The position is outside map, pos: (%.2f, %.2f, %.2f), idx: [%d, %d, %d]", pos(0), pos(1), pos(2), idx(0), idx(1), idx(2));
      return false;
    }
    return true;
  }

  void ControllerManager::normalizeYaw(Eigen::Vector4d& state)
  {
    // normalize yaw to [-pi, pi]
    while (state(3) < -M_PI)
      state(3) += 2 * M_PI;
    while (state(3) > M_PI)
      state(3) -= 2 * M_PI;
  }

  void ControllerManager::checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start, double control_freq)
  {
    if (print_time_flag_) {
      RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[FSM] Timing: path planning %.3fms, governor %.3fms, controller %.3fms",
                           path_planning_timer_,
                           governor_timer_,
                           controller_timer_);
    }

    if (path_planning_timer_ > timeout_threshold_ || governor_timer_ > timeout_threshold_ || controller_timer_ > timeout_threshold_) {
      RCLCPP_WARN_NODE("[FSM] Loop component OVERRUN: path planning %.3fms, governor %.3fms, controller %.3fms",
                       path_planning_timer_,
                       governor_timer_,
                       controller_timer_);
    }
    const double period_s = 1.0 / control_freq;
    const auto loop_end = std::chrono::steady_clock::now();
    const double loop_time_s = std::chrono::duration<double>(loop_end - loop_start).count();
    const double utilization = loop_time_s / period_s;

    if (utilization >= 1.0) {
      RCLCPP_WARN_NODE("[FSM] Loop OVERRUN, took %.3fms (period %.3fms)", loop_time_s * 1000.0, period_s * 1000.0);
    } else {
      // RCLCPP_WARN_NODE("[FSM] Loop OK, took %.3fms (period %.3fms, %.1f%%)", loop_time_s * 1000.0, period_s * 1000.0, utilization * 100.0);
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
    double yaw_start,
    double yaw_target)
  {
    std::vector<Eigen::VectorXd> path9d;
    if (path.empty()) return path9d;

    size_t N = path.size();
    path9d.reserve(N);

    // normalize to the range [-pi, pi]
    double delta_yaw = yaw_target - yaw_start;
    while (delta_yaw < -M_PI)
      delta_yaw += 2 * M_PI;
    while (delta_yaw > M_PI)
      delta_yaw -= 2 * M_PI;

    for (size_t i = 0; i < N; ++i) {
      double t = (N == 1) ? 0.0 : static_cast<double>(i) / (N - 1);
      double yaw_i = yaw_start + t * delta_yaw;

      // normalize yaw to [-pi, pi]
      if (yaw_i > M_PI) yaw_i -= 2 * M_PI;
      if (yaw_i < -M_PI) yaw_i += 2 * M_PI;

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
    std::vector<Eigen::Vector3d> agent_vec;
    agent_vec.push_back(current_state_.head<3>());
    topic_manager_ptr_->displayTrajWithColor(agent_vec, 0.20, Eigen::Vector4d(1, 0, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_AGENT));

    topic_manager_ptr_->displayTrajWithColor(local_path_, 0.05, Eigen::Vector4d(1, 1, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_TRAVELLED_TRAJ));

    travelled_traj_.push_back(current_state_.head<3>());
    topic_manager_ptr_->displayTrajWithColor(travelled_traj_, 0.05, Eigen::Vector4d(0, 0, 1, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_PLANNED_PATH));

    std::vector<Eigen::Vector3d> next_pos_and_yaw_vec;
    next_pos_and_yaw_vec.push_back(next_pos_and_yaw_.head<3>());
    topic_manager_ptr_->displayTrajWithColor(next_pos_and_yaw_vec, 0.20, Eigen::Vector4d(0, 1, 0, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_NEXT_POS_AND_YAW));

    topic_manager_ptr_->displayTrajWithColor(predicted_poses_, 0.05, Eigen::Vector4d(1, 1, 0, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_PREDICTED_POSES));

    std::vector<Eigen::Vector3d> auxi_ref_vec;
    auxi_ref_vec.push_back(ref_state_.head<3>());
    topic_manager_ptr_->displayTrajWithColor(auxi_ref_vec, 0.20, Eigen::Vector4d(0.5, 0.5, 0.5, 1), 4,
                                             static_cast<int>(ctrl_manager::PUBTYPE::PUB_AUXI_REF));
  }

} // namespace ctrl_manager
