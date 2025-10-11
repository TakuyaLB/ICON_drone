#include "controller_manager.h"
#include "controller_manager/topic_manager.h"
#include <atomic>
#include <chrono>
#include <iomanip>
#include <mutex>
#include <thread>

namespace ctrl_manager
{
  ControllerManager::ControllerManager(std::shared_ptr<rclcpp::Node> node,
                                       const utilities::AllParams& params)
  : node_(node),
    next_pos_and_yaw_(Eigen::VectorXd::Zero(params.sys_params.equilib_dim)),
    current_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    ref_state_(Eigen::VectorXd::Zero(params.sys_params.state_dim)),
    ctrl_cmd_(Eigen::VectorXd::Zero(params.sys_params.ctrl_input_dim)),
    ctrl_freq_(params.tunning_params.ctrl_freq),
    map_update_freq_(params.tunning_params.map_update_freq),
    tolerance_(params.tunning_params.target_reached_tolerance),
    row_format_(3, Eigen::DontAlignCols, ",", ",", "", "", "(", ")")
  {
    topic_manager_ptr_ = std::make_shared<TopicManager>(node);
    RCLCPP_INFO_NODE("Topic manager instantiated");
    service_manager_ptr_ = std::make_shared<ServiceManager>(node);
    RCLCPP_INFO_NODE("Service manager instantiated");
    voxel_map_ptr_ = std::make_shared<VoxelMap>();
    service_manager_ptr_->updateMapParam(voxel_map_ptr_);
    service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
    // service_manager_ptr_->asyncUpdateMapData(voxel_map_ptr_);
    RCLCPP_INFO_NODE("Voxel map instantiated");
    path_planner_ptr_ = std::make_shared<PathPlanner>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO_NODE("Path planner instantiated");
    controller_ptr_ = std::make_shared<Controller>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO_NODE("Controller instantiated");
    governor_ptr_ = std::make_shared<Governor>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO_NODE("Governor instantiated");

    square_path_.clear();
    square_path_ = {
      Eigen::Vector4d(0.0, 0.0, 1.0, 0.0),
      Eigen::Vector4d(0.0, 0.0, 1.0, M_PI / 2),
      Eigen::Vector4d(0.0, 0.0, 1.0, M_PI - 0.1),
      Eigen::Vector4d(0.0, 0.0, 1.0, -M_PI / 2)};
    next_pos_and_yaw_ = square_path_[0];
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

    // TODO add a map ready flag to avoid using an empty map
    service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);

    while (running_flag_ && rclcpp::ok())
    {
      auto loop_start = std::chrono::steady_clock::now();
      current_state_ = topic_manager_ptr_->getOdom();

      if (topic_manager_ptr_->getNewTargetFlag())
      {
        RCLCPP_INFO_NODE("[FSM] New target triggered");
        current_status_ = ctrl_manager::NEW_TARGET;
        exploration_triggered_ = true;
      }

      switch (current_status_.load())
      {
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

      // ref_state_(0) = next_pos_and_yaw_(0);
      // ref_state_(1) = next_pos_and_yaw_(1);
      // ref_state_(2) = next_pos_and_yaw_(2);
      // ref_state_(3) = next_pos_and_yaw_(3);
      // next_pos_and_yaw_(0) = 0.0;
      // next_pos_and_yaw_(1) = 0.0;
      // next_pos_and_yaw_(2) = 0.5;
      // next_pos_and_yaw_(3) = 0.0;

      // compute local path
      if (new_target_received_)
      {

        local_planner_flag_ = path_planner_ptr_->getPotentialFieldPath(current_state_.head<3>(), next_pos_and_yaw_.head<3>(), local_path_);
        // RCLCPP_INFO_STREAM_NODE("The cur_pos is: " << current_state_.format(row_format_));
        // RCLCPP_INFO_STREAM_NODE("The new target is: " << next_pos_and_yaw_.format(row_format_));
        // local_planner_flag_ = path_planner_ptr_->getRRTPath(current_state_.head<3>(), next_pos_and_yaw_.head<3>(), local_path_);
      }
      if (local_planner_flag_)
      {
        prior_local_path_ = local_path_;
        prior_s_ = 0.0;
        new_target_received_ = false; // local planner successful, reset flag
      }
      else
      {
        RCLCPP_WARN_NODE("Local path planning failed, use prior local path and replan next iteration");
        local_path_ = prior_local_path_;
      }

      // add yaw to the path by interpolation
      std::vector<Eigen::VectorXd> path9d = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3));

      // compute the next auxiliary target reference
      // TODO currently use the current state, later change to the last predicted state from MPC
      std::tie(s_, ref_state_) = governor_ptr_->getGovernorRef(path9d, current_state_, prior_s_);

      // ref_state_(0) = next_pos_and_yaw_(0);
      // ref_state_(1) = next_pos_and_yaw_(1);
      // ref_state_(2) = next_pos_and_yaw_(2);
      // ref_state_(3) = next_pos_and_yaw_(3);

      // normalize yaw to [-pi, pi]
      while (ref_state_(8) < -M_PI)
        ref_state_(8) += 2 * M_PI;
      while (ref_state_(8) > M_PI)
        ref_state_(8) -= 2 * M_PI;

      // MPC to get control command
      Eigen::Vector3d pos = current_state_.head<3>();
      Eigen::Vector3d grad = Eigen::Vector3d::Zero();
      double sdf = voxel_map_ptr_->getDistance(pos);
      double sdf_grad;
      voxel_map_ptr_->getDistWithGrad(pos, grad, sdf_grad);
      Eigen::Vector3d pos_north_1 = pos + Eigen::Vector3d(1.0, 0.0, 0.0);
      double sdf_grad_north_1;
      voxel_map_ptr_->getDistWithGrad(pos_north_1, grad, sdf_grad_north_1);
      double sdf_north_1 = voxel_map_ptr_->getDistance(pos_north_1);
      Eigen::Vector3d pos_west_1 = pos + Eigen::Vector3d(0.0, 0.5, 0.0);
      double sdf_grad_west_1;
      voxel_map_ptr_->getDistWithGrad(pos_west_1, grad, sdf_grad_west_1);
      double sdf_west_1 = voxel_map_ptr_->getDistance(pos_west_1);
      Eigen::Vector3d pos_east_1 = pos + Eigen::Vector3d(0.0, -0.5, 0.0);
      double sdf_grad_east_1;
      voxel_map_ptr_->getDistWithGrad(pos_east_1, grad, sdf_grad_east_1);
      double sdf_east_1 = voxel_map_ptr_->getDistance(pos_east_1);
      // RCLCPP_INFO(node_->get_logger(), "[FSM] time: %ld, Current SDF: %.3f, north: %.3f, west: %.3f, east: %.3f, at (%.2f, %.2f, %.2f)",
      //             std::chrono::duration_cast<std::chrono::milliseconds>(
      //               std::chrono::system_clock::now().time_since_epoch())
      //               .count(),
      //             sdf, sdf_north_1, sdf_west_1, sdf_east_1, pos(0), pos(1), pos(2));
      // RCLCPP_INFO(node_->get_logger(), "[FSM] time: %ld, Current SDF grad: %.3f, north: %.3f, west: %.3f, east: %.3f",
      //             std::chrono::duration_cast<std::chrono::milliseconds>(
      //               std::chrono::system_clock::now().time_since_epoch())
      //               .count(),
      //             sdf_grad, sdf_grad_north_1, sdf_grad_west_1, sdf_grad_east_1);
      ctrl_cmd_ = controller_ptr_->getMPCCommand(current_state_, ref_state_);
      topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);

      checkLoopTiming(loop_start, ctrl_freq_);
      rate.sleep();
    }

    RCLCPP_INFO_NODE("[FSM] Stopped");
  }

  void ControllerManager::startMapUpdateLoop()
  {
    RCLCPP_INFO_NODE("[Map update thread] Started at %.1fHz", map_update_freq_);
    rclcpp::Rate rate(map_update_freq_);
    while (running_flag_ && rclcpp::ok())
    {
      auto loop_start = std::chrono::steady_clock::now();
      service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
      // service_manager_ptr_->asyncUpdateMapData(voxel_map_ptr_);
      if (service_manager_ptr_->hasNewMap(last_used_map_version_))
      {
        last_used_map_version_ = service_manager_ptr_->currentVersion();
        // RCLCPP_INFO_NODE("Map updated with version %zu", last_used_map_version_);
      }
      checkLoopTiming(loop_start, map_update_freq_);
      rate.sleep();
    }
    RCLCPP_INFO_NODE("[Map update thread] Stopped");
  }

  bool ControllerManager::handleNewTargetState()
  {
    next_pos_and_yaw_ = topic_manager_ptr_->getNewTarget();
    new_target_received_ = true;
    bool global_planner_flag = true;
    // TODO add a global planner here later
    if (global_planner_flag)
    {
      topic_manager_ptr_->setNewTargetFlag(false);
      return true;
    }
    return false;
  }

  void ControllerManager::handleIdleState()
  {
    if (!exploration_triggered_)
    {
      Eigen::Vector3d pos_temp = Eigen::Vector3d(0.0, 0.0, 0.0);
      // RCLCPP_INFO_NODE("Exploration not triggered, hover at (%f,%f,%f,0)", pos_temp(0), pos_temp(1), pos_temp(2));
      next_pos_and_yaw_(0) = pos_temp(0);
      next_pos_and_yaw_(1) = pos_temp(1);
      next_pos_and_yaw_(2) = pos_temp(2);
      next_pos_and_yaw_(3) = 0.0;
      local_path_.clear();
      local_path_.push_back(next_pos_and_yaw_.head<3>());
      local_planner_flag_ = true;
    }
  }

  void ControllerManager::handleExecutingState() {}
  void ControllerManager::handleSafetyHoveringState() {}
  void ControllerManager::handleLandingState() {}

  void ControllerManager::checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start, double control_freq)
  {

    const double period_s = 1.0 / control_freq;
    const auto loop_end = std::chrono::steady_clock::now();
    const double loop_time_s = std::chrono::duration<double>(loop_end - loop_start).count();
    const double utilization = loop_time_s / period_s;

    if (utilization >= 1.0)
    {
      RCLCPP_WARN_NODE("[FSM] Loop OVERRUN, took %.3fms (period %.3fms)", loop_time_s * 1000.0, period_s * 1000.0);
      // current_status_ = ctrl_manager::NEW_TARGET; // TODO update to safety hovering state once implemented
    }
    else
    {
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

    for (size_t i = 0; i < N; ++i)
    {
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

} // namespace ctrl_manager
