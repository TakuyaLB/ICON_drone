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
    running_flag_(false),
    current_status_(ctrl_manager::NEW_TARGET)
  {
    // initialize ros topic and service managers
    topic_manager_ptr_ = std::make_shared<TopicManager>(node);
    service_manager_ptr_ = std::make_shared<ServiceManager>(node);

    voxel_map_ptr_ = std::make_shared<VoxelMap>();
    service_manager_ptr_->updateMapParam(voxel_map_ptr_);
    service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
    // service_manager_ptr_->asyncUpdateMapData(voxel_map_ptr_);

    RCLCPP_INFO(node_->get_logger(), "VoxelMap instantiated");
    path_planner_ptr_ = std::make_shared<PathPlanner>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO(node_->get_logger(), "Path planner instantiated");
    controller_ptr_ = std::make_shared<Controller>(
      params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO(node_->get_logger(), "Controller instantiated");
    governor_ptr_ = std::make_shared<Governor>(params, voxel_map_ptr_, node_->get_logger());
    RCLCPP_INFO(node_->get_logger(), "Governor instantiated");

    // initialize state and command
    current_state_ = Eigen::VectorXd::Zero(params.sys_params.state_dim);
    ref_state_ = Eigen::VectorXd::Zero(params.sys_params.state_dim);
    optimal_decision_var_ = Eigen::VectorXd::Zero(params.MPC_params.decision_var_dim);
    ctrl_cmd_ = Eigen::VectorXd::Zero(params.sys_params.ctrl_input_dim);

    square_path_.clear();
    square_path_ = {
      Eigen::Vector3d(0.0, 0.0, 5.0),
      Eigen::Vector3d(3.0, 0.0, 1.5),
      Eigen::Vector3d(3.0, 8.0, 5.0),
      Eigen::Vector3d(0.0, 8.0, 1.5)};
  }

  void ControllerManager::start()
  {
    running_flag_ = true;
    ctrl_thread_ = std::thread(&ControllerManager::startControlLoop, this);
  }

  void ControllerManager::stop()
  {
    running_flag_ = false;
    if (ctrl_thread_.joinable())
    {
      ctrl_thread_.join();
    }
  }

  void ControllerManager::startControlLoop()
  {
    rclcpp::Rate rate(ctrl_freq_);
    RCLCPP_INFO(node_->get_logger(), "[FSM] Started at %.1fHz", ctrl_freq_);

    double MPC_average_time = 0.0;
    int MPC_count = 0;
    while (running_flag_ && rclcpp::ok())
    {
      // RCLCPP_INFO(node_->get_logger(), "[FSM] 1");

      auto loop_start = std::chrono::steady_clock::now();
      odom_world_ = topic_manager_ptr_->getOdom();
      current_state_ = convertToState(odom_world_);

      service_manager_ptr_->syncUpdateMapData(voxel_map_ptr_);
      // service_manager_ptr_->asyncUpdateMapData(voxel_map_ptr_);
      if (service_manager_ptr_->hasNewMap(last_used_map_version_))
      {
        last_used_map_version_ = service_manager_ptr_->currentVersion();
        RCLCPP_INFO(node_->get_logger(), "map update with version no. %lu", last_used_map_version_);
      }

      // RCLCPP_INFO(node_->get_logger(), "[FSM] 2");

      if (topic_manager_ptr_->getNewTargetFlag())
        current_status_ = ctrl_manager::NEW_TARGET;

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

      // TODO for testing, make the drone fly in a square path
      if ((current_state_.head<3>() - square_path_[current_index_]).norm() < tolerance_)
      {
        current_index_ = (current_index_ + 1) % square_path_.size();
      }
      next_pos_and_yaw_.head<3>() = square_path_[current_index_];

      // compute local path
      bool local_planner_flag = false;
      local_planner_flag = path_planner_ptr_->getPotentialFieldPath(current_state_.head<3>(), next_pos_and_yaw_.head<3>(), local_path_);
      if (!local_planner_flag)
      {
        // RCLCPP_WARN(node_->get_logger(), "Local path planning failed, hover at current position");
        next_pos_and_yaw_.head<3>() = current_state_.head<3>();
        local_path_.clear();
        local_path_.push_back(current_state_.head<3>());
      }

      // RCLCPP_INFO_STREAM(node_->get_logger(), "local path size: " << local_path_.size() << ", preview: " << vector3dPreview(local_path_));

      next_pos_and_yaw_(3) = 0.0; // TODO disable yaw change for now
      std::vector<Eigen::VectorXd> path9d = pathTo9D(local_path_, current_state_(8), next_pos_and_yaw_(3));

      // compute the next auxiliary target reference
      // TODO currently use the current state, later change to the last predicted state from MPC
      // TODO If the local path is executed every iteration, the s needs to start from 0 every time
      double prior_s = 0.0;

      std::tie(s_, ref_state_) = governor_ptr_->getGovernorRef(path9d, current_state_, prior_s);

      // RCLCPP_INFO(node_->get_logger(), "cur pos and yaw: (%.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f, %.3f)", current_state_(0), current_state_(1), current_state_(2), current_state_(3), current_state_(4), current_state_(5), current_state_(6), current_state_(7), current_state_(8));
      // RCLCPP_INFO(node_->get_logger(), "next_pos_and_yaw_: (%.3f, %.3f, %.3f, %.3f)", next_pos_and_yaw_(0), next_pos_and_yaw_(1), next_pos_and_yaw_(2), next_pos_and_yaw_(3));
      double path_percentage;
      if (path9d.size() > 1)
        path_percentage = s_ / (path9d.size() - 1) * 100.0;
      // RCLCPP_INFO(node_->get_logger(), "governor output: path_percentage: %.3f %%", path_percentage);
      // RCLCPP_INFO(node_->get_logger(), "ref pos: (%.3f, %.3f, %.3f,%.3f)", ref_state_(0), ref_state_(1), ref_state_(2), ref_state_(8));

      // ref_state_(0) = next_pos_and_yaw_(0);
      // ref_state_(1) = next_pos_and_yaw_(1);
      // ref_state_(2) = next_pos_and_yaw_(2);
      // ref_state_(8) = next_pos_and_yaw_(3);
      // ref_state_(0) = 1.0;
      // ref_state_(1) = 2.0;
      // ref_state_(2) = 5.0;
      // ref_state_(8) = 0.0;
      // ctrl_cmd_ = controller_ptr_->getLQRCommand(current_state_, ref_state_);

      const auto MPC_start = std::chrono::steady_clock::now();
      ctrl_cmd_ = controller_ptr_->getMPCCommand(current_state_, ref_state_);
      const auto MPC_end = std::chrono::steady_clock::now();
      const double MPC_duration = std::chrono::duration<double>(MPC_end - MPC_start).count();
      MPC_average_time = (MPC_average_time * MPC_count + MPC_duration) / (MPC_count + 1);
      // RCLCPP_INFO(node_->get_logger(), "[FSM] MPC time: %.3fms", MPC_duration * 1000.0);
      // RCLCPP_INFO(node_->get_logger(), "[FSM] MPC average time: %.3fms over %d calls", MPC_average_time * 1000.0, MPC_count + 1);
      MPC_count++;

      topic_manager_ptr_->publishThrustAndOmega(ctrl_cmd_);

      // RCLCPP_INFO(node_->get_logger(), "[FSM] 4");
      // RCLCPP_INFO(node_->get_logger(), "thrust: %.3f, p: %.3f, q: %.3f, r: %.3f", ctrl_cmd_(0), ctrl_cmd_(1), ctrl_cmd_(2), ctrl_cmd_(3));

      checkLoopTiming(loop_start);
      rate.sleep();
    }

    RCLCPP_INFO(node_->get_logger(), "[FSM] Stopped");
  }

  bool ControllerManager::handleNewTargetState()
  {
    next_pos_and_yaw_ = topic_manager_ptr_->getNewTarget();
    bool global_planner_flag = true;
    if (global_planner_flag)
    {
      topic_manager_ptr_->setNewTargetFlag(false);
      return true;
    }
    return false;
  }

  void ControllerManager::handleIdleState() {}
  void ControllerManager::handleExecutingState() {}
  void ControllerManager::handleSafetyHoveringState() {}
  void ControllerManager::handleLandingState() {}

  Eigen::VectorXd ControllerManager::convertToState(const ctrl_manager::OdomWorld& odom_world)
  {
    Eigen::VectorXd odom_vec(9);
    odom_vec.head<3>() = odom_world.odom_pos;                                                     // position
    odom_vec.segment<3>(3) = odom_world.odom_vel;                                                 // velocity
    odom_vec.tail<3>() = odom_world.odom_orient.toRotationMatrix().canonicalEulerAngles(0, 1, 2); // roll, pitch, yaw
    return odom_vec;
  }

  void ControllerManager::checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start)
  {
    if (ctrl_freq_ == 0)
    {
      RCLCPP_WARN(node_->get_logger(), "[FSM] Control frequency is set to 0Hz, skipping timing check");
      return;
    }
    const double period_s = 1.0 / ctrl_freq_;

    const auto loop_end = std::chrono::steady_clock::now();
    const double loop_time_s = std::chrono::duration<double>(loop_end - loop_start).count();
    const double utilization = loop_time_s / period_s;

    if (utilization >= 1.0)
    {
      // RCLCPP_WARN(node_->get_logger(),
      //             "[FSM] Loop took %.3fms (period %.3fms) — OVERRUN",
      //             loop_time_s * 1000.0, period_s * 1000.0);
      current_status_ = ctrl_manager::NEW_TARGET; // TODO update to safety hovering state once implemented
    }
    else
    {
      // RCLCPP_INFO(node_->get_logger(),
      //             "[FSM] Loop at %.0f%% of budget (%.3f / %.3f ms)",
      //             utilization * 100.0, loop_time_s * 1000.0, period_s * 1000.0);
    }
  }

  void ControllerManager::printCurrentTime()
  {
    auto now = std::chrono::system_clock::now();
    auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
    auto in_time_t = std::chrono::system_clock::to_time_t(now);
    std::stringstream ss;
    ss << std::put_time(std::localtime(&in_time_t), "%Y-%m-%d %H:%M:%S") << '.' << std::setfill('0') << std::setw(3) << ms.count();
    RCLCPP_INFO(node_->get_logger(), "[FSM] now: %s", ss.str().c_str());
  }

  std::string ControllerManager::vector3dPreview(const std::vector<Eigen::Vector3d>& v, size_t head, size_t tail)
  {
    std::ostringstream oss;
    size_t n = v.size();
    oss << "[";

    if (n <= head + tail)
    {
      for (size_t i = 0; i < n; ++i)
      {
        oss << "(" << v[i].x() << ", " << v[i].y() << ", " << v[i].z() << ")";
        if (i + 1 < n) oss << ", ";
      }
    }
    else
    {
      // Head
      for (size_t i = 0; i < head; ++i)
      {
        oss << "(" << v[i].x() << ", " << v[i].y() << ", " << v[i].z() << "), ";
      }
      oss << "... , ";
      // Tail
      for (size_t i = n - tail; i < n; ++i)
      {
        oss << "(" << v[i].x() << ", " << v[i].y() << ", " << v[i].z() << ")";
        if (i + 1 < n) oss << ", ";
      }
    }
    oss << "]";
    return oss.str();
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

    auto angleDiff = [](double a, double b)
    {
      double d = b - a;
      while (d < -M_PI)
        d += 2 * M_PI;
      while (d > M_PI)
        d -= 2 * M_PI;
      return d;
    };

    double delta_yaw = angleDiff(yaw_start, yaw_target);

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

// code stolen from Eigen 3.4.90;
// a tutorial on extending Eigen can be found at
// https://libeigen.gitlab.io/eigen/docs-nightly/TopicCustomizing_Plugins.html
namespace Eigen
{
  template <typename Derived>
  EIGEN_DEVICE_FUNC inline Matrix<typename MatrixBase<Derived>::Scalar, 3, 1> MatrixBase<Derived>::canonicalEulerAngles(Index a0, Index a1, Index a2) const
  {
    using std::atan2;
    EIGEN_STATIC_ASSERT_MATRIX_SPECIFIC_SIZE(Derived, 3, 3)
    Matrix<Scalar, 3, 1> res;

    const Index odd = ((a0 + 1) % 3 == a1) ? 0 : 1;
    const Index i = a0;
    const Index j = (a0 + 1 + odd) % 3;
    const Index k = (a0 + 2 - odd) % 3;

    if (a0 == a2)
    {
      Scalar s2 = numext::hypot(coeff(j, i), coeff(k, i));
      if (odd)
      {
        res[0] = atan2(coeff(j, i), coeff(k, i));
        res[1] = atan2(s2, coeff(i, i));
      }
      else
      {
        res[0] = atan2(-coeff(j, i), -coeff(k, i));
        res[1] = -atan2(s2, coeff(i, i));
      }
      Scalar s1 = numext::sin(res[0]);
      Scalar c1 = numext::cos(res[0]);
      res[2] = atan2(c1 * coeff(j, k) - s1 * coeff(k, k), c1 * coeff(j, j) - s1 * coeff(k, j));
    }
    else
    {
      res[0] = atan2(coeff(j, k), coeff(k, k));
      Scalar c2 = numext::hypot(coeff(i, i), coeff(i, j));
      res[1] = atan2(-coeff(i, k), c2);
      Scalar s1 = numext::sin(res[0]);
      Scalar c1 = numext::cos(res[0]);
      res[2] = atan2(s1 * coeff(k, i) - c1 * coeff(j, i), c1 * coeff(j, j) - s1 * coeff(k, j));
    }
    if (!odd)
      res = -res;

    return res;
  }
} // namespace Eigen