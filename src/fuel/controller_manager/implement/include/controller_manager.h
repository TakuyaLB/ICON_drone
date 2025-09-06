#pragma once

#define EIGEN_MATRIXBASE_PLUGIN "canonical_euler_angles.h"

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "controller/controller_api.h"
#include "controller_manager/service_manager.h"
#include "controller_manager/topic_manager.h"
#include "controller_manager_types.h"
#include "governor/governor_api.h"
#include "path_planner/path_planner_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"

namespace ctrl_manager
{
  class ControllerManager
  {
  public:
    ControllerManager(std::shared_ptr<rclcpp::Node> node, const utilities::AllParams& params);
    void startControlLoop();
    void start();
    void stop();

  private:
    void handleIdleState();
    bool handleNewTargetState();
    void handleExecutingState();
    void handleSafetyHoveringState();
    void handleLandingState();
    Eigen::VectorXd convertToState(const ctrl_manager::OdomWorld& odom_world);
    void checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start);
    void printCurrentTime();
    std::string vector3dPreview(const std::vector<Eigen::Vector3d>& v, size_t head = 5, size_t tail = 5);
    std::vector<Eigen::VectorXd> pathTo9D(const std::vector<Eigen::Vector3d>& path,
                                          double yaw_start,
                                          double yaw_target);

  private:
    // Node reference
    std::shared_ptr<rclcpp::Node> node_;

    // Thread control
    std::thread ctrl_thread_;
    std::atomic<bool> running_flag_;
    double ctrl_freq_ = 10.0; // TODO set with yaml loader

    // State
    std::atomic<ctrl_manager::Status> current_status_;
    Eigen::Vector4d next_pos_and_yaw_; // position, yaw
    ctrl_manager::OdomWorld odom_world_;
    Eigen::VectorXd current_state_;            // position, position_dot, roll, pitch, yaw
    std::vector<Eigen::Vector3d> global_path_; // position and yaw
    std::vector<Eigen::Vector3d> local_path_;
    std::vector<Eigen::Vector3d> square_path_;
    size_t current_index_ = 0;
    double tolerance_ = 0.30;   // waypoint switching tolerance in meters
    double s_;                  // auxiliary target reference
    Eigen::VectorXd ref_state_; // the equalibrium state at the reference
    Eigen::VectorXd optimal_decision_var_;
    Eigen::Vector4d ctrl_cmd_;

    // Library instances
    std::shared_ptr<TopicManager> topic_manager_ptr_;
    // std::unique_ptr<TopicManager> topic_manager_ptr_; // TODO
    std::shared_ptr<ServiceManager> service_manager_ptr_;
    std::shared_ptr<VoxelMap> voxel_map_ptr_;
    std::uint64_t last_used_map_version_{0}; // Versioning for freshness checks
    std::shared_ptr<PathPlanner> path_planner_ptr_;
    std::shared_ptr<Controller> controller_ptr_;
    std::shared_ptr<Governor> governor_ptr_;
  };

} // namespace ctrl_manager
