#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <thread>

#include "actor_trajectory.h"
#include "controller/controller_api.h"
#include "controller_manager/map_visual.h"
#include "controller_manager/service_manager.h"
#include "controller_manager/topic_manager.h"
#include "controller_manager_types.h"
#include "governor/governor_api.h"
#include "path_planner/path_planner_api.h"
#include "safe_flight_corridor/safe_flight_corridor_api.h"
#include "utilities/common_types.h"
#include "utilities/voxel_map.h"

namespace ctrl_manager
{
  class ControllerManager
  {
  public:
    ControllerManager(std::shared_ptr<rclcpp::Node> node, const utilities::AllParams& params);
    void start();
    void stop();

  private:
    void startControlLoop();
    void startMapUpdateLoop();
    void startLocalMapUpdateLoop();
    void handleInitState();
    bool handleNewTargetState();
    void handleExecutingState();
    void handleSafetyHoveringState();
    void handleLandingState();
    void hover(std::atomic<bool>& flag);
    bool checkInsideMap(Eigen::Vector3d pos);
    double normalizeYaw(double yaw);
    double wrapTargetYaw(double target_yaw, double current_yaw);
    void checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start, double control_freq);
    void printCurrentTime();
    void plotTraj();
    bool checkOccupancy(const Eigen::VectorXd& position, const std::string& caller = "");
    void checkCollision();
    Eigen::VectorXd getPosAndYaw(const Eigen::VectorXd& state);
    std::vector<Eigen::VectorXd> pathTo9D(
      const std::vector<Eigen::Vector3d>& path,
      const double yaw_start,
      const double yaw_target);

    void visualizeSFC(const std::vector<utilities::SFCPolyhedron>& sfcPolysWithInterior);

  private:
    std::shared_ptr<rclcpp::Node> node_;

    // threads
    std::thread ctrl_thread_;
    std::thread map_thread_;
    std::thread local_map_thread_;

    // current status and state
    std::atomic<bool> running_flag_{false};
    std::atomic<ctrl_manager::Status> current_status_{ctrl_manager::INIT};
    double agent_size_ = 0.0;
    Eigen::Vector4d next_pos_and_yaw_;             // (pos, yaw)
    Eigen::VectorXd current_state_;                // (pos, pos_dot, roll, pitch, yaw)
    Eigen::VectorXd ref_state_;                    // the equalibrium state at the reference
    double s_ = 0.0;                               // how far ref_state_ is along the path
    double prior_s_ = 0.0;                         // s at the previous iteration
    Eigen::Vector4d ctrl_cmd_;                     // output of the controller for the first optimal control input
    std::vector<Eigen::Vector3d> dyna_obstacles_;  // positions of dynamic obstacles
    std::vector<Eigen::Vector4d> predicted_poses_; // output of the controller for the predicted states
    size_t current_index_ = 0;                     // current index into square_path_
    size_t map_version_ = 0;                       // versioning for freshness checks
    std::vector<Eigen::Vector3d> global_path_;     // vector of positions
    std::vector<Eigen::Vector3d> local_path_;
    std::vector<utilities::SFCPolyhedron> sfc_polys_;
    std::vector<Eigen::VectorXd> path9d_;           // local path in 9D (pos, pos_dot, attitude)
    std::vector<Eigen::Vector3d> prior_local_path_; // local path from previous planning cycle
    std::vector<Eigen::Vector4d> travelled_traj_;   // the traj that has been executed
    Eigen::VectorXd ref_state_hover_;
    Eigen::Vector4d prior_target_{Eigen::Vector4d::Zero()}; // target from last planning cycle (for change detection)
    size_t prior_map_version_for_plan_ = 0;                 // map version when the current path was planned
    std::atomic<bool> map_flag_{false};
    std::atomic<bool> local_map_flag_{false};
    bool gazebo_ready_flag_ = false;
    bool local_planner_flag_ = false;
    bool prior_planner_flag_ = false;
    std::atomic<bool> first_time_map_fail_flag_{true};
    std::atomic<bool> first_time_current_pos_invalid_flag_{true};
    std::atomic<bool> first_time_planner_fail_flag_{true};
    std::atomic<bool> first_time_controller_fail_flag_{true};
    std::atomic<bool> current_pos_valid_flag_{true};
    bool prior_controller_flag_ = false;
    bool MPC_flag_ = false;        // whether the last MPC optimization was successful
    bool print_time_flag_ = false; // whether to print timing information
    double path_planning_timer_ = 0.0;
    double governor_timer_ = 0.0;
    double controller_timer_ = 0.0;
    int count_gazebo_ready_ = 0;
    int count_init_rotation_ = 0;
    double dist_to_obs_ = 0.0;
    double MPC_safety_margin_after_init_ = 0.0; // MPC safety margin after rotational init for mapping the surrounding
    double MPC_safety_margin_ = 0.0;            // safety margin for MPC (m)
    double repulsion_weight_after_init_ = 0.0;  // repulsion weight after rotational init for mapping the surrounding
    double repulsion_weight_ = 0.0;             // repulsion weight for MPC obstacle repulsion cost
    std::string path_planner_choice_;           // which path planner to use: "rrt", "rrt_star", "astar", "potential_field"

    double ctrl_freq_;
    double global_map_update_freq_;
    double local_map_update_freq_;
    double tolerance_ = 0.1;                   // waypoint switching tolerance (unit: meter)
    int timeout_threshold_;                    // timeout threshold for component timing checks (unit: milliseconds)
    Eigen::IOFormat row_format_;               // format for row vectors
    std::vector<Eigen::Vector4d> square_path_; // vector of (pos, yaw)

    // pointers to other modules/data
    // TODO decide on whether to use shared_ptr or unique_ptr
    std::shared_ptr<ActorTrajectory> actor_trajectory_ptr_;
    std::shared_ptr<TopicManager> topic_manager_ptr_;
    std::shared_ptr<ServiceManager> service_manager_ptr_;
    std::shared_ptr<VoxelMap> voxel_map_ptr_;
    std::shared_ptr<VoxelMap> local_voxel_map_ptr_;
    std::shared_ptr<MapVisual> map_visual_ptr_;
    std::shared_ptr<PathPlanner> path_planner_ptr_;
    std::shared_ptr<SafeFlightCorridor> sfc_ptr_;
    std::shared_ptr<Controller> controller_ptr_;
    std::shared_ptr<Governor> governor_ptr_;
  };

} // namespace ctrl_manager
