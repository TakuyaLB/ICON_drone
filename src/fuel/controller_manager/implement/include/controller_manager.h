#pragma once

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <limits>
#include <memory>
#include <mutex>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <thread>

#include "actor_trajectory.h"
#include "controller/controller_api.h"
#include "controller_manager/map_visual.h"
#include "controller_manager/service_manager.h"
#include "controller_manager/topic_manager.h"
#include "controller_manager_types.h"
#include "dsm/dsm_api.h"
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
    void handleTaskCompleteState();
    void handleLandingState();
    void hover(std::atomic<bool>& flag, double t_gov = 0.0, double t_mpc = 0.0);
    bool selectLocalGoal(const Eigen::Vector3d& current_pos, Eigen::Vector3d& local_goal, std::vector<Eigen::Vector3d>& local_path_out);
    void updateEscapeState(const Eigen::Vector3d& current_pos);
    bool selectEscapeGoal(const Eigen::Vector3d& current_pos, Eigen::Vector3d& local_goal, std::vector<Eigen::Vector3d>& local_path_out);
    double normalizeYaw(double yaw);
    double wrapTargetYaw(double target_yaw, double current_yaw);
    void checkLoopTiming(const std::chrono::time_point<std::chrono::steady_clock>& loop_start, double freq, const char* label, bool detailed = false);
    void checkLatchRelease(utilities::PlanResult gp_result);
    void checkLatchTimeout();
    std::string describePointValidity(const Eigen::Vector3d& pos);
    bool globalPathNeedsReplan();
    void publishAndPlot();
    void plotTraj();
    bool isPriorPathValid(const std::vector<Eigen::Vector3d>& path,
                          const std::shared_ptr<VoxelMap>& map,
                          const Eigen::Vector3d& goal) const;
    bool adoptExplorationPath(const Eigen::Vector3d& current_pos);
    double effectiveMPCMargin(const Eigen::Vector3d& current_pos);
    Eigen::VectorXd getPosAndYaw(const Eigen::VectorXd& state);
    std::vector<Eigen::VectorXd> pathTo9D(
      const std::vector<Eigen::Vector3d>& path,
      const double yaw_start,
      const double yaw_target);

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
    Eigen::Vector4d init_hover_pos_and_yaw_;
    Eigen::Vector4d next_pos_and_yaw_;                   // (pos, yaw)
    Eigen::VectorXd current_state_;                      // (pos, pos_dot, roll, pitch, yaw)
    Eigen::VectorXd ref_state_;                          // the equalibrium state at the reference
    double s_ = 0.0;                                     // how far ref_state_ is along the path
    double prior_s_ = 0.0;                               // s at the previous iteration
    double s_pct_ = 0.0;                                 // last published path-completion % (s/(N-1)*100)
    Eigen::Vector4d ctrl_cmd_;                           // output of the controller for the first optimal control input
    std::vector<Eigen::Vector3d> dyna_obstacles_shared_; // written by the map thread, guarded
    std::mutex dyna_obstacles_mtx_;
    std::vector<Eigen::Vector3d> dyna_obstacles_;  // control-thread snapshot, no locking needed
    std::vector<Eigen::Vector4d> predicted_poses_; // output of the controller for the predicted states
    std::vector<Eigen::Vector3d> global_path_;     // vector of positions
    std::vector<Eigen::Vector3d> local_path_;
    std::vector<Eigen::Vector3d> prior_global_path_;
    std::vector<Eigen::Vector3d> prior_local_path_;
    std::vector<utilities::SFCPolyhedron> sfc_polys_;
    std::vector<Eigen::VectorXd> path9d_;         // path in 9D (pos, pos_dot, attitude)
    std::vector<Eigen::Vector4d> travelled_traj_; // the traj that has been executed
    Eigen::VectorXd ref_state_hover_;
    Eigen::Vector4d prior_global_target_{Eigen::Vector4d::Zero()};
    Eigen::Vector3d local_target_{Eigen::Vector3d::Zero()};
    std::atomic<bool> global_map_flag_{false}; // whether map received successfully over ROS Service
    std::atomic<bool> local_map_flag_{false};  // whether map received successfully over ROS Service
    std::atomic<bool> use_local_map_{false};   // whether to use local map
    std::atomic<bool> global_path_flag_{false};
    std::atomic<bool> global_replan_requested_{false};
    std::atomic<bool> need_replan_global_{true};
    std::atomic<bool> need_replan_local_{true};
    std::atomic<bool> first_time_map_fail_flag_{true};
    std::atomic<bool> first_time_current_pos_invalid_flag_{true};
    std::atomic<bool> first_time_global_planner_fail_flag_{true};
    std::atomic<bool> first_time_local_planner_fail_flag_{true};
    std::atomic<bool> first_time_controller_fail_flag_{true};
    std::atomic<bool> first_time_task_complete_flag_{true};
    std::atomic<bool> current_pos_valid_flag_{true};
    std::atomic<bool> MPC_flag_{false}; // whether the last MPC optimization was successful

    std::chrono::steady_clock::time_point loop_start_; // start of the current control cycle
    double sfc_timer_ = 0.0;
    double governor_timer_ = 0.0;
    double controller_timer_ = 0.0;
    int count_gazebo_ready_ = 0;
    int count_init_rotation_ = 0;
    double dist_to_obs_ = 0.0;
    double escape_margin_ = 0.0;
    double escape_exit_clearance_ = 0.0; // escape ends here, not at escape_margin_, to give the mode hysteresis
    double MPC_safety_margin_ = 0.0;     // live hard-constraint bound, recomputed each cycle
    size_t last_local_target_idx_ = 0;
    bool escaping_ = false;
    double repulsion_weight_after_init_ = 0.0; // repulsion weight after rotational init for mapping the surrounding
    double MPC_safety_margin_max_ = 0.0;       // the bound to enforce when clearance allows
    double MPC_safety_margin_gap_ = 0.0;       // slack below current clearance, so the bound is strictly satisfiable now
    double MPC_safety_margin_min_ = 0.0;       // lowest the bound may be relaxed to; > 0, as SDF >= 0 holds even inside obstacles
    double repulsion_weight_ = 0.0;            // repulsion weight for MPC obstacle repulsion cost
    bool use_exploration_path_ = false;        // prefer exploration's route; global_planner_choice_ is the fallback
    std::string global_planner_choice_;
    std::string local_planner_choice_; // which path planner to use: "rrt", "rrt_star", "astar", "potential_field", etc.

    double ctrl_freq_;
    double global_map_update_freq_;
    double local_map_update_freq_;
    double global_plan_freq_;
    std::chrono::steady_clock::time_point last_global_eval_time_;
    std::string last_global_replan_reason_;
    double tolerance_ = 0.1;                   // waypoint switching tolerance (unit: meter)
    double path_planner_goal_tolerance_ = 0.1; // how far a planned path may stop short of its goal (m)
    Eigen::IOFormat row_format_;               // format for row vectors
    bool latch_target_until_reached_ = false;
    Eigen::Vector4d latched_target_{Eigen::Vector4d::Zero()};
    bool has_latched_target_ = false;
    std::vector<Eigen::Vector3d> pending_exploration_path_;
    bool global_path_from_exploration_ = false; // for visualisation
    double latch_release_timeout_s_ = 0.0;
    double latch_progress_epsilon_m_ = 0.0;
    double latch_progress_epsilon_rad_ = 0.0;
    std::chrono::steady_clock::time_point last_progress_time_;
    double best_dist_to_target_ = std::numeric_limits<double>::max();
    double best_yaw_err_to_target_ = std::numeric_limits<double>::max();
    double travelled_traj_plot_min_spacing_ = 0.05;
    size_t travelled_traj_plot_max_points_ = 4000;
    double travelled_traj_vis_freq_ = 2.0;
    std::chrono::steady_clock::time_point last_travelled_traj_vis_time_;

    // pointers to other modules/data
    // TODO decide on whether to use shared_ptr or unique_ptr
    std::shared_ptr<ActorTrajectory> actor_trajectory_ptr_;
    std::shared_ptr<TopicManager> topic_manager_ptr_;
    std::shared_ptr<ServiceManager> service_manager_ptr_;
    std::shared_ptr<VoxelMap> voxel_map_ptr_;
    std::shared_ptr<VoxelMap> local_voxel_map_ptr_;
    std::shared_ptr<MapVisual> map_visual_ptr_;
    std::shared_ptr<PathPlanner> global_path_planner_ptr_;
    std::shared_ptr<PathPlanner> local_path_planner_ptr_;
    std::shared_ptr<SafeFlightCorridor> sfc_ptr_;
    std::shared_ptr<DynamicSafetyMargin> dsm_ptr_;
    std::shared_ptr<Controller> controller_ptr_;
    std::shared_ptr<Governor> governor_ptr_;
  };

} // namespace ctrl_manager
