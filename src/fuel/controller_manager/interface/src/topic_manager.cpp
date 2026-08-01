#include "controller_manager/topic_manager.h"

#include <stdexcept>

namespace ctrl_manager
{
  TopicManager::TopicManager(std::shared_ptr<rclcpp::Node> node) : node_(node)
  {
    next_pos_and_yaw_sub_ = node_->create_subscription<quadrotor_msgs::msg::NextPosAndYaw>(
      "/planning/next_pos_and_yaw", rclcpp::QoS(10),
      std::bind(&TopicManager::nextPosAndYawCallback, this, std::placeholders::_1));

    exploration_finished_sub_ = node_->create_subscription<std_msgs::msg::Empty>(
      "/exploration/finished", rclcpp::QoS(10),
      [this](const std_msgs::msg::Empty::SharedPtr) { exploration_finished_ = true; });

    px4_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
      "/odom", rclcpp::QoS(10),
      std::bind(&TopicManager::px4OdomCallback, this, std::placeholders::_1));

    // Fail safe: when unconfigured, use onboard EKF odom (works on hardware).
    node_->get_parameter_or("controller_use_gazebo_odom", controller_use_gazebo_odom_, false);
    RCLCPP_INFO(node_->get_logger(), "[TopicManager] odom source: %s",
                controller_use_gazebo_odom_ ? "Gazebo ground-truth" : "PX4 EKF2");

    // Only subscribe to Gazebo odom when we actually consume it (sim).
    if (controller_use_gazebo_odom_) {
      std::string gazebo_odom_topic;
      if (!node_->get_parameter("gazebo_odom_topic", gazebo_odom_topic)) {
        RCLCPP_FATAL(node_->get_logger(),
                     "controller_use_gazebo_odom=true but gazebo_odom_topic is not set");
        throw std::runtime_error("missing required parameter gazebo_odom_topic");
      }
      gazebo_odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        gazebo_odom_topic, rclcpp::QoS(10),
        std::bind(&TopicManager::gazeboOdomCallback, this, std::placeholders::_1));
    }

    thrust_omega_pub_ = node_->create_publisher<quadrotor_msgs::msg::ThrustAndOmega>(
      "/ctrl_cmd/thrust_omega", rclcpp::QoS(10).reliable());

    debug_pub_ = node_->create_publisher<std_msgs::msg::Float64MultiArray>("/pathfg/debug", rclcpp::QoS(10));

    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/agent", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/travel_traj", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/planned_path", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/next_pos_and_yaw", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/predicted_poses", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/auxi_ref", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/global_path", 10));
    traj_pub_.push_back(node_->create_publisher<visualization_msgs::msg::Marker>("/ctrl_cmd/local_target", 10));

    // waypoint_pub_ = node_->create_publisher<quadrotor_msgs::msg::NextPosAndYaw>(
    //   "/waypoint_from_controller_manager", rclcpp::QoS(10).reliable());
  }

  // Packs one per-cycle record for offline plotting. Layout (28 doubles):
  //   [0]   t (s)
  //   [1]   e = ||x - x_ref||  (tracking error)
  //   [2]   s  (governor progress)
  //   [3..11]  x   = (px,py,pz, vx,vy,vz, roll,pitch,yaw)
  //   [12..20] x_ref (same order)
  //   [21]  thrust
  //   [22..24] omega (x,y,z)
  //   [25]  t_governor (ms)
  //   [26]  t_mpc (ms)
  //   [27]  t_total (ms, whole control cycle up to the viz section)
  void TopicManager::publishDebug(const Eigen::VectorXd& state, const Eigen::VectorXd& ref_state,
                                  double s, const Eigen::Vector4d& ctrl_cmd,
                                  double t_governor_ms, double t_mpc_ms, double t_total_ms) const
  {
    std_msgs::msg::Float64MultiArray msg;
    msg.data.reserve(28);
    msg.data.push_back(node_->now().seconds());
    msg.data.push_back((state - ref_state).norm());
    msg.data.push_back(s);
    for (int i = 0; i < state.size(); ++i)
      msg.data.push_back(state(i));
    for (int i = 0; i < ref_state.size(); ++i)
      msg.data.push_back(ref_state(i));
    for (int i = 0; i < ctrl_cmd.size(); ++i)
      msg.data.push_back(ctrl_cmd(i));
    msg.data.push_back(t_governor_ms);
    msg.data.push_back(t_mpc_ms);
    msg.data.push_back(t_total_ms);
    debug_pub_->publish(msg);
  }

  void TopicManager::nextPosAndYawCallback(const quadrotor_msgs::msg::NextPosAndYaw::SharedPtr msg)
  {
    new_target_flag_ = true;
    std::lock_guard<std::mutex> lock(task_mutex_);
    next_pos_and_yaw_ << msg->position.x, msg->position.y, msg->position.z, msg->yaw;
    next_path_.clear();
    next_path_.reserve(msg->path.size());
    for (const auto& p : msg->path)
      next_path_.emplace_back(p.x, p.y, p.z);
  }

  void TopicManager::px4OdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    px4_odom_.odom_pos(0) = msg->pose.pose.position.x;
    px4_odom_.odom_pos(1) = msg->pose.pose.position.y;
    px4_odom_.odom_pos(2) = msg->pose.pose.position.z;

    px4_odom_.odom_vel(0) = msg->twist.twist.linear.x;
    px4_odom_.odom_vel(1) = msg->twist.twist.linear.y;
    px4_odom_.odom_vel(2) = msg->twist.twist.linear.z;

    px4_odom_.odom_orient.w() = msg->pose.pose.orientation.w;
    px4_odom_.odom_orient.x() = msg->pose.pose.orientation.x;
    px4_odom_.odom_orient.y() = msg->pose.pose.orientation.y;
    px4_odom_.odom_orient.z() = msg->pose.pose.orientation.z;

    px4_odom_.odom_angular_rate(0) = msg->twist.twist.angular.x;
    px4_odom_.odom_angular_rate(1) = msg->twist.twist.angular.y;
    px4_odom_.odom_angular_rate(2) = msg->twist.twist.angular.z;
  }

  void TopicManager::gazeboOdomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    gazebo_odom_.odom_pos(0) = msg->pose.pose.position.x;
    gazebo_odom_.odom_pos(1) = msg->pose.pose.position.y;
    gazebo_odom_.odom_pos(2) = msg->pose.pose.position.z;

    gazebo_odom_.odom_orient.w() = msg->pose.pose.orientation.w;
    gazebo_odom_.odom_orient.x() = msg->pose.pose.orientation.x;
    gazebo_odom_.odom_orient.y() = msg->pose.pose.orientation.y;
    gazebo_odom_.odom_orient.z() = msg->pose.pose.orientation.z;

    // Gazebo twist.linear is body-frame FLU; rotate to world frame for the MPC
    Eigen::Vector3d body_vel(msg->twist.twist.linear.x,
                             msg->twist.twist.linear.y,
                             msg->twist.twist.linear.z);
    gazebo_odom_.odom_vel = gazebo_odom_.odom_orient.toRotationMatrix() * body_vel;

    gazebo_odom_.odom_angular_rate(0) = msg->twist.twist.angular.x;
    gazebo_odom_.odom_angular_rate(1) = msg->twist.twist.angular.y;
    gazebo_odom_.odom_angular_rate(2) = msg->twist.twist.angular.z;
  }

  bool TopicManager::getNewTargetFlag() const
  {
    return new_target_flag_.load();
  }

  bool TopicManager::isExplorationFinished() const
  {
    return exploration_finished_.load();
  }

  void TopicManager::setNewTargetFlag(const bool& new_target_flag)
  {
    new_target_flag_.store(new_target_flag);
  }

  Eigen::Vector4d TopicManager::getNewTarget(std::vector<Eigen::Vector3d>& path_out) const
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    path_out = next_path_;
    return next_pos_and_yaw_;
  }

  Eigen::VectorXd TopicManager::getOdom() const
  {
    std::lock_guard<std::mutex> lock(task_mutex_);
    Eigen::VectorXd px4_odom = convertToState(px4_odom_);
    Eigen::VectorXd gazebo_odom = convertToState(gazebo_odom_);
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000,
                         "gz odom: pos(%.2f,%.2f,%.2f) vel(%.2f,%.2f,%.2f) rpy(%.3f,%.3f,%.3f) angvel(%.2f,%.2f,%.2f)",
                         gazebo_odom(0), gazebo_odom(1), gazebo_odom(2),
                         gazebo_odom(3), gazebo_odom(4), gazebo_odom(5),
                         gazebo_odom(6), gazebo_odom(7), gazebo_odom(8), gazebo_odom(9), gazebo_odom(10), gazebo_odom(11));
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 10000, "px4 odom: pos(%.2f,%.2f,%.2f) vel(%.2f,%.2f,%.2f) rpy(%.3f,%.3f,%.3f) angvel(%.2f,%.2f,%.2f)",
                         px4_odom(0), px4_odom(1), px4_odom(2),
                         px4_odom(3), px4_odom(4), px4_odom(5),
                         px4_odom(6), px4_odom(7), px4_odom(8), px4_odom(9), px4_odom(10), px4_odom(11));
    // Return only [pos, velocity, Euler angles] (indices 0..8). The body-frame angular velocity (9..11) is not in use.
    return controller_use_gazebo_odom_ ? gazebo_odom.head<9>() : px4_odom.head<9>();
  }

  void TopicManager::publishThrustAndOmega(const Eigen::Vector4d& ctrl_cmd) const
  {
    quadrotor_msgs::msg::ThrustAndOmega msg;
    msg.thrust = ctrl_cmd(0);
    msg.omega_x = ctrl_cmd(1);
    msg.omega_y = ctrl_cmd(2);
    msg.omega_z = ctrl_cmd(3);
    thrust_omega_pub_->publish(msg);
  }

  // Pack an OdomWorld into the 12-D state vector.
  //   [0..2]  position (world ENU)
  //   [3..5]  linear velocity (world ENU)
  //   [6..8]  orientation as roll, pitch, yaw (Euler angles, rad) (world ENU)
  //   [9..11] BODY-frame angular velocity = gyro rates (p, q, r) — NOT Euler-angle rates.
  // Only the first 9 are consumed by the controller (getOdom() returns head<9>()); 9..11 are populated for logging/future use only.
  Eigen::VectorXd TopicManager::convertToState(const ctrl_manager::OdomWorld& odom_world) const
  {
    Eigen::VectorXd odom_vec(12);
    odom_vec.head<3>() = odom_world.odom_pos;     // position (world ENU)
    odom_vec.segment<3>(3) = odom_world.odom_vel; // linear velocity (world ENU)
    Eigen::Matrix3d rot_matrix = odom_world.odom_orient.toRotationMatrix();
    Eigen::Vector3d yaw_pitch_roll = rot_matrix.canonicalEulerAngles(2, 1, 0);
    Eigen::Vector3d roll_pitch_yaw =
      Eigen::Vector3d{yaw_pitch_roll(2), yaw_pitch_roll(1), yaw_pitch_roll(0)};
    odom_vec.segment<3>(6) = roll_pitch_yaw;               // Euler angles (rad)
    odom_vec.segment<3>(9) = odom_world.odom_angular_rate; // body-frame gyro rates (p,q,r), unused
    return odom_vec;
  }

  void TopicManager::displayTrajWithColor(
    std::vector<Eigen::Vector4d>& path,
    double resolution,
    const Eigen::Vector4d color,
    int id,
    int pub_type,
    bool show_yaw)
  {
    // ===== Sphere list for trajectory points =====
    visualization_msgs::msg::Marker mk;
    mk.header.frame_id = "world";
    mk.header.stamp = node_->now();
    mk.ns = "trajectory";
    mk.id = id;
    mk.type = visualization_msgs::msg::Marker::SPHERE_LIST;
    mk.action = visualization_msgs::msg::Marker::ADD;
    mk.pose.orientation.w = 1.0;
    mk.color.r = color(0);
    mk.color.g = color(1);
    mk.color.b = color(2);
    mk.color.a = color(3);
    mk.scale.x = resolution;
    mk.scale.y = resolution;
    mk.scale.z = resolution;

    geometry_msgs::msg::Point pt;
    mk.points.reserve(path.size());
    for (auto& p : path) {
      pt.x = p(0);
      pt.y = p(1);
      pt.z = p(2);
      mk.points.push_back(pt);
    }
    traj_pub_[pub_type]->publish(mk);

    if (!show_yaw) return;

    // ----- Stick (yaw direction) visualization -----
    visualization_msgs::msg::Marker dir_mk;
    dir_mk.header = mk.header;
    dir_mk.ns = "yaw_direction";
    dir_mk.id = id + 1000; // unique ID
    dir_mk.type = visualization_msgs::msg::Marker::LINE_LIST;
    dir_mk.action = visualization_msgs::msg::Marker::ADD;
    dir_mk.color = mk.color;
    dir_mk.scale.x = resolution * 0.1; // line thickness

    dir_mk.points.clear();
    dir_mk.points.reserve(path.size() * 2);

    double stick_len = resolution * 3.0; // length of the direction stick

    for (auto& p : path) {
      geometry_msgs::msg::Point start, end;
      start.x = p(0);
      start.y = p(1);
      start.z = p(2);

      double yaw = p(3);
      end.x = start.x + stick_len * cos(yaw);
      end.y = start.y + stick_len * sin(yaw);
      end.z = start.z;

      dir_mk.points.push_back(start);
      dir_mk.points.push_back(end);
    }

    traj_pub_[pub_type]->publish(dir_mk);
  }

} // namespace ctrl_manager

// code borrowed from Eigen 3.4.90;
// a tutorial on extending Eigen can be found at
// https://libeigen.gitlab.io/eigen/docs-nightly/TopicCustomizing_Plugins.html
namespace Eigen
{
  template <typename Derived>
  EIGEN_DEVICE_FUNC inline Matrix<typename MatrixBase<Derived>::Scalar, 3, 1>
  MatrixBase<Derived>::canonicalEulerAngles(Index a0, Index a1, Index a2) const
  {
    using std::atan2;
    EIGEN_STATIC_ASSERT_MATRIX_SPECIFIC_SIZE(Derived, 3, 3)
    Matrix<Scalar, 3, 1> res;

    const Index odd = ((a0 + 1) % 3 == a1) ? 0 : 1;
    const Index i = a0;
    const Index j = (a0 + 1 + odd) % 3;
    const Index k = (a0 + 2 - odd) % 3;

    if (a0 == a2) {
      Scalar s2 = numext::hypot(coeff(j, i), coeff(k, i));
      if (odd) {
        res[0] = atan2(coeff(j, i), coeff(k, i));
        res[1] = atan2(s2, coeff(i, i));
      } else {
        res[0] = atan2(-coeff(j, i), -coeff(k, i));
        res[1] = -atan2(s2, coeff(i, i));
      }
      Scalar s1 = numext::sin(res[0]);
      Scalar c1 = numext::cos(res[0]);
      res[2] = atan2(c1 * coeff(j, k) - s1 * coeff(k, k), c1 * coeff(j, j) - s1 * coeff(k, j));
    } else {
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