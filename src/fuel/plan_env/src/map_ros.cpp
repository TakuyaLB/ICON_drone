#include <plan_env/map_ros.h>
#include <plan_env/sdf_map.h>

#include <chrono>
#include <cmath>
#include <cv_bridge/cv_bridge.h>
#include <fstream>
#include <geometry_msgs/msg/pose.hpp>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <rmw/qos_profiles.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float64.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace fast_planner
{
  using ApproxSyncPolicyImagePose = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image, nav_msgs::msg::Odometry>;
  using ApproxSyncPolicyCloudPose = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;
  using SyncPolicyFused = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image, sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;

  MapROS::MapROS()
  {
  }

  MapROS::~MapROS()
  {
  }

  void MapROS::setMap(SDFMap* map)
  {
    this->map_ = map;
  }

  static rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr debug_cloud_sub_;

  void MapROS::init()
  {
    // node_->declare_parameter("map_ros/fx", 387.229248046875);
    // node_->declare_parameter("map_ros/fy", 387.229248046875);
    // node_->declare_parameter("map_ros/cx", 321.04638671875);
    // node_->declare_parameter("map_ros/cy", 243.44969177246094);
    // node_->declare_parameter("map_ros/depth_filter_maxdist", 5.0);
    // node_->declare_parameter("map_ros/depth_filter_mindist", 0.2);
    // node_->declare_parameter("map_ros/depth_filter_margin", 2);
    // node_->declare_parameter("map_ros/k_depth_scaling_factor", 1000.0);
    // node_->declare_parameter("map_ros/skip_pixel", 2);
    // node_->declare_parameter("map_ros/esdf_slice_height", 0.3);
    // node_->declare_parameter("map_ros/visualization_truncate_height", 10.0);
    // node_->declare_parameter("map_ros/visualization_truncate_low", -2.0);
    // node_->declare_parameter("map_ros/show_occ_time", false);
    // node_->declare_parameter("map_ros/show_esdf_time", false);
    // node_->declare_parameter("map_ros/show_all_map", false);
    // node_->declare_parameter("map_ros/frame_id", std::string("world"));
    // double fx_, fy_, cx_, cy_;
    // this->node_ = node_;
    node_->get_parameter("map_ros/fx", fx_);
    node_->get_parameter("map_ros/fy", fy_);
    node_->get_parameter("map_ros/cx", cx_);
    node_->get_parameter("map_ros/cy", cy_);
    node_->get_parameter("map_ros/depth_filter_maxdist", depth_filter_maxdist_);
    node_->get_parameter("map_ros/depth_filter_mindist", depth_filter_mindist_);
    node_->get_parameter("map_ros/depth_filter_margin", depth_filter_margin_);
    node_->get_parameter("map_ros/k_depth_scaling_factor", k_depth_scaling_factor_);
    node_->get_parameter("map_ros/skip_pixel", skip_pixel_);

    node_->get_parameter("map_ros/esdf_slice_height", esdf_slice_height_);
    node_->get_parameter("map_ros/visualization_truncate_height", visualization_truncate_height_);
    node_->get_parameter("map_ros/visualization_truncate_low", visualization_truncate_low_);
    node_->get_parameter("map_ros/show_occ_time", show_occ_time_);
    node_->get_parameter("map_ros/show_esdf_time", show_esdf_time_);
    node_->get_parameter("map_ros/show_all_map", show_all_map_);
    node_->get_parameter("map_ros/frame_id", frame_id_);
    // off by default so depth/lidar drones (e.g. x500) are unaffected.
    node_->get_parameter_or("map_ros/clear_beam_misses", clear_beam_misses_, false);
    node_->get_parameter_or("map_ros/beam_naz", beam_naz_, 4);
    node_->get_parameter_or("map_ros/beam_az_min", beam_az_min_, -M_PI);
    node_->get_parameter_or("map_ros/beam_az_max", beam_az_max_, M_PI / 2.0);
    node_->get_parameter_or("map_ros/beam_az_fan_rays", beam_az_fan_rays_, 1);
    double spread_deg = 0.0;
    node_->get_parameter_or("map_ros/beam_az_half_spread_deg", spread_deg, 0.0);
    beam_az_half_spread_ = spread_deg * M_PI / 180.0;

    proj_points_.resize(640 * 480 / (skip_pixel_ * skip_pixel_));
    point_cloud_.points.resize(640 * 480 / (skip_pixel_ * skip_pixel_));
    proj_points_cnt = 0;

    local_updated_ = false;
    esdf_need_update_ = false;
    fuse_time_ = 0.0;
    esdf_time_ = 0.0;
    max_fuse_time_ = 0.0;
    max_esdf_time_ = 0.0;
    fuse_num_ = 0;
    esdf_num_ = 0;
    depth_image_.reset(new cv::Mat);

    rand_noise_ = std::normal_distribution<double>(0, 0.1);
    std::random_device rd;
    eng_ = std::default_random_engine(rd());

    using namespace std::chrono_literals;
    esdf_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MapROS::updateESDFCallback, this));
    vis_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MapROS::visCallback, this));
    vis_dist_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MapROS::visDistCallback, this));
    vis_unknown_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), std::bind(&MapROS::visUnknownCallback, this));
    map_all_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/occupancy_all", 10);
    map_local_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/occupancy_local", 10);
    map_local_inflate_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/occupancy_local_inflate", 10);
    map_dist_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/dist", 10);
    unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/unknown", 10);
    esdf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/esdf", 10);
    update_range_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/sdf_map/update_range", 10);
    depth_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/depth_cloud", 10);
    // sparse range sensor (multi-ranger) vs lidar — name the vis topic accordingly
    cloud_vis_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>(
      clear_beam_misses_ ? "/sdf_map/multiranger_cloud" : "/sdf_map/lidar_cloud", 10);
    local_occ_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/local_occupancy", 10);
    local_dist_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/local_dist", 10);
    vis_local_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), std::bind(&MapROS::publishLocalMapCubeOcc, this));

    // map_ros/sensor_mode: "depth" | "lidar" | "both"
    std::string sensor_mode;
    node_->get_parameter_or("map_ros/sensor_mode", sensor_mode, std::string("both"));
    RCLCPP_INFO(node_->get_logger(), "map_ros sensor mode: %s", sensor_mode.c_str());

    pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(
      node_, "/map_ros/pose", rmw_qos_profile_sensor_data);

    if (sensor_mode == "both") {
      RCLCPP_INFO(node_->get_logger(), "Using fused sensor callback for depth image and point cloud.");
      depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_, "/map_ros/depth", rmw_qos_profile_sensor_data);
      cloud_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(node_, "/map_ros/cloud", rmw_qos_profile_sensor_data);

      sync_fused_pose_ = std::make_shared<message_filters::Synchronizer<SyncPolicyFused>>(
        SyncPolicyFused(100), *depth_sub_, *cloud_sub_, *pose_sub_);
      sync_fused_pose_->registerCallback(std::bind(&MapROS::fusedSensorPoseCallback, this, std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
      sync_fused_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
    } else if (sensor_mode == "depth") {
      RCLCPP_INFO(node_->get_logger(), "Using depth-only callback.");
      depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_, "/map_ros/depth", rmw_qos_profile_sensor_data);
      sync_image_pose_ = std::make_shared<message_filters::Synchronizer<ApproxSyncPolicyImagePose>>(
        ApproxSyncPolicyImagePose(100), *depth_sub_, *pose_sub_);
      sync_image_pose_->registerCallback(std::bind(&MapROS::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
      sync_image_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
    } else if (sensor_mode == "lidar") {
      RCLCPP_INFO(node_->get_logger(), "Using lidar-only callback.");
      cloud_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(node_, "/map_ros/cloud", rmw_qos_profile_sensor_data);
      sync_cloud_pose_ = std::make_shared<message_filters::Synchronizer<ApproxSyncPolicyCloudPose>>(
        ApproxSyncPolicyCloudPose(100), *cloud_sub_, *pose_sub_);
      sync_cloud_pose_->registerCallback(std::bind(&MapROS::cloudPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
      sync_cloud_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
    }

    map_start_time_ = node_->now();

    // Subscribers for dynamic obstacles
    std::vector<std::string> actor_topics;
    node_->get_parameter_or("map_ros/actor_topics", actor_topics, std::vector<std::string>());

    for (size_t i = 0; i < actor_topics.size(); ++i) {
      // Actor IDs are 1-based in the callback
      int actor_id = i + 1;
      auto sub = node_->create_subscription<nav_msgs::msg::Odometry>(
        actor_topics[i], 10,
        [this, actor_id](const nav_msgs::msg::Odometry::SharedPtr msg) { this->actorPoseCallback(msg, actor_id); });
      actor_subs_.push_back(sub);
    }

    std::vector<std::string> bearing_topics;
    node_->get_parameter_or("map_ros/bearing_topics", bearing_topics, std::vector<std::string>());

    for (size_t i = 0; i < bearing_topics.size(); ++i) {
      int actor_id = i + 1;
      auto sub = node_->create_subscription<std_msgs::msg::Float64>(
        bearing_topics[i], 10,
        [this, actor_id](const std_msgs::msg::Float64::SharedPtr msg) {
          this->bearingCallback(msg, actor_id);
        });
      bearing_subs_.push_back(sub);
    }
  }

  void MapROS::actorPoseCallback(const nav_msgs::msg::Odometry::SharedPtr& msg, int actor_id)
  {
    std::string model_name = "actor_" + std::to_string(actor_id);
    geometry_msgs::msg::Pose person_pose = msg->pose.pose;
    geometry_msgs::msg::Twist person_twist = msg->twist.twist;

    map_->updateDynamicObject(model_name, person_pose, person_twist);
  }

  void MapROS::bearingCallback(const std_msgs::msg::Float64::SharedPtr& msg, int actor_id)
  {
    // The bearing is in the drone's local frame. Convert it to the world frame.
    double local_bearing = msg->data;
    // Get yaw from the Eigen quaternion representing the drone's orientation
    double drone_yaw = camera_q_.toRotationMatrix().eulerAngles(2, 1, 0)[0];
    double world_bearing = local_bearing + drone_yaw;

    // Pass the world bearing and the drone's current 2D position to the map
    map_->updateBearing(actor_id, world_bearing,
                        Eigen::Vector2d(camera_pos_.x(), camera_pos_.y()),
                        Eigen::Vector2d(camera_vel_.x(), camera_vel_.y()));
  }

  void MapROS::visCallback()
  {
    publishMapLocal();
    if (show_all_map_) {
      static double tpass = 0.0;
      tpass += 0.05; // Approximate timer period
      if (tpass > 0.1) {
        publishMapAll();
        tpass = 0.0;
      }
    }
  }

  void MapROS::visDistCallback()
  {

    if (show_all_map_) {
      static double tpass = 0.0;
      tpass += 0.05; // Approximate timer period
      if (tpass > 0.1) {
        publishMapDist();
        tpass = 0.0;
      }
    }
  }

  void MapROS::visUnknownCallback()
  {
    if (show_all_map_) {
      static double tpass = 0.0;
      tpass += 0.05; // Approximate timer period
      if (tpass > 0.1) {
        publishUnknown();
        tpass = 0.0;
      }
    }
  }

  void MapROS::updateESDFCallback()
  {
    if (!esdf_need_update_)
      return;
    auto t1 = node_->now();

    map_->updateESDF3d();
    esdf_need_update_ = false;

    auto t2 = node_->now();
    esdf_time_ += (t2 - t1).seconds();
    max_esdf_time_ = std::max(max_esdf_time_, (t2 - t1).seconds());
    esdf_num_++;
    if (show_esdf_time_)
      RCLCPP_WARN(node_->get_logger(), "ESDF t: cur: %lf, avg: %lf, max: %lf", (t2 - t1).seconds(), esdf_time_ / esdf_num_,
                  max_esdf_time_);
  }

  void MapROS::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img,
                                 const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
  {
    camera_pos_(0) = pose->pose.pose.position.x;
    camera_pos_(1) = pose->pose.pose.position.y;
    camera_pos_(2) = pose->pose.pose.position.z;
    camera_vel_(0) = pose->twist.twist.linear.x;
    camera_vel_(1) = pose->twist.twist.linear.y;
    camera_vel_(2) = pose->twist.twist.linear.z;

    if (!map_->isInMap(camera_pos_)) // exceed mapped region
      return;

    camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
                                   pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);
    cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
      (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, k_depth_scaling_factor_);
    }
    cv_ptr->image.copyTo(*depth_image_);

    auto t1 = node_->now();

    // generate point cloud, update map
    proessDepthImage();
    map_->inputPointCloud(point_cloud_, proj_points_cnt, camera_pos_);
    if (local_updated_) {
      map_->clearAndInflateLocalMap();
      esdf_need_update_ = true;
      local_updated_ = false;
    }

    auto t2 = node_->now();
    fuse_time_ += (t2 - t1).seconds();
    max_fuse_time_ = std::max(max_fuse_time_, (t2 - t1).seconds());
    fuse_num_ += 1;
    if (show_occ_time_)
      RCLCPP_WARN(node_->get_logger(), "Fusion t: cur: %lf, avg: %lf, max: %lf", (t2 - t1).seconds(), fuse_time_ / fuse_num_,
                  max_fuse_time_);
  }

  // void MapROS::cloudPoseCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
  //                                const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
  // {
  //   std::cerr << "in cloudPoseCallback. Msg shape: width=" << msg->width
  //             << ", height=" << msg->height << std::endl;
  //   camera_pos_(0) = pose->pose.pose.position.x;
  //   camera_pos_(1) = pose->pose.pose.position.y;
  //   camera_pos_(2) = pose->pose.pose.position.z;

  //   if (!map_->isInMap(camera_pos_)) // exceed mapped region
  //     return;

  //   camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
  //                                  pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);
  //   pcl::PointCloud<pcl::PointXYZ> cloud;
  //   pcl::fromROSMsg(*msg, cloud);
  //   std::cerr << "Parsed PCL cloud size: " << cloud.points.size() << std::endl;

  //   pcl::PointCloud<pcl::PointXYZ> cloud_world;
  //   cloud_world.points.reserve(cloud.points.size());
  //   Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();

  //   for (size_t i = 0; i < cloud.points.size(); ++i) {
  //     const auto& pt = cloud.points[i];
  //     // 1. Filter out NaN/Infinity points commonly produced by Gazebo sensors
  //     if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
  //       continue;

  //     // 2. Transform the point from the local sensor frame to the world frame
  //     Eigen::Vector3d pt_cur(pt.x, pt.y, pt.z);
  //     double dist = pt_cur.norm();

  //     if (dist < depth_filter_mindist_)
  //       continue;
  //     if (dist > depth_filter_maxdist_) {
  //       pt_cur = pt_cur * (depth_filter_maxdist_ / dist); // truncate to max distance
  //     }

  //     Eigen::Vector3d pt_world = camera_r * pt_cur + camera_pos_;
  //     cloud_world.push_back(pcl::PointXYZ(pt_world(0), pt_world(1), pt_world(2)));
  //   }

  //   int num = cloud_world.points.size();
  //   std::cerr << "Filtered world cloud size: " << num << std::endl;
  //   map_->inputPointCloud(cloud_world, num, camera_pos_);

  //   if (local_updated_) {
  //     map_->clearAndInflateLocalMap();
  //     esdf_need_update_ = true;
  //     local_updated_ = false;
  //   }
  // }

  // Crazyflie multi-ranger model: NAZ single-point horizontal ToF sensors (e.g. front/back/left/right), each returning ONE distance along its boresight — NO vertical fan. The stock cloud path only clears free space along rays that hit something, so a sensor that sees nothing returns no points and the neighbourhood stays UNKNOWN; the (pessimistic) ESDF then renders it occupied and the map never opens up. We instead bin the returned cloud by azimuth, keep the closest return per direction (what a real VL53L1x reports within its cone), and emit exactly one horizontal ray per sensor:
  //   - hit : a single point at the measured distance along the boresight (in range -> marked OCCUPIED by inputPointCloud)
  //   - miss: an endpoint just BEYOND max range, which inputPointCloud truncates to max_ray_length_ and marks FREE (clears the ray, no occupied endpoint).
  // Beam count and azimuth bounds come from map_ros/beam_* params in the drone YAML; keep them in sync with the SDF scan config if the multiranger model changes.
  void MapROS::buildBeamRays(const pcl::PointCloud<pcl::PointXYZ>::Ptr& raw,
                             const Eigen::Matrix3d& camera_r,
                             pcl::PointCloud<pcl::PointXYZ>& cloud_world,
                             std::vector<double>& az_out,
                             std::vector<double>& hit_range_out)
  {
    const int NAZ = beam_naz_;
    az_out.resize(NAZ);
    for (int i = 0; i < NAZ; ++i)
      az_out[i] = (NAZ > 1) ? beam_az_min_ + (beam_az_max_ - beam_az_min_) * i / (NAZ - 1)
                            : beam_az_min_;

    hit_range_out.assign(NAZ, -1.0);

    auto ang_diff = [](double a, double b) { return std::atan2(std::sin(a - b), std::cos(a - b)); };

    // bin each returned point to its nearest azimuth beam; keep closest.
    for (const auto& pt : raw->points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
        continue;
      Eigen::Vector3d p(pt.x, pt.y, pt.z);
      const double d = p.norm();
      if (d < depth_filter_mindist_ || d > depth_filter_maxdist_)
        continue;
      const double a = std::atan2(p.y(), p.x());
      int bi = 0;
      double best_a = 1e9;
      for (int i = 0; i < NAZ; ++i)
        if (std::fabs(ang_diff(a, az_out[i])) < best_a) {
          best_a = std::fabs(ang_diff(a, az_out[i]));
          bi = i;
        }
      if (hit_range_out[bi] < 0.0 || d < hit_range_out[bi])
        hit_range_out[bi] = d;
    }

    // Diagnostic: log all raw points + per-beam hit ranges every 2 s.
    {
      static rclcpp::Time last_diag(0, 0, RCL_ROS_TIME);
      rclcpp::Time now = node_->get_clock()->now();
      if ((now - last_diag).seconds() >= 2.0) {
        last_diag = now;
        int hits = 0;
        for (int i = 0; i < NAZ; ++i)
          if (hit_range_out[i] > 0.0) hits++;
        RCLCPP_INFO(rclcpp::get_logger("map_ros"),
                    "buildBeamRays: %zu raw pts, %d/%d hits"
                    " | mindist=%.3f maxdist=%.3f",
                    raw->points.size(), hits, NAZ,
                    depth_filter_mindist_, depth_filter_maxdist_);
        for (const auto& pt : raw->points) {
          const double d = Eigen::Vector3d(pt.x, pt.y, pt.z).norm();
          const bool pass = std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z) && d >= depth_filter_mindist_ && d <= depth_filter_maxdist_;
          RCLCPP_INFO(rclcpp::get_logger("map_ros"),
                      "  raw pt=(%.4f,%.4f,%.4f) d=%.4f pass=%d",
                      pt.x, pt.y, pt.z, d, (int)pass);
        }
        for (int i = 0; i < NAZ; ++i)
          RCLCPP_INFO(rclcpp::get_logger("map_ros"),
                      "  beam[%d] az=%.3f hit_range=%.4f",
                      i, az_out[i], hit_range_out[i]);
      }
    }

    // Layer 1 cloud: fan of rays per beam, all at drone altitude (camera_pos_.z()).
    // The VL53L1x reports the MINIMUM range within its FOV cone — so everything inside the cone closer than hit_range is provably free.  We reconstruct the cone by fanning beam_az_fan_rays_ evenly across ±beam_az_half_spread_ around each nominal beam azimuth.  Each fan ray is treated identically to the main beam, which is conservative: for a hit at range r the entire cone edge is marked OCCUPIED (slightly over-inflates the obstacle) and the cone interior is cleared FREE; for a miss the entire cone is cleared to max range.
    // beam_az_fan_rays_ == 1 (default) degenerates to the original single-ray behaviour.
    const double miss_len = map_->mp_->max_ray_length_ + map_->mp_->resolution_;
    const int NFAN = beam_az_fan_rays_;
    for (int i = 0; i < NAZ; ++i) {
      const double hit_r = hit_range_out[i];
      const double len = (hit_r > 0.0) ? hit_r : miss_len;
      for (int j = 0; j < NFAN; ++j) {
        // spread fan rays evenly across [-half_spread, +half_spread]
        const double daz = (NFAN > 1)
                             ? beam_az_half_spread_ * (2.0 * j / (NFAN - 1) - 1.0)
                             : 0.0;
        const double fan_az = az_out[i] + daz;
        Eigen::Vector3d dir(std::cos(fan_az), std::sin(fan_az), 0.0);
        Eigen::Vector3d w = camera_r * (dir * len) + camera_pos_;
        cloud_world.push_back(pcl::PointXYZ(w.x(), w.y(), camera_pos_.z()));
      }
    }
  }

  // Crazyflie Layer 2: scan every (x,y) column in the local update region and replicate the drone-altitude occupancy value to the full z extent of the map.
  // This converts the horizontal 2D sensor slice into a full-height 3D column map: any column that inputPointCloud cleared FREE (or marked OCCUPIED) at drone altitude becomes FREE (or OCCUPIED) at every z level.
  void MapROS::propagateZColumns(const std::vector<double>& /*az*/,
                                 const std::vector<double>& /*hit_range*/,
                                 const Eigen::Matrix3d& /*camera_r*/)
  {
    // Find drone's z voxel index.
    Eigen::Vector3i drone_idx;
    map_->posToIndex(camera_pos_, drone_idx);
    const int drone_iz = drone_idx[2];

    const double clamp_min = map_->mp_->clamp_min_log_;
    const int iz_lo = map_->mp_->box_min_(2);
    const int iz_hi = map_->mp_->box_max_(2);

    // Scan the horizontal extent of the local update region.
    Eigen::Vector3i lo = map_->md_->local_bound_min_;
    Eigen::Vector3i hi = map_->md_->local_bound_max_;
    map_->boundIndex(lo);
    map_->boundIndex(hi);

    for (int ix = lo[0]; ix <= hi[0]; ++ix)
      for (int iy = lo[1]; iy <= hi[1]; ++iy) {
        const double val =
          map_->md_->occupancy_buffer_[map_->toAddress(ix, iy, drone_iz)];
        if (val < clamp_min - 1e-3) continue; // still UNKNOWN: skip
        for (int iz = iz_lo; iz < iz_hi; ++iz)
          map_->md_->occupancy_buffer_[map_->toAddress(ix, iy, iz)] = val;
      }

    // Expand local_bound z to the full box height so that clearAndInflateLocalMap and updateESDF3d (which loop over local_bound z) cover the whole column — not just the drone-altitude slice where all sensor points land.
    map_->md_->local_bound_min_(2) = iz_lo;
    map_->md_->local_bound_max_(2) = iz_hi - 1;
  }

  void MapROS::cloudPoseCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
                                 const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
  {
    // 1. Position and Orientation (Same as Depth)
    camera_pos_(0) = pose->pose.pose.position.x;
    camera_pos_(1) = pose->pose.pose.position.y;
    camera_pos_(2) = pose->pose.pose.position.z;
    camera_vel_(0) = pose->twist.twist.linear.x;
    camera_vel_(1) = pose->twist.twist.linear.y;
    camera_vel_(2) = pose->twist.twist.linear.z;

    if (!map_->isInMap(camera_pos_))
      return;

    camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
                                   pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);
    Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();

    // 2. Performance Fix: Voxel Downsampling (Mimics the 'skip' in depth processing)
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *raw_cloud);

    pcl::PointCloud<pcl::PointXYZ> cloud_world;
    cloud_world.points.reserve(20000); // Reasonable upper bound for filtered points

    // 3. Transformation & Filtering (Mimicking depth logic)
    // NOTE: If your map is sideways/upside down, apply the R_optical_to_body here
    std::vector<double> beam_az, beam_hit_range;
    if (clear_beam_misses_) {
      // Crazyflie Layer 1: standard raycasting via buildBeamRays (one horizontal point per beam).
      buildBeamRays(raw_cloud, camera_r, cloud_world, beam_az, beam_hit_range);
    } else {
      for (size_t i = 0; i < raw_cloud->points.size(); i += 4) { // STEP 4: Skip points like a depth image resizer
        const auto& pt = raw_cloud->points[i];

        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
          continue;

        Eigen::Vector3d pt_cur(pt.x, pt.y, pt.z);
        double dist = pt_cur.norm();

        if (dist < depth_filter_mindist_ || dist > depth_filter_maxdist_)
          continue;

        // Transform to world
        Eigen::Vector3d pt_world = camera_r * pt_cur + camera_pos_;

        // Check if the point is within the global map bounds
        if (map_->isInMap(pt_world)) {
          cloud_world.push_back(pcl::PointXYZ(pt_world(0), pt_world(1), pt_world(2)));
        }
      }
    }

    // 4. Map Update (Identical to Depth)
    int num = cloud_world.points.size();

    if (cloud_vis_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 cloud_msg;
      cloud_world.header.frame_id = frame_id_;
      pcl::toROSMsg(cloud_world, cloud_msg);
      cloud_msg.header.stamp = node_->now();
      cloud_vis_pub_->publish(cloud_msg);
    }

    auto t1 = node_->now();

    map_->inputPointCloud(cloud_world, num, camera_pos_);

    // Crazyflie Layer 2: propagate each updated drone-altitude voxel to its full z-column.
    if (clear_beam_misses_ && !beam_az.empty())
      propagateZColumns(beam_az, beam_hit_range, camera_r);

    if (local_updated_) {
      map_->clearAndInflateLocalMap();
      esdf_need_update_ = true;
      local_updated_ = false;
    }

    auto t2 = node_->now();

    // Timing logs to debug the "OVERRUN"
    if (show_occ_time_) {
      double duration = (t2 - t1).seconds();
      RCLCPP_INFO(node_->get_logger(), "Cloud Fusion t: %lf, Points: %d", duration, num);
    }
  }

  void MapROS::fusedSensorPoseCallback(
    const sensor_msgs::msg::Image::ConstSharedPtr& img,
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr& cloud_msg,
    const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
  {
    // 1. Update State (Done once for both sensors)
    camera_pos_(0) = pose->pose.pose.position.x;
    camera_pos_(1) = pose->pose.pose.position.y;
    camera_pos_(2) = pose->pose.pose.position.z;
    camera_vel_(0) = pose->twist.twist.linear.x;
    camera_vel_(1) = pose->twist.twist.linear.y;
    camera_vel_(2) = pose->twist.twist.linear.z;

    if (!map_->isInMap(camera_pos_)) // exceed mapped region
      return;

    camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
                                   pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);
    Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();

    auto t1 = node_->now();

    // ---------------------------------------------------------
    // 2. Process Depth Image
    // ---------------------------------------------------------
    cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
    if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
      (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, k_depth_scaling_factor_);
    }
    cv_ptr->image.copyTo(*depth_image_);

    // This populates point_cloud_ up to proj_points_cnt
    proessDepthImage();

    // Resize point_cloud_ to actual number of depth points to avoid carrying over old data
    point_cloud_.points.resize(proj_points_cnt);

    // ---------------------------------------------------------
    // 3. Process LiDAR Pointcloud
    // ---------------------------------------------------------
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*cloud_msg, *raw_cloud);

    pcl::PointCloud<pcl::PointXYZ> cloud_world;
    cloud_world.points.reserve(20000);

    std::vector<double> beam_az, beam_hit_range;
    if (clear_beam_misses_) {
      buildBeamRays(raw_cloud, camera_r, cloud_world, beam_az, beam_hit_range);
    } else {
      for (size_t i = 0; i < raw_cloud->points.size(); i += 4) {
        const auto& pt = raw_cloud->points[i];

        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.z))
          continue;

        Eigen::Vector3d pt_cur(pt.x, pt.y, pt.z);
        double dist = pt_cur.norm();

        if (dist < depth_filter_mindist_ || dist > depth_filter_maxdist_)
          continue;

        Eigen::Vector3d pt_world = camera_r * pt_cur + camera_pos_;

        if (map_->isInMap(pt_world)) {
          cloud_world.push_back(pcl::PointXYZ(pt_world(0), pt_world(1), pt_world(2)));
        }
      }
    }

    if (cloud_vis_pub_->get_subscription_count() > 0) {
      sensor_msgs::msg::PointCloud2 cloud_vis_msg;
      cloud_world.header.frame_id = frame_id_;
      pcl::toROSMsg(cloud_world, cloud_vis_msg);
      cloud_vis_msg.header.stamp = node_->now();
      cloud_vis_pub_->publish(cloud_vis_msg);
    }

    // ---------------------------------------------------------
    // 4. Merge Clouds & Update Map
    // ---------------------------------------------------------
    // Append LiDAR points to the (now correctly-sized) depth point cloud
    point_cloud_.points.insert(
      point_cloud_.points.end(),
      cloud_world.points.begin(),
      cloud_world.points.end());

    // Single unified map update
    map_->inputPointCloud(point_cloud_, point_cloud_.size(), camera_pos_);

    // ---------------------------------------------------------
    // 5. Post-Processing & Inflating
    // ---------------------------------------------------------
    if (clear_beam_misses_ && !beam_az.empty()) {
      propagateZColumns(beam_az, beam_hit_range, camera_r);
    }

    if (local_updated_) {
      map_->clearAndInflateLocalMap();
      esdf_need_update_ = true;
      local_updated_ = false;
    }

    auto t2 = node_->now();
    double duration = (t2 - t1).seconds();

    fuse_time_ += duration;
    max_fuse_time_ = std::max(max_fuse_time_, duration);
    fuse_num_ += 1;

    if (show_occ_time_) {
      RCLCPP_WARN(node_->get_logger(),
                  "Fused Sensor t: cur: %lf, avg: %lf, max: %lf, Total Points: %zu",
                  duration, fuse_time_ / fuse_num_, max_fuse_time_, point_cloud_.size());
    }
  }

  void MapROS::proessDepthImage()
  {
    proj_points_cnt = 0;

    uint16_t* row_ptr;
    int cols = depth_image_->cols;
    int rows = depth_image_->rows;
    double depth;
    Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();
    Eigen::Vector3d pt_cur, pt_world;
    const double inv_factor = 1.0 / k_depth_scaling_factor_;

    for (int v = depth_filter_margin_; v < rows - depth_filter_margin_; v += skip_pixel_) {
      row_ptr = depth_image_->ptr<uint16_t>(v) + depth_filter_margin_;
      for (int u = depth_filter_margin_; u < cols - depth_filter_margin_; u += skip_pixel_) {
        depth = (*row_ptr) * inv_factor;
        row_ptr = row_ptr + skip_pixel_;

        // // filter depth
        // if (depth > 0.01)
        //   depth += rand_noise_(eng_);

        // TODO: simplify the logic here
        if (*row_ptr == 0 || depth > depth_filter_maxdist_)
          depth = depth_filter_maxdist_;
        else if (depth < depth_filter_mindist_)
          continue;

        pt_cur(0) = depth;
        pt_cur(1) = -(u - cx_) * depth / fx_;
        pt_cur(2) = -(v - cy_) * depth / fy_;
        pt_world = camera_r * pt_cur + camera_pos_;
        auto& pt = point_cloud_.points[proj_points_cnt++];
        pt.x = pt_world[0];
        pt.y = pt_world[1];
        pt.z = pt_world[2];
      }
    }

    publishDepth();
  }

  void MapROS::publishMapAll()
  {
    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud1, cloud2;
    for (int x = map_->mp_->box_min_(0); x < map_->mp_->box_max_(0); ++x)
      for (int y = map_->mp_->box_min_(1); y < map_->mp_->box_max_(1); ++y)
        for (int z = map_->mp_->box_min_(2); z < map_->mp_->box_max_(2); ++z)
          // !!! to visualize occupancy_buffer_ value
          if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->mp_->min_occupancy_log_)
          // if (map_->md_->distance_buffer_[map_->toAddress(x, y, z)] == 0.30)
          {
            Eigen::Vector3d pos;
            map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
            if (pos(2) > visualization_truncate_height_)
              continue;
            if (pos(2) < visualization_truncate_low_)
              continue;
            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud1.push_back(pt);
          }
    cloud1.width = cloud1.points.size();
    cloud1.height = 1;
    cloud1.is_dense = true;
    cloud1.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header.stamp = node_->now();
    pcl::toROSMsg(cloud1, cloud_msg);
    map_all_pub_->publish(cloud_msg);

    // Output time and known volume
    double time_now = (node_->now() - map_start_time_).seconds();
    double known_volumn = 0;

    for (int x = map_->mp_->box_min_(0); x < map_->mp_->box_max_(0); ++x)
      for (int y = map_->mp_->box_min_(1); y < map_->mp_->box_max_(1); ++y)
        for (int z = map_->mp_->box_min_(2); z < map_->mp_->box_max_(2); ++z) {
          if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->mp_->clamp_min_log_ - 1e-3)
            known_volumn += 0.1 * 0.1 * 0.1;
        }

    std::ofstream file("/home/boboyu/workspaces/plan_ws/src/fast_planner/exploration_manager/resource/curve1.txt",
                       std::ios::app);
    file << "time:" << time_now << ",vol:" << known_volumn << std::endl;
  }

  void MapROS::publishMapDist()
  {
    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud1, cloud2;
    for (int x = map_->mp_->box_min_(0); x < map_->mp_->box_max_(0); ++x)
      for (int y = map_->mp_->box_min_(1); y < map_->mp_->box_max_(1); ++y)
        for (int z = map_->mp_->box_min_(2); z < map_->mp_->box_max_(2); ++z)
          // !!! to visualize distance_buffer_ value
          if (map_->md_->distance_buffer_[map_->toAddress(x, y, z)] < map_->mp_->obstacles_inflation_ + 1e-6) {
            Eigen::Vector3d pos;
            map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
            if (pos(2) > visualization_truncate_height_)
              continue;
            if (pos(2) < visualization_truncate_low_)
              continue;
            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud1.push_back(pt);
          }
    cloud1.width = cloud1.points.size();
    cloud1.height = 1;
    cloud1.is_dense = true;
    cloud1.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    cloud_msg.header.stamp = node_->now();
    pcl::toROSMsg(cloud1, cloud_msg);
    map_dist_pub_->publish(cloud_msg);
  }

  void MapROS::publishMapLocal()
  {
    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::PointCloud<pcl::PointXYZ> cloud2;
    Eigen::Vector3i min_cut = map_->md_->local_bound_min_;
    Eigen::Vector3i max_cut = map_->md_->local_bound_max_;
    map_->boundIndex(min_cut);
    map_->boundIndex(max_cut);

    for (int x = min_cut(0); x <= max_cut(0); ++x)
      for (int y = min_cut(1); y <= max_cut(1); ++y)
        for (int z = map_->mp_->box_min_(2); z < map_->mp_->box_max_(2); ++z) {
          if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->mp_->min_occupancy_log_) {
            Eigen::Vector3d pos;
            map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
            if (pos(2) > visualization_truncate_height_)
              continue;
            if (pos(2) < visualization_truncate_low_)
              continue;

            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud.push_back(pt);
          }
        }

    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = frame_id_;
    cloud2.width = cloud2.points.size();
    cloud2.height = 1;
    cloud2.is_dense = true;
    cloud2.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;

    pcl::toROSMsg(cloud, cloud_msg);
    map_local_pub_->publish(cloud_msg);
    pcl::toROSMsg(cloud2, cloud_msg);
    map_local_inflate_pub_->publish(cloud_msg);
  }

  void MapROS::publishLocalMapCubeOcc()
  {
    // Visualise the local map region centred on the agent
    if (!map_ || map_->md_->occupancy_buffer_local_.empty())
      return;

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    const Eigen::Vector3d local_map_origin = camera_pos_ - (map_->mp_->local_map_size_ * 0.5);
    const Eigen::Vector3i& local_dims = map_->mp_->local_map_voxel_num_;
    const double res = map_->mp_->resolution_;

    for (int x = 0; x < local_dims(0); ++x) {
      for (int y = 0; y < local_dims(1); ++y) {
        for (int z = 0; z < local_dims(2); ++z) {
          Eigen::Vector3i local_idx(x, y, z);
          int local_adr = map_->toLocalAddress(local_idx);

          if (map_->md_->occupancy_buffer_local_[local_adr] > map_->mp_->min_occupancy_log_) {
            Eigen::Vector3d pos = local_map_origin + (local_idx.cast<double>() + 0.5 * Eigen::Vector3d::Ones()) * res;

            if (pos.z() > visualization_truncate_height_ || pos.z() < visualization_truncate_low_)
              continue;

            pt.x = pos.x();
            pt.y = pos.y();
            pt.z = pos.z();
            cloud.push_back(pt);
          }
        }
      }
    }

    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(cloud, cloud_msg);
    cloud_msg.header.stamp = node_->now();
    local_occ_pub_->publish(cloud_msg);

    // Also publish the local map distance map
    publishLocalMapCubeDist();
  }

  void MapROS::publishLocalMapCubeDist()
  {
    if (!map_ || map_->md_->distance_buffer_local_.empty())
      return;

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    const Eigen::Vector3d local_map_origin = camera_pos_ - (map_->mp_->local_map_size_ * 0.5);
    const Eigen::Vector3i& local_dims = map_->mp_->local_map_voxel_num_;
    const double res = map_->mp_->resolution_;

    for (int x = 0; x < local_dims(0); ++x) {
      for (int y = 0; y < local_dims(1); ++y) {
        for (int z = 0; z < local_dims(2); ++z) {
          Eigen::Vector3i local_idx(x, y, z);
          int local_adr = map_->toLocalAddress(local_idx);

          if (map_->md_->distance_buffer_local_[local_adr] < 0.30) {
            Eigen::Vector3d pos = local_map_origin + (local_idx.cast<double>() + 0.5 * Eigen::Vector3d::Ones()) * res;

            if (pos.z() > visualization_truncate_height_ || pos.z() < visualization_truncate_low_)
              continue;

            pt.x = pos.x();
            pt.y = pos.y();
            pt.z = pos.z();
            cloud.push_back(pt);
          }
        }
      }
    }

    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(cloud, cloud_msg);
    cloud_msg.header.stamp = node_->now();
    local_dist_pub_->publish(cloud_msg);
  }

  void MapROS::publishUnknown()
  {
    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    // To visualize only locally around the agent
    // Eigen::Vector3i min_cut = map_->md_->local_bound_min_;
    // Eigen::Vector3i max_cut = map_->md_->local_bound_max_;
    // map_->boundIndex(max_cut);
    // map_->boundIndex(min_cut);
    // To visualize the unknown in the whole map
    Eigen::Vector3i min_cut = Eigen::Vector3i(0, 0, 0);
    Eigen::Vector3i max_cut = map_->mp_->map_voxel_num_ - Eigen::Vector3i(1, 1, 1);

    for (int x = min_cut(0); x <= max_cut(0); ++x)
      for (int y = min_cut(1); y <= max_cut(1); ++y)
        for (int z = min_cut(2); z <= max_cut(2); ++z) {
          if (map_->md_->occupancy_buffer_[map_->toAddress(x, y, z)] < map_->mp_->clamp_min_log_ - 1e-3) {
            Eigen::Vector3d pos;
            map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
            if (pos(2) > visualization_truncate_height_)
              continue;
            if (pos(2) < visualization_truncate_low_)
              continue;
            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud.push_back(pt);
          }
        }
    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(cloud, cloud_msg);
    unknown_pub_->publish(cloud_msg);
  }

  void MapROS::publishDepth()
  {
    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    for (int i = 0; i < proj_points_cnt; ++i) {
      cloud.push_back(point_cloud_.points[i]);
    }
    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(cloud, cloud_msg);
    depth_pub_->publish(cloud_msg);
  }

  void MapROS::publishUpdateRange()
  {
    Eigen::Vector3d esdf_min_pos, esdf_max_pos, cube_pos, cube_scale;
    visualization_msgs::msg::Marker mk;
    map_->indexToPos(map_->md_->local_bound_min_, esdf_min_pos);
    map_->indexToPos(map_->md_->local_bound_max_, esdf_max_pos);

    cube_pos = 0.5 * (esdf_min_pos + esdf_max_pos);
    cube_scale = esdf_max_pos - esdf_min_pos;
    mk.header.frame_id = frame_id_;
    mk.header.stamp = node_->now();
    mk.type = visualization_msgs::msg::Marker::CUBE;
    mk.action = visualization_msgs::msg::Marker::ADD;
    mk.id = 0;
    mk.pose.position.x = cube_pos(0);
    mk.pose.position.y = cube_pos(1);
    mk.pose.position.z = cube_pos(2);
    mk.scale.x = cube_scale(0);
    mk.scale.y = cube_scale(1);
    mk.scale.z = cube_scale(2);
    mk.color.a = 0.3;
    mk.color.r = 1.0;
    mk.color.g = 0.0;
    mk.color.b = 0.0;
    mk.pose.orientation.w = 1.0;
    mk.pose.orientation.x = 0.0;
    mk.pose.orientation.y = 0.0;
    mk.pose.orientation.z = 0.0;

    update_range_pub_->publish(mk);
  }

  void MapROS::publishESDF()
  {
    double dist;
    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::PointXYZI pt;

    const double min_dist = 0.0;
    const double max_dist = 3.0;

    Eigen::Vector3i min_cut = map_->md_->local_bound_min_ - Eigen::Vector3i(map_->mp_->local_map_margin_,
                                                                            map_->mp_->local_map_margin_,
                                                                            map_->mp_->local_map_margin_);
    Eigen::Vector3i max_cut = map_->md_->local_bound_max_ + Eigen::Vector3i(map_->mp_->local_map_margin_,
                                                                            map_->mp_->local_map_margin_,
                                                                            map_->mp_->local_map_margin_);
    map_->boundIndex(min_cut);
    map_->boundIndex(max_cut);

    for (int x = min_cut(0); x <= max_cut(0); ++x)
      for (int y = min_cut(1); y <= max_cut(1); ++y) {
        Eigen::Vector3d pos;
        map_->indexToPos(Eigen::Vector3i(x, y, 1), pos);
        pos(2) = esdf_slice_height_;
        dist = map_->getDistance(pos);
        dist = std::min(dist, max_dist);
        dist = std::max(dist, min_dist);
        pt.x = pos(0);
        pt.y = pos(1);
        pt.z = -0.2;
        pt.intensity = (dist - min_dist) / (max_dist - min_dist);
        cloud.push_back(pt);
      }

    cloud.width = cloud.points.size();
    cloud.height = 1;
    cloud.is_dense = true;
    cloud.header.frame_id = frame_id_;
    sensor_msgs::msg::PointCloud2 cloud_msg;
    pcl::toROSMsg(cloud, cloud_msg);

    esdf_pub_->publish(cloud_msg);
  }
} // namespace fast_planner