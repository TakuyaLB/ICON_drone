#include <plan_env/map_ros.h>
#include <plan_env/sdf_map.h>

#include <chrono>
#include <cmath>
#include <cv_bridge/cv_bridge.h>
#include <fstream>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>

namespace fast_planner
{
  using ApproxSyncPolicyImagePose = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::Image, nav_msgs::msg::Odometry>;
  using ApproxSyncPolicyCloudPose = message_filters::sync_policies::ApproximateTime<
    sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;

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
    local_occ_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/local_occupancy", 10);
    local_dist_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/sdf_map/local_dist", 10);
    vis_local_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), std::bind(&MapROS::publishLocalMapCubeOcc, this));

    // map_ros/sensor_mode: "depth" | "lidar" | "both"
    std::string sensor_mode;
    node_->get_parameter_or("map_ros/sensor_mode", sensor_mode, std::string("both"));
    const bool use_depth = (sensor_mode == "depth" || sensor_mode == "both");
    const bool use_lidar = (sensor_mode == "lidar" || sensor_mode == "both");
    RCLCPP_INFO(node_->get_logger(), "map_ros sensor mode: %s (depth=%d lidar=%d)",
                sensor_mode.c_str(), use_depth, use_lidar);

    pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(node_, "/map_ros/pose");

    if (use_depth) {
      depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_, "/map_ros/depth");
      sync_image_pose_ = std::make_shared<message_filters::Synchronizer<ApproxSyncPolicyImagePose>>(
        ApproxSyncPolicyImagePose(100), *depth_sub_, *pose_sub_);
      sync_image_pose_->registerCallback(std::bind(&MapROS::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
      sync_image_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
    }

    if (use_lidar) {
      cloud_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(node_, "/map_ros/cloud", rmw_qos_profile_sensor_data);
      sync_cloud_pose_ = std::make_shared<message_filters::Synchronizer<ApproxSyncPolicyCloudPose>>(
        ApproxSyncPolicyCloudPose(100), *cloud_sub_, *pose_sub_);
      sync_cloud_pose_->registerCallback(std::bind(&MapROS::cloudPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
      sync_cloud_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
    }

    map_start_time_ = node_->now();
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

  void MapROS::cloudPoseCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
                                 const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
  {
    // 1. Position and Orientation (Same as Depth)
    camera_pos_(0) = pose->pose.pose.position.x;
    camera_pos_(1) = pose->pose.pose.position.y;
    camera_pos_(2) = pose->pose.pose.position.z;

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

    // 4. Map Update (Identical to Depth)
    int num = cloud_world.points.size();

    auto t1 = node_->now();

    map_->inputPointCloud(cloud_world, num, camera_pos_);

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
          if (map_->md_->distance_buffer_[map_->toAddress(x, y, z)] < 0.30) {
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
    if (!map_ || map_->md_->occupancy_buffer_local_.empty()) return;

    const Eigen::Vector3d half_size = map_->mp_->local_map_size_ * 0.5;
    Eigen::Vector3d local_min_d = camera_pos_ - half_size;
    Eigen::Vector3d local_max_d = camera_pos_ + half_size;
    Eigen::Vector3i local_min_i, local_max_i;
    map_->posToIndex(local_min_d, local_min_i);
    map_->posToIndex(local_max_d, local_max_i);
    map_->boundIndex(local_min_i);
    map_->boundIndex(local_max_i);

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    for (int x = local_min_i(0); x <= local_max_i(0); ++x)
      for (int y = local_min_i(1); y <= local_max_i(1); ++y)
        for (int z = local_min_i(2); z <= local_max_i(2); ++z)
          if (map_->md_->occupancy_buffer_local_[map_->toAddress(x, y, z)] > map_->mp_->min_occupancy_log_) {
            Eigen::Vector3d pos;
            map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
            if (pos(2) > visualization_truncate_height_ || pos(2) < visualization_truncate_low_)
              continue;
            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud.push_back(pt);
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
    if (!map_ || map_->md_->distance_buffer_local_.empty()) return;

    const Eigen::Vector3d half_size = map_->mp_->local_map_size_ * 0.5;
    Eigen::Vector3d local_min_d = camera_pos_ - half_size;
    Eigen::Vector3d local_max_d = camera_pos_ + half_size;
    Eigen::Vector3i local_min_i, local_max_i;
    map_->posToIndex(local_min_d, local_min_i);
    map_->posToIndex(local_max_d, local_max_i);
    map_->boundIndex(local_min_i);
    map_->boundIndex(local_max_i);

    pcl::PointXYZ pt;
    pcl::PointCloud<pcl::PointXYZ> cloud;

    for (int x = local_min_i(0); x <= local_max_i(0); ++x)
      for (int y = local_min_i(1); y <= local_max_i(1); ++y)
        for (int z = local_min_i(2); z <= local_max_i(2); ++z)
          if (map_->md_->distance_buffer_local_[map_->toAddress(x, y, z)] < 0.30) {
            Eigen::Vector3d pos;
            map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
            if (pos(2) > visualization_truncate_height_ || pos(2) < visualization_truncate_low_)
              continue;
            pt.x = pos(0);
            pt.y = pos(1);
            pt.z = pos(2);
            cloud.push_back(pt);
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