#include "controller_manager/map_visual.h"
#include "controller_manager/sfc_vis_utils.hpp"
#include <chrono>
#include <cv_bridge/cv_bridge.h>
#include <fstream>
#include <message_filters/sync_policies/approximate_time.h>
#include <opencv2/opencv.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <visualization_msgs/msg/marker.hpp>

using ApproxSyncPolicyImagePose = message_filters::sync_policies::ApproximateTime<
  sensor_msgs::msg::Image, nav_msgs::msg::Odometry>;
using ApproxSyncPolicyCloudPose = message_filters::sync_policies::ApproximateTime<
  sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;

MapVisual::MapVisual(std::shared_ptr<rclcpp::Node>& node, std::shared_ptr<VoxelMap>& map, std::shared_ptr<VoxelMap>& local_map)
: map_(map), local_map_(local_map), node_(node)
{
  init();
}

MapVisual::~MapVisual()
{
}

void MapVisual::init()
{
  // !!! Manually initialize parameters since this node doesn't have access to launch file parameters
  fx_ = 387.229248046875;           // map_ros/fx from launch file
  fy_ = 387.229248046875;           // map_ros/fy from launch file
  cx_ = 321.04638671875;            // map_ros/cx from launch file
  cy_ = 243.44969177246094;         // map_ros/cy from launch file
  depth_filter_maxdist_ = 5.0;      // map_ros/depth_filter_maxdist
  depth_filter_mindist_ = 0.2;      // map_ros/depth_filter_mindist
  depth_filter_margin_ = 2;         // map_ros/depth_filter_margin
  k_depth_scaling_factor_ = 1000.0; // map_ros/k_depth_scaling_factor
  skip_pixel_ = 2;                  // map_ros/skip_pixel

  esdf_slice_height_ = 0.3;               // map_ros/esdf_slice_height
  visualization_truncate_height_ = 10.09; // map_ros/visualization_truncate_height
  visualization_truncate_low_ = -2.0;     // map_ros/visualization_truncate_low
  show_occ_time_ = false;                 // map_ros/show_occ_time
  show_esdf_time_ = false;                // map_ros/show_esdf_time
  show_all_map_ = true;                   // map_ros/show_all_map - set to true for debugging
  frame_id_ = "world";                    // map_ros/frame_id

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
  // esdf_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MapVisual::updateESDFCallback, this));
  vis_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MapVisual::visCallback, this));
  vis_dist_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50), std::bind(&MapVisual::visDistCallback, this));
  // vis_unknown_timer_ = node_->create_wall_timer(std::chrono::milliseconds(200), std::bind(&MapVisual::visUnknownCallback, this));
  map_all_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/occupancy_all", 10);
  // map_local_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/occupancy_local", 10);
  // map_local_inflate_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/occupancy_local_inflate", 10);
  map_dist_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/dist", 10);
  local_map_occ_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/local_occupancy", 10);
  local_map_dist_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/local_dist", 10);
  vis_local_map_timer_ = node_->create_wall_timer(std::chrono::milliseconds(100), std::bind(&MapVisual::publishLocalMapOccupancy, this));
  // unknown_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/unknown", 10);
  // esdf_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/esdf", 10);

  // update_range_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/voxel_map/update_range", 10);
  // depth_pub_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/voxel_map/depth_cloud", 10);

  sfc_mesh_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/sfc/mesh", 10);
  sfc_edge_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/sfc/edge", 10);
  sfc_ref_mesh_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/sfc/ref_box_mesh", 10);
  sfc_ref_edge_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/sfc/ref_box_edge", 10);

  // depth_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::Image>>(node_, "/map_visual/depth");
  // cloud_sub_ = std::make_shared<message_filters::Subscriber<sensor_msgs::msg::PointCloud2>>(node_, "/map_visual/cloud");
  // pose_sub_ = std::make_shared<message_filters::Subscriber<nav_msgs::msg::Odometry>>(node_, "/map_visual/pose");

  // sync_image_pose_ = std::make_shared<message_filters::Synchronizer<ApproxSyncPolicyImagePose>>(
  //   ApproxSyncPolicyImagePose(100), *depth_sub_, *pose_sub_);
  // sync_image_pose_->registerCallback(std::bind(&MapVisual::depthPoseCallback, this, std::placeholders::_1, std::placeholders::_2));

  // sync_cloud_pose_ = std::make_shared<message_filters::Synchronizer<ApproxSyncPolicyCloudPose>>(
  //   ApproxSyncPolicyCloudPose(100), *cloud_sub_, *pose_sub_);
  // sync_cloud_pose_->registerCallback(std::bind(&MapVisual::cloudPoseCallback, this, std::placeholders::_1, std::placeholders::_2));
  map_start_time_ = node_->now();

  // sync_image_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
  // sync_cloud_pose_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(0.2));
}

void MapVisual::visCallback()
{
  // publishMapLocal();

  if (show_all_map_) {
    static double tpass = 0.0;
    tpass += 0.05; // Approximate timer period
    if (tpass > 0.1) {
      publishMapAll();
      tpass = 0.0;
    }
  }
}

void MapVisual::visDistCallback()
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

// void MapVisual::visUnknownCallback()
// {
//   if (show_all_map_) {
//     static double tpass = 0.0;
//     tpass += 0.05; // Approximate timer period
//     if (tpass > 0.1) {
//       publishUnknown();
//       tpass = 0.0;
//     }
//   }
// }

// void MapVisual::updateESDFCallback()
// {
//   if (!esdf_need_update_)
//     return;
//   auto t1 = node_->now();

//   map_->updateESDF3d();
//   esdf_need_update_ = false;

//   auto t2 = node_->now();
//   esdf_time_ += (t2 - t1).seconds();
//   max_esdf_time_ = std::max(max_esdf_time_, (t2 - t1).seconds());
//   esdf_num_++;
//   if (show_esdf_time_)
//     RCLCPP_WARN(node_->get_logger(), "ESDF t: cur: %lf, avg: %lf, max: %lf", (t2 - t1).seconds(), esdf_time_ / esdf_num_,
//                 max_esdf_time_);
// }

// void MapVisual::depthPoseCallback(const sensor_msgs::msg::Image::ConstSharedPtr& img,
//                                   const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
// {
//   camera_pos_(0) = pose->pose.pose.position.x;
//   camera_pos_(1) = pose->pose.pose.position.y;
//   camera_pos_(2) = pose->pose.pose.position.z;

//   if (!map_->isInMap(camera_pos_)) // exceed mapped region
//     return;

//   camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
//                                  pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);
//   cv_bridge::CvImagePtr cv_ptr = cv_bridge::toCvCopy(img, img->encoding);
//   if (img->encoding == sensor_msgs::image_encodings::TYPE_32FC1) {
//     (cv_ptr->image).convertTo(cv_ptr->image, CV_16UC1, k_depth_scaling_factor_);
//   }
//   cv_ptr->image.copyTo(*depth_image_);

//   auto t1 = node_->now();

//   // generate point cloud, update map
//   proessDepthImage();
//   map_->inputPointCloud(point_cloud_, proj_points_cnt, camera_pos_);
//   if (local_updated_) {
//     map_->clearAndInflateLocalMap();
//     esdf_need_update_ = true;
//     local_updated_ = false;
//   }

//   auto t2 = node_->now();
//   fuse_time_ += (t2 - t1).seconds();
//   max_fuse_time_ = std::max(max_fuse_time_, (t2 - t1).seconds());
//   fuse_num_ += 1;
//   if (show_occ_time_)
//     RCLCPP_WARN(node_->get_logger(), "Fusion t: cur: %lf, avg: %lf, max: %lf", (t2 - t1).seconds(), fuse_time_ / fuse_num_,
//                 max_fuse_time_);
// }

// void MapVisual::cloudPoseCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr& msg,
//                                   const nav_msgs::msg::Odometry::ConstSharedPtr& pose)
// {
//   std::cerr << "in cloudPoseCallback" << std::endl;
//   camera_pos_(0) = pose->pose.pose.position.x;
//   camera_pos_(1) = pose->pose.pose.position.y;
//   camera_pos_(2) = pose->pose.pose.position.z;
//   camera_q_ = Eigen::Quaterniond(pose->pose.pose.orientation.w, pose->pose.pose.orientation.x,
//                                  pose->pose.pose.orientation.y, pose->pose.pose.orientation.z);
//   pcl::PointCloud<pcl::PointXYZ> cloud;
//   pcl::fromROSMsg(*msg, cloud);
//   int num = cloud.points.size();

//   map_->inputPointCloud(cloud, num, camera_pos_);

//   if (local_updated_) {
//     map_->clearAndInflateLocalMap();
//     esdf_need_update_ = true;
//     local_updated_ = false;
//   }
// }

// void MapVisual::proessDepthImage()
// {
//   proj_points_cnt = 0;

//   uint16_t* row_ptr;
//   int cols = depth_image_->cols;
//   int rows = depth_image_->rows;
//   double depth;
//   Eigen::Matrix3d camera_r = camera_q_.toRotationMatrix();
//   Eigen::Vector3d pt_cur, pt_world;
//   const double inv_factor = 1.0 / k_depth_scaling_factor_;

//   for (int v = depth_filter_margin_; v < rows - depth_filter_margin_; v += skip_pixel_) {
//     row_ptr = depth_image_->ptr<uint16_t>(v) + depth_filter_margin_;
//     for (int u = depth_filter_margin_; u < cols - depth_filter_margin_; u += skip_pixel_) {
//       depth = (*row_ptr) * inv_factor;
//       row_ptr = row_ptr + skip_pixel_;

//       // // filter depth
//       // if (depth > 0.01)
//       //   depth += rand_noise_(eng_);

//       // TODO: simplify the logic here
//       if (*row_ptr == 0 || depth > depth_filter_maxdist_)
//         depth = depth_filter_maxdist_;
//       else if (depth < depth_filter_mindist_)
//         continue;

//       pt_cur(0) = depth;
//       pt_cur(1) = -(u - cx_) * depth / fx_;
//       pt_cur(2) = -(v - cy_) * depth / fy_;
//       pt_world = camera_r * pt_cur + camera_pos_;
//       auto& pt = point_cloud_.points[proj_points_cnt++];
//       pt.x = pt_world[0];
//       pt.y = pt_world[1];
//       pt.z = pt_world[2];
//     }
//   }

//   publishDepth();
// }

void MapVisual::publishMapAll()
{
  // Add debugging
  if (!map_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map pointer is null!");
    return;
  }

  if (!map_all_pub_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Publisher is null!");
    return;
  }

  if (map_->occupancy_buffer_.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map buffer is empty, skipping publishMapAll");
    return;
  }

  // Check if map bounds are properly initialized
  if (map_->map_params_.box_min_(0) == 0 && map_->map_params_.box_min_(1) == 0 && map_->map_params_.box_min_(2) == 0 &&
      map_->map_params_.box_max_(0) == 0 && map_->map_params_.box_max_(1) == 0 && map_->map_params_.box_max_(2) == 0) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map local bounds not initialized yet, skipping publishMapAll");
    return;
  }

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud1, cloud2;
  int point_count = 0;

  for (int x = map_->map_params_.box_min_(0); x < map_->map_params_.box_max_(0); ++x)
    for (int y = map_->map_params_.box_min_(1); y < map_->map_params_.box_max_(1); ++y)
      for (int z = map_->map_params_.box_min_(2); z < map_->map_params_.box_max_(2); ++z)
        // !!! to visualize occupancy_buffer_ value
        if (map_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->map_params_.min_occupancy_log_)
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
          point_count++;
        }

  cloud1.width = cloud1.points.size();
  cloud1.height = 1;
  cloud1.is_dense = true;
  cloud1.header.frame_id = frame_id_;
  sensor_msgs::msg::PointCloud2 cloud_msg;
  pcl::toROSMsg(cloud1, cloud_msg);
  cloud_msg.header.stamp = node_->now(); // Add timestamp

  map_all_pub_->publish(cloud_msg);

  // Output time and known volume
  double time_now = (node_->now() - map_start_time_).seconds();
  double known_volumn = 0;

  for (int x = map_->map_params_.box_min_(0); x < map_->map_params_.box_max_(0); ++x)
    for (int y = map_->map_params_.box_min_(1); y < map_->map_params_.box_max_(1); ++y)
      for (int z = map_->map_params_.box_min_(2); z < map_->map_params_.box_max_(2); ++z) {
        if (map_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->map_params_.clamp_min_log_ - 1e-3)
          known_volumn += 0.1 * 0.1 * 0.1;
      }

  std::ofstream file("/home/boboyu/workspaces/plan_ws/src/fast_planner/exploration_manager/resource/curve1.txt",
                     std::ios::app);
  file << "time:" << time_now << ",vol:" << known_volumn << std::endl;
}

void MapVisual::publishMapDist()
{
  // Add debugging
  if (!map_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map pointer is null in publishMapDist!");
    return;
  }

  if (!map_dist_pub_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map dist publisher is null!");
    return;
  }

  if (map_->distance_buffer_.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Distance buffer is empty, skipping publishMapDist");
    return;
  }

  // Check if map bounds are properly initialized
  if (map_->map_params_.box_min_.x() == 0 && map_->map_params_.box_min_.y() == 0 && map_->map_params_.box_min_.z() == 0 &&
      map_->map_params_.box_max_.x() == 0 && map_->map_params_.box_max_.y() == 0 && map_->map_params_.box_max_.z() == 0) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map box bounds not initialized yet, skipping publishMapDist");
    return;
  }

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud1, cloud2;
  for (int x = map_->map_params_.box_min_(0); x < map_->map_params_.box_max_(0); ++x)
    for (int y = map_->map_params_.box_min_(1); y < map_->map_params_.box_max_(1); ++y)
      for (int z = map_->map_params_.box_min_(2); z < map_->map_params_.box_max_(2); ++z)
        // !!! to visualize distance_buffer_ value
        if (map_->distance_buffer_[map_->toAddress(x, y, z)] < 0.30) {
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

void MapVisual::publishMapLocal()
{
  // Add debugging
  if (!map_) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map pointer is null in publishMapLocal!");
    return;
  }

  // Check if map bounds are properly initialized
  // Note! local_bound_min_ and local_bound_max_ are not initialized in the voxel_map!
  if (map_->local_bound_min_.x() == 0 && map_->local_bound_min_.y() == 0 && map_->local_bound_min_.z() == 0 &&
      map_->local_bound_max_.x() == 0 && map_->local_bound_max_.y() == 0 && map_->local_bound_max_.z() == 0) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map local bounds not initialized yet, skipping publishMapLocal");
    return;
  }

  if (map_->occupancy_buffer_.empty()) {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000, "[MapVisual] Map buffer is empty, skipping publishMapLocal");
    return;
  }

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::PointCloud<pcl::PointXYZ> cloud2;
  Eigen::Vector3i min_cut = map_->local_bound_min_;
  Eigen::Vector3i max_cut = map_->local_bound_max_;
  map_->boundIndex(min_cut);
  map_->boundIndex(max_cut);

  for (int x = min_cut(0); x <= max_cut(0); ++x)
    for (int y = min_cut(1); y <= max_cut(1); ++y)
      for (int z = map_->map_params_.box_min_(2); z < map_->map_params_.box_max_(2); ++z) {
        if (map_->occupancy_buffer_[map_->toAddress(x, y, z)] > map_->map_params_.min_occupancy_log_) {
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

// void MapVisual::publishUnknown()
// {
//   pcl::PointXYZ pt;
//   pcl::PointCloud<pcl::PointXYZ> cloud;
//   // To visualize only locally around the agent
//   // Eigen::Vector3i min_cut = map_->local_bound_min_;
//   // Eigen::Vector3i max_cut = map_->local_bound_max_;
//   // map_->boundIndex(max_cut);
//   // map_->boundIndex(min_cut);
//   // To visualize the unknown in the whole map
//   Eigen::Vector3i min_cut = Eigen::Vector3i(0, 0, 0);
//   Eigen::Vector3i max_cut = map_->map_params_.map_voxel_num_ - Eigen::Vector3i(1, 1, 1);

//   for (int x = min_cut(0); x <= max_cut(0); ++x)
//     for (int y = min_cut(1); y <= max_cut(1); ++y)
//       for (int z = min_cut(2); z <= max_cut(2); ++z) {
//         if (map_->occupancy_buffer_[map_->toAddress(x, y, z)] < map_->map_params_.clamp_min_log_ - 1e-3) {
//           Eigen::Vector3d pos;
//           map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
//           if (pos(2) > visualization_truncate_height_)
//             continue;
//           if (pos(2) < visualization_truncate_low_)
//             continue;
//           pt.x = pos(0);
//           pt.y = pos(1);
//           pt.z = pos(2);
//           cloud.push_back(pt);
//         }
//       }
//   cloud.width = cloud.points.size();
//   cloud.height = 1;
//   cloud.is_dense = true;
//   cloud.header.frame_id = frame_id_;
//   sensor_msgs::msg::PointCloud2 cloud_msg;
//   pcl::toROSMsg(cloud, cloud_msg);
//   unknown_pub_->publish(cloud_msg);
// }

// void MapVisual::publishDepth()
// {
//   pcl::PointXYZ pt;
//   pcl::PointCloud<pcl::PointXYZ> cloud;
//   for (int i = 0; i < proj_points_cnt; ++i) {
//     cloud.push_back(point_cloud_.points[i]);
//   }
//   cloud.width = cloud.points.size();
//   cloud.height = 1;
//   cloud.is_dense = true;
//   cloud.header.frame_id = frame_id_;
//   sensor_msgs::msg::PointCloud2 cloud_msg;
//   pcl::toROSMsg(cloud, cloud_msg);
//   depth_pub_->publish(cloud_msg);
// }

// void MapVisual::publishUpdateRange()
// {
//   Eigen::Vector3d esdf_min_pos, esdf_max_pos, cube_pos, cube_scale;
//   visualization_msgs::msg::Marker mk;
//   map_->indexToPos(map_->local_bound_min_, esdf_min_pos);
//   map_->indexToPos(map_->local_bound_max_, esdf_max_pos);

//   cube_pos = 0.5 * (esdf_min_pos + esdf_max_pos);
//   cube_scale = esdf_max_pos - esdf_min_pos;
//   mk.header.frame_id = frame_id_;
//   mk.header.stamp = node_->now();
//   mk.type = visualization_msgs::msg::Marker::CUBE;
//   mk.action = visualization_msgs::msg::Marker::ADD;
//   mk.id = 0;
//   mk.pose.position.x = cube_pos(0);
//   mk.pose.position.y = cube_pos(1);
//   mk.pose.position.z = cube_pos(2);
//   mk.scale.x = cube_scale(0);
//   mk.scale.y = cube_scale(1);
//   mk.scale.z = cube_scale(2);
//   mk.color.a = 0.3;
//   mk.color.r = 1.0;
//   mk.color.g = 0.0;
//   mk.color.b = 0.0;
//   mk.pose.orientation.w = 1.0;
//   mk.pose.orientation.x = 0.0;
//   mk.pose.orientation.y = 0.0;
//   mk.pose.orientation.z = 0.0;

//   update_range_pub_->publish(mk);
// }

// void MapVisual::publishESDF()
// {
//   double dist;
//   pcl::PointCloud<pcl::PointXYZI> cloud;
//   pcl::PointXYZI pt;

//   const double min_dist = 0.0;
//   const double max_dist = 3.0;

//   Eigen::Vector3i min_cut = map_->local_bound_min_ - Eigen::Vector3i(map_->map_params_.local_map_margin_,
//                                                                      map_->map_params_.local_map_margin_,
//                                                                      map_->map_params_.local_map_margin_);
//   Eigen::Vector3i max_cut = map_->local_bound_max_ + Eigen::Vector3i(map_->map_params_.local_map_margin_,
//                                                                      map_->map_params_.local_map_margin_,
//                                                                      map_->map_params_.local_map_margin_);
//   map_->boundIndex(min_cut);
//   map_->boundIndex(max_cut);

//   for (int x = min_cut(0); x <= max_cut(0); ++x)
//     for (int y = min_cut(1); y <= max_cut(1); ++y) {
//       Eigen::Vector3d pos;
//       map_->indexToPos(Eigen::Vector3i(x, y, 1), pos);
//       pos(2) = esdf_slice_height_;
//       dist = map_->getDistance(pos);
//       dist = std::min(dist, max_dist);
//       dist = std::max(dist, min_dist);
//       pt.x = pos(0);
//       pt.y = pos(1);
//       pt.z = -0.2;
//       pt.intensity = (dist - min_dist) / (max_dist - min_dist);
//       cloud.push_back(pt);
//     }

//   cloud.width = cloud.points.size();
//   cloud.height = 1;
//   cloud.is_dense = true;
//   cloud.header.frame_id = frame_id_;
//   sensor_msgs::msg::PointCloud2 cloud_msg;
//   pcl::toROSMsg(cloud, cloud_msg);

//   esdf_pub_->publish(cloud_msg);
// }

void MapVisual::publishLocalMapOccupancy()
{
  if (!local_map_ || local_map_->occupancy_buffer_.empty()) return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  const auto& params = local_map_->map_params_;
  for (int x = 0; x < params.map_voxel_num_(0); ++x)
    for (int y = 0; y < params.map_voxel_num_(1); ++y)
      for (int z = 0; z < params.map_voxel_num_(2); ++z)
        if (local_map_->occupancy_buffer_[local_map_->toAddress(x, y, z)] > params.min_occupancy_log_) {
          Eigen::Vector3d pos;
          local_map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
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
  local_map_occ_pub_->publish(cloud_msg);

  // Also publish local distance map alongside
  publishLocalMapDist();
}

void MapVisual::publishLocalMapDist()
{
  if (!local_map_ || local_map_->distance_buffer_.empty()) return;

  pcl::PointXYZ pt;
  pcl::PointCloud<pcl::PointXYZ> cloud;

  const auto& params = local_map_->map_params_;
  for (int x = 0; x < params.map_voxel_num_(0); ++x)
    for (int y = 0; y < params.map_voxel_num_(1); ++y)
      for (int z = 0; z < params.map_voxel_num_(2); ++z)
        if (local_map_->distance_buffer_[local_map_->toAddress(x, y, z)] < 0.30) {
          Eigen::Vector3d pos;
          local_map_->indexToPos(Eigen::Vector3i(x, y, z), pos);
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
  local_map_dist_pub_->publish(cloud_msg);
}

void MapVisual::publishSFCPolyhedra(const std::vector<utilities::SFCPolyhedron>& sfcPolys, int ref_box_idx)
{
  if (sfcPolys.empty()) {
    // If no polyhedra, clear existing markers
    if (!last_sfcPolys_.empty()) {
      visualization_msgs::msg::Marker clearMarker;
      clearMarker.header.stamp = node_->get_clock()->now();
      clearMarker.header.frame_id = frame_id_;
      clearMarker.action = visualization_msgs::msg::Marker::DELETEALL;
      clearMarker.ns = "sfc_mesh";
      sfc_mesh_pub_->publish(clearMarker);

      clearMarker.ns = "sfc_edge";
      sfc_edge_pub_->publish(clearMarker);

      clearMarker.ns = "sfc_ref_mesh";
      sfc_ref_mesh_pub_->publish(clearMarker);

      clearMarker.ns = "sfc_ref_edge";
      sfc_ref_edge_pub_->publish(clearMarker);

      last_sfcPolys_.clear();
    }
    return;
  }

  // Throttle visualization updates to at most 2 Hz
  static auto last_sfc_vis_time = std::chrono::steady_clock::now();
  auto current_time = std::chrono::steady_clock::now();
  auto time_since_last_vis = std::chrono::duration<double>(current_time - last_sfc_vis_time).count();
  if (time_since_last_vis < 0.5) {
    return;
  }

  // Convert H-representation to triangle meshes
  Eigen::Matrix3Xd mesh(3, 0), curTris(3, 0), oldTris(3, 0);
  int total_vertices = 0;
  int max_total_vertices = 10000;  // Safety limit to prevent memory explosion
  int max_total_triangles = 30000; // Safety limit for triangle count
  int total_triangles = 0;

  for (size_t id = 0; id < sfcPolys.size(); id++) {
    // Safety limits
    if (total_vertices > max_total_vertices || total_triangles > max_total_triangles) {
      RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Vertex count limit reached (%d) or Triangle count limit reached (%d), skipping remaining polyhedra", max_total_vertices, max_total_triangles);
      break;
    }

    oldTris = mesh;
    Eigen::Matrix<double, 3, -1, Eigen::ColMajor> vPoly;

    // Convert H-representation to V-representation
    bool success = false;
    try {
      sfc_vis_utils::enumerateVs(sfcPolys[id].hPoly, sfcPolys[id].interiorPoint, vPoly);
      success = (vPoly.cols() > 0);
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Exception in vertex enumeration for polyhedron %zu: %s", id, e.what());
      continue;
    } catch (...) {
      RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Unknown exception in vertex enumeration for polyhedron %zu", id);
      continue;
    }

    if (!success || vPoly.cols() == 0) {
      RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Polyhedron %zu failed vertex enumeration or has no vertices", id);
      continue;
    }

    total_vertices += vPoly.cols();

    // Convert vertices to triangle mesh using quickhull
    try {
      quickhull::QuickHull<double> qh;
      const double qhullEps = quickhull::defaultEps<double>();
      auto cvxHull = qh.getConvexHull(vPoly.data(), vPoly.cols(), false, true, qhullEps);
      const auto& idBuffer = cvxHull.getIndexBuffer();

      if (idBuffer.size() % 3 != 0) {
        RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Invalid triangle count for polyhedron %zu", id);
        continue;
      }

      const int tris_this_poly = idBuffer.size() / 3;
      total_triangles += tris_this_poly;

      curTris.resize(3, 3 * tris_this_poly);
      for (size_t i = 0; i < idBuffer.size(); i += 3) {
        const int base = i / 3;
        curTris.col(3 * base + 0) = vPoly.col(idBuffer[i]);
        curTris.col(3 * base + 1) = vPoly.col(idBuffer[i + 1]);
        curTris.col(3 * base + 2) = vPoly.col(idBuffer[i + 2]);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Exception in mesh generation for polyhedron %zu: %s", id, e.what());
      continue;
    } catch (...) {
      RCLCPP_WARN(node_->get_logger(), "SFC Visualization: Unknown exception in mesh generation for polyhedron %zu", id);
      continue;
    }

    // Combine meshes
    mesh.resize(3, oldTris.cols() + curTris.cols());
    mesh.leftCols(oldTris.cols()) = oldTris;
    mesh.rightCols(curTris.cols()) = curTris;
  }

  // Publish mesh markers
  if (mesh.cols() > 0) {
    visualization_msgs::msg::Marker meshMarker, edgeMarker;
    meshMarker.header.stamp = node_->get_clock()->now();
    meshMarker.header.frame_id = frame_id_;
    meshMarker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
    meshMarker.action = visualization_msgs::msg::Marker::ADD;
    meshMarker.ns = "sfc_mesh";
    meshMarker.id = 0;
    meshMarker.scale.x = meshMarker.scale.y = meshMarker.scale.z = 1.0;
    meshMarker.color.r = 0.5;
    meshMarker.color.g = 1.0;
    meshMarker.color.b = 0.5;
    meshMarker.color.a = 0.1;
    meshMarker.pose.orientation.w = 1.0;

    edgeMarker = meshMarker;
    edgeMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
    edgeMarker.ns = "sfc_edge";
    edgeMarker.color.r = 0.5;
    edgeMarker.color.g = 0.8;
    edgeMarker.color.b = 1.0;
    edgeMarker.color.a = 0.4;
    edgeMarker.scale.x = 0.02;

    // Add triangle vertices and edges
    const int num_triangles = mesh.cols() / 3;
    meshMarker.points.reserve(mesh.cols());
    edgeMarker.points.reserve(mesh.cols() * 2); // Each triangle has 3 edges, so 6 points per triangle

    for (int i = 0; i < num_triangles; ++i) {
      const int base = i * 3;
      std::array<Eigen::Vector3d, 3> tri_vertices = {
        mesh.col(base), mesh.col(base + 1), mesh.col(base + 2)};

      // Add triangle to mesh
      for (const auto& vertex : tri_vertices) {
        geometry_msgs::msg::Point pt;
        pt.x = vertex.x();
        pt.y = vertex.y();
        pt.z = vertex.z();
        meshMarker.points.push_back(pt);
      }

      // Add triangle edges
      for (size_t j = 0; j < 3; ++j) {
        const auto& v1 = tri_vertices[j];
        const auto& v2 = tri_vertices[(j + 1) % 3];

        geometry_msgs::msg::Point pt1, pt2;
        pt1.x = v1.x();
        pt1.y = v1.y();
        pt1.z = v1.z();
        pt2.x = v2.x();
        pt2.y = v2.y();
        pt2.z = v2.z();

        edgeMarker.points.push_back(pt1);
        edgeMarker.points.push_back(pt2);
      }
    }

    sfc_mesh_pub_->publish(meshMarker);
    sfc_edge_pub_->publish(edgeMarker);
  }

  // ---- Ref-state box: highlight in semi-transparent purple (mesh + bright edges) ----
  if (ref_box_idx >= 0 && ref_box_idx < static_cast<int>(sfcPolys.size())) {
    Eigen::Matrix<double, 3, -1, Eigen::ColMajor> vPoly;
    bool success = false;
    try {
      sfc_vis_utils::enumerateVs(sfcPolys[ref_box_idx].hPoly, sfcPolys[ref_box_idx].interiorPoint, vPoly);
      success = (vPoly.cols() > 0);
    } catch (...) {
    }

    if (success) {
      Eigen::Matrix3Xd refMesh(3, 0);
      try {
        quickhull::QuickHull<double> qh;
        auto cvxHull = qh.getConvexHull(vPoly.data(), vPoly.cols(), false, true, quickhull::defaultEps<double>());
        const auto& idBuffer = cvxHull.getIndexBuffer();
        if (idBuffer.size() % 3 == 0) {
          const int tris = idBuffer.size() / 3;
          refMesh.resize(3, 3 * tris);
          for (size_t i = 0; i < idBuffer.size(); i += 3) {
            int base = i / 3;
            refMesh.col(3 * base + 0) = vPoly.col(idBuffer[i]);
            refMesh.col(3 * base + 1) = vPoly.col(idBuffer[i + 1]);
            refMesh.col(3 * base + 2) = vPoly.col(idBuffer[i + 2]);
          }
        }
      } catch (...) {
      }

      if (refMesh.cols() > 0) {
        // Mesh: semi-transparent purple fill
        visualization_msgs::msg::Marker refMeshMarker;
        refMeshMarker.header.stamp = node_->get_clock()->now();
        refMeshMarker.header.frame_id = frame_id_;
        refMeshMarker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
        refMeshMarker.action = visualization_msgs::msg::Marker::ADD;
        refMeshMarker.ns = "sfc_ref_mesh";
        refMeshMarker.id = 0;
        refMeshMarker.scale.x = refMeshMarker.scale.y = refMeshMarker.scale.z = 1.0;
        refMeshMarker.color.r = 0.7;
        refMeshMarker.color.g = 0.0;
        refMeshMarker.color.b = 1.0;
        refMeshMarker.color.a = 0.25;
        refMeshMarker.pose.orientation.w = 1.0;

        // Edge: bright magenta/purple, thick, fully opaque
        visualization_msgs::msg::Marker refEdgeMarker;
        refEdgeMarker.header = refMeshMarker.header;
        refEdgeMarker.type = visualization_msgs::msg::Marker::LINE_LIST;
        refEdgeMarker.action = visualization_msgs::msg::Marker::ADD;
        refEdgeMarker.ns = "sfc_ref_edge";
        refEdgeMarker.id = 0;
        refEdgeMarker.scale.x = 0.02; // thicker than the normal 0.02 edge
        refEdgeMarker.color.r = 0.9;
        refEdgeMarker.color.g = 0.0;
        refEdgeMarker.color.b = 1.0;
        refEdgeMarker.color.a = 1.0; // fully opaque so it's always visible
        refEdgeMarker.pose.orientation.w = 1.0;

        const int num_ref_tris = refMesh.cols() / 3;
        refMeshMarker.points.reserve(refMesh.cols());
        refEdgeMarker.points.reserve(refMesh.cols() * 2);
        for (int i = 0; i < num_ref_tris; ++i) {
          std::array<Eigen::Vector3d, 3> tv = {
            refMesh.col(3 * i), refMesh.col(3 * i + 1), refMesh.col(3 * i + 2)};
          for (int j = 0; j < 3; ++j) {
            geometry_msgs::msg::Point pt;
            pt.x = tv[j].x();
            pt.y = tv[j].y();
            pt.z = tv[j].z();
            refMeshMarker.points.push_back(pt);
          }
          for (int j = 0; j < 3; ++j) {
            geometry_msgs::msg::Point p1, p2;
            p1.x = tv[j].x();
            p1.y = tv[j].y();
            p1.z = tv[j].z();
            p2.x = tv[(j + 1) % 3].x();
            p2.y = tv[(j + 1) % 3].y();
            p2.z = tv[(j + 1) % 3].z();
            refEdgeMarker.points.push_back(p1);
            refEdgeMarker.points.push_back(p2);
          }
        }
        sfc_ref_mesh_pub_->publish(refMeshMarker);
        sfc_ref_edge_pub_->publish(refEdgeMarker);
      }
    }
  } else {
    // Clear both ref-box markers
    visualization_msgs::msg::Marker clearRef;
    clearRef.header.stamp = node_->get_clock()->now();
    clearRef.header.frame_id = frame_id_;
    clearRef.action = visualization_msgs::msg::Marker::DELETEALL;
    clearRef.ns = "sfc_ref_mesh";
    sfc_ref_mesh_pub_->publish(clearRef);
    clearRef.ns = "sfc_ref_edge";
    sfc_ref_edge_pub_->publish(clearRef);
  }

  last_sfcPolys_ = sfcPolys;
  last_sfc_vis_time = current_time;
}