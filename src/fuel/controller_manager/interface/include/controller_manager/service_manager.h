#pragma once

#include "controller_manager_types.h"
#include "utilities/common_types.h"
#include <Eigen/Core>
#include <atomic>
#include <cstdint>
#include <geometry_msgs/msg/point.hpp>
#include <mutex>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <utilities/voxel_map.h>
#include <vector>

#include "quadrotor_msgs/srv/get_local_map_data.hpp"
#include "quadrotor_msgs/srv/get_map_data.hpp"
#include "quadrotor_msgs/srv/get_map_param.hpp"

namespace ctrl_manager
{

  class ServiceManager
  {
  public:
    ServiceManager(std::shared_ptr<rclcpp::Node> node, const utilities::AllParams& params);

    bool updateMapParam(std::shared_ptr<VoxelMap> voxel_map_ptr = nullptr,
                        std::shared_ptr<VoxelMap> local_voxel_map_ptr = nullptr);
    // Blocking map update; used once at init
    bool syncUpdateMapData(std::shared_ptr<VoxelMap> voxel_map_ptr = nullptr);

    // --- Non-blocking global map update ---
    void requestMapData();
    bool pollMapData(std::shared_ptr<VoxelMap> voxel_map_ptr);

    // --- Non-blocking local map update ---
    void requestLocalMapData();
    bool pollLocalMapData(std::shared_ptr<VoxelMap> voxel_map_ptr);

    bool hasNewMap(std::uint64_t since_version) const;
    std::uint64_t currentVersion() const;
    bool hasNewLocalMap(std::uint64_t since_version) const;
    std::uint64_t currentLocalVersion() const;

    std::string computeMD5(const std::vector<double>& data);

  private:
    std::shared_ptr<rclcpp::Node> node_;
    std::vector<int8_t> inflated_map_;
    rclcpp::Client<quadrotor_msgs::srv::GetMapData>::SharedPtr map_data_client_;
    rclcpp::Client<quadrotor_msgs::srv::GetLocalMapData>::SharedPtr local_map_data_client_;
    rclcpp::Client<quadrotor_msgs::srv::GetMapParam>::SharedPtr map_param_client_;

    // --- Global map in-flight request state ---
    std::atomic<bool> request_in_flight_{false};
    rclcpp::Client<quadrotor_msgs::srv::GetMapData>::SharedFuture global_map_future_;
    bool global_map_future_valid_{false};

    // --- Local map in-flight request state ---
    std::atomic<bool> local_request_in_flight_{false};
    rclcpp::Client<quadrotor_msgs::srv::GetLocalMapData>::SharedFuture local_map_future_;
    bool local_map_future_valid_{false};

    // --- Global map cache ---
    std::mutex cache_mtx_;
    std::vector<double> cache_raw_;
    std::vector<int8_t> cache_inflate_;
    std::vector<double> cache_distance_;
    std::vector<double> cache_distance_neg_;
    bool cache_valid_ = false;

    // --- map version ---
    std::uint64_t map_version_{0};
    std::uint64_t local_map_version_{0};
    mutable std::mutex version_mtx_;
    mutable std::mutex local_version_mtx_;

    /// Update dynamic local VoxelMap params
    void applyLocalMapParams(std::shared_ptr<VoxelMap> voxel_map_ptr,
                             const quadrotor_msgs::srv::GetLocalMapData::Response& resp);

    rclcpp::CallbackGroup::SharedPtr cb_group_;

    int timeout_map_;        // timeout for synchronous map data update (in milliseconds)
    double map_update_freq_; // frequency for map data update (in Hz)
    int max_poll_failures_;  // max consecutive poll failures before reporting stale map
    int global_poll_fail_count_{0};
    int local_poll_fail_count_{0};
  };

} // namespace ctrl_manager
