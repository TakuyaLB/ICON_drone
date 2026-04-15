#include "controller_manager/service_manager.h"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <openssl/evp.h>
#include <shared_mutex>
#include <sstream>

using namespace std::chrono_literals;

namespace ctrl_manager
{
  ServiceManager::ServiceManager(std::shared_ptr<rclcpp::Node> node, const utilities::AllParams& params)
  : node_(node),
    timeout_map_(static_cast<int>(params.tunning_params.timeout_map_init * 1000)),
    map_update_freq_(params.tunning_params.global_map_update_freq),
    max_poll_failures_(params.tunning_params.max_poll_failures)
  {
    map_data_client_ = node->create_client<quadrotor_msgs::srv::GetMapData>(
      "/get_map_Data");
    local_map_data_client_ = node->create_client<quadrotor_msgs::srv::GetLocalMapData>(
      "/get_local_map_Data");
    map_param_client_ = node->create_client<quadrotor_msgs::srv::GetMapParam>(
      "/get_map_param");
  }

  bool ServiceManager::updateMapParam(std::shared_ptr<VoxelMap> voxel_map_ptr,
                                      std::shared_ptr<VoxelMap> local_voxel_map_ptr)
  {
    VoxelMapParam map_param;
    auto request = std::make_shared<quadrotor_msgs::srv::GetMapParam::Request>();

    while (!map_param_client_->wait_for_service(1s)) {
      if (!rclcpp::ok()) {
        RCLCPP_ERROR(node_->get_logger(), "Interrupted while waiting for the service. Exiting.");
        return false;
      }
      RCLCPP_INFO(node_->get_logger(), "map param service not available, waiting again...");
    }

    auto result = map_param_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result) == rclcpp::FutureReturnCode::SUCCESS) {
      auto response = result.get();

      // Convert response to MapParam struct and store it
      map_param.map_origin_ = Eigen::Vector3d(response->map_origin.x, response->map_origin.y, response->map_origin.z);
      map_param.map_size_ = Eigen::Vector3d(response->map_size.x, response->map_size.y, response->map_size.z);
      map_param.map_min_boundary_ = Eigen::Vector3d(response->map_min_boundary.x, response->map_min_boundary.y, response->map_min_boundary.z);
      map_param.map_max_boundary_ = Eigen::Vector3d(response->map_max_boundary.x, response->map_max_boundary.y, response->map_max_boundary.z);

      map_param.map_voxel_num_ = Eigen::Vector3i(response->map_voxel_num[0], response->map_voxel_num[1], response->map_voxel_num[2]);
      map_param.resolution_ = response->resolution;
      map_param.resolution_inv_ = response->resolution_inv;

      map_param.box_min_ = Eigen::Vector3i(response->box_min[0], response->box_min[1], response->box_min[2]);
      map_param.box_max_ = Eigen::Vector3i(response->box_max[0], response->box_max[1], response->box_max[2]);
      map_param.box_mind_ = Eigen::Vector3d(response->box_mind.x, response->box_mind.y, response->box_mind.z);
      map_param.box_maxd_ = Eigen::Vector3d(response->box_maxd.x, response->box_maxd.y, response->box_maxd.z);

      // logit
      map_param.clamp_min_log_ = response->clamp_min_log;
      map_param.min_occupancy_log_ = response->min_occupancy_log;

      map_param.buffer_size_ = map_param.map_voxel_num_(0) * map_param.map_voxel_num_(1) * map_param.map_voxel_num_(2);
      map_param.min_esdf_ = Eigen::Vector3i::Zero();
      map_param.max_esdf_ = map_param.map_voxel_num_ - Eigen::Vector3i::Ones();

      map_param.local_map_size_ = Eigen::Vector3d(response->local_map_size.x, response->local_map_size.y, response->local_map_size.z);

      // store the map_param in the voxel_map_ptr
      voxel_map_ptr->map_params_ = map_param;

      // --- Initialize local VoxelMap: static params only (set once) ---
      if (local_voxel_map_ptr) {
        auto& lp = local_voxel_map_ptr->map_params_;
        lp.resolution_ = map_param.resolution_;
        lp.resolution_inv_ = map_param.resolution_inv_;
        lp.clamp_min_log_ = map_param.clamp_min_log_;
        lp.min_occupancy_log_ = map_param.min_occupancy_log_;
        lp.local_map_size_ = map_param.local_map_size_;
      }

      RCLCPP_INFO(node_->get_logger(), "Map param updated successfully with map_size: [%.2f, %.2f, %.2f]",
                  map_param.map_size_.x(), map_param.map_size_.y(), map_param.map_size_.z());
    } else {
      RCLCPP_ERROR(node_->get_logger(), "Map param service call failed");
      return false;
    }
    return true;
  }

  // Synchronous version of updateMapData with timeout and caching
  bool ServiceManager::syncUpdateMapData(std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    std::chrono::milliseconds timeout(timeout_map_);
    auto req = std::make_shared<quadrotor_msgs::srv::GetMapData::Request>();

    std::vector<double> occupancy_buffer;
    std::vector<int8_t> occupancy_buffer_inflate;
    std::vector<double> distance_buffer;
    std::vector<double> distance_buffer_neg;

    // If service is not available, try using cached data
    if (!map_data_client_->wait_for_service(std::chrono::milliseconds(100))) {
      std::lock_guard<std::mutex> lk(cache_mtx_);
      if (!cache_valid_) {
        RCLCPP_ERROR(node_->get_logger(), "MapData service unavailable and no cache yet");
        return false;
      }
      occupancy_buffer = cache_raw_;
      occupancy_buffer_inflate = cache_inflate_;
      distance_buffer = cache_distance_;
      distance_buffer_neg = cache_distance_neg_;
      voxel_map_ptr->setMapData(occupancy_buffer, occupancy_buffer_inflate, distance_buffer, distance_buffer_neg);

      RCLCPP_WARN(node_->get_logger(), "MapData service unavailable, using cached map");
      return true;
    }

    // Send request
    auto fut = map_data_client_->async_send_request(req);
    auto deadline = std::chrono::steady_clock::now() + timeout;
    bool ready = false;

    // Wait until ready or timeout
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
      if (!fut.valid()) {
        RCLCPP_ERROR(node_->get_logger(), "Failed to create future for MapData request");
        return false;
      }
      if (fut.wait_for(std::chrono::milliseconds(timeout)) == std::future_status::ready) {
        ready = true;
        break;
      }
      RCLCPP_WARN(node_->get_logger(), "MapData request timeout, no response received");
    }

    // Timeout: use cached map
    if (!ready) {
      std::lock_guard<std::mutex> lk(cache_mtx_);
      if (!cache_valid_) {
        RCLCPP_WARN(node_->get_logger(), "MapData request timeout and no cache yet");
        return false;
      }
      occupancy_buffer = cache_raw_;
      occupancy_buffer_inflate = cache_inflate_;
      distance_buffer = cache_distance_;
      distance_buffer_neg = cache_distance_neg_;
      voxel_map_ptr->setMapData(occupancy_buffer, occupancy_buffer_inflate, distance_buffer, distance_buffer_neg);
      RCLCPP_WARN(node_->get_logger(), "MapData request timeout, used cached map");
      return true;
    }

    // fresh response
    // TODO move from resp instead of copying?
    // NOTE this may be unnecessary due to compiler optimizations
    auto resp = fut.get();
    if (!resp) {
      RCLCPP_ERROR(node_->get_logger(), "resp not ready");
      return false;
    }
    std::lock_guard<std::mutex> lk(cache_mtx_);
    occupancy_buffer = resp->occupancy_buffer;
    occupancy_buffer_inflate = resp->occupancy_buffer_inflate;
    distance_buffer = resp->distance_buffer;
    // distance_buffer = voxel_map_ptr->rowMajorToColumnMajor(resp->distance_buffer, voxel_map_ptr); //!!! Serena MPC use column major, but Astar may use row major.
    distance_buffer_neg = resp->distance_buffer_neg;

    // // checksum verification
    // std::string local_checksum = computeMD5(distance_buffer);
    // std::string distance_buffer_checksum_received = resp->checksum;
    // if (local_checksum != distance_buffer_checksum_received) {
    //   RCLCPP_ERROR(node_->get_logger(),
    //                "distance_buffer Checksum mismatch! expected=%s, received=%s",
    //                distance_buffer_checksum_received.c_str(), local_checksum.c_str());
    // }

    cache_raw_ = occupancy_buffer;
    cache_inflate_ = occupancy_buffer_inflate;
    cache_distance_ = distance_buffer;
    cache_distance_neg_ = distance_buffer_neg;
    cache_valid_ = true;
    ++map_version_;

    voxel_map_ptr->setMapData(occupancy_buffer,
                              occupancy_buffer_inflate,
                              distance_buffer,
                              distance_buffer_neg);
    timeout_map_ = static_cast<int>(1 / map_update_freq_ * 1000 * 0.8); // update timeout according to update frequency after the first initialization, 80% of the period
    return true;
  }

  // Non-blocking global map
  void ServiceManager::requestMapData()
  {
    // Skip if a request is already in flight
    bool expected = false;
    if (!request_in_flight_.compare_exchange_strong(expected, true)) {
      return;
    }

    if (!map_data_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                           "get_map_Data service not ready; skipping request");
      request_in_flight_.store(false);
      return;
    }

    auto req = std::make_shared<quadrotor_msgs::srv::GetMapData::Request>();
    global_map_future_ = map_data_client_->async_send_request(req);
    global_map_future_valid_ = true;
  }

  // Non-blocking global map: poll for response and apply
  bool ServiceManager::pollMapData(std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    // Nothing in flight
    if (!request_in_flight_.load() || !global_map_future_valid_) {
      ++global_poll_fail_count_;
      RCLCPP_ERROR(node_->get_logger(),
                   "[Global map] No request in flight, using last map (%d consecutive failures)",
                   global_poll_fail_count_);
      return (global_poll_fail_count_ <= max_poll_failures_);
    }

    // Check if the future is ready (non-blocking)
    if (global_map_future_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
      ++global_poll_fail_count_;
      if (global_poll_fail_count_ > 1)
        RCLCPP_ERROR(node_->get_logger(),
                     "[Global map] Future not ready, using last map (%d consecutive failures)",
                     global_poll_fail_count_);
      return (global_poll_fail_count_ <= max_poll_failures_);
    }

    // Response is ready — apply it
    global_map_future_valid_ = false;
    request_in_flight_.store(false);

    auto resp = global_map_future_.get();
    if (!resp) {
      ++global_poll_fail_count_;
      RCLCPP_ERROR(node_->get_logger(),
                   "[Global map] Response was null (%d consecutive failures), using last map",
                   global_poll_fail_count_);
      return (global_poll_fail_count_ <= max_poll_failures_);
    }

    // Success — reset failure counter
    if (global_poll_fail_count_ > 1) {
      RCLCPP_INFO(node_->get_logger(),
                  "[Global map] Recovered after %d consecutive poll failures", global_poll_fail_count_);
    }
    global_poll_fail_count_ = 0;

    // Move data directly into the VoxelMap (setMapData moves internally, resp is
    // exclusively ours after future.get(), so moving from resp fields is safe)
    voxel_map_ptr->setMapData(resp->occupancy_buffer,
                              resp->occupancy_buffer_inflate,
                              resp->distance_buffer,
                              resp->distance_buffer_neg);

    std::lock_guard<std::mutex> lk(version_mtx_);
    ++map_version_;

    return true;
  }

  // Non-blocking local map: fire request
  void ServiceManager::requestLocalMapData()
  {
    // Skip if a request is already in flight
    bool expected = false;
    if (!local_request_in_flight_.compare_exchange_strong(expected, true)) {
      return; // previous request still pending
    }

    if (!local_map_data_client_->service_is_ready()) {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 400,
                           "get_local_map_Data service not ready; skipping request");
      local_request_in_flight_.store(false);
      return;
    }

    auto req = std::make_shared<quadrotor_msgs::srv::GetLocalMapData::Request>();

    local_map_future_ = local_map_data_client_->async_send_request(req);
    local_map_future_valid_ = true;
  }

  // Non-blocking local map: poll for response and apply
  bool ServiceManager::pollLocalMapData(std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    if (!local_request_in_flight_.load() || !local_map_future_valid_) {
      ++local_poll_fail_count_;
      RCLCPP_ERROR(node_->get_logger(),
                   "[Local map] No request in flight, using last local map (%d consecutive failures)",
                   local_poll_fail_count_);
      return (local_poll_fail_count_ <= max_poll_failures_);
    }

    if (local_map_future_.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
      ++local_poll_fail_count_;
      if (global_poll_fail_count_ > 1)
        RCLCPP_ERROR(node_->get_logger(),
                     "[Local map] Future not ready, using last local map (%d consecutive failures)",
                     local_poll_fail_count_);
      return (local_poll_fail_count_ <= max_poll_failures_);
    }

    local_map_future_valid_ = false;
    local_request_in_flight_.store(false);

    auto resp = local_map_future_.get();
    if (!resp) {
      ++local_poll_fail_count_;
      RCLCPP_ERROR(node_->get_logger(),
                   "[Local map] Response was null (%d consecutive failures), using last local map",
                   local_poll_fail_count_);
      return (local_poll_fail_count_ <= max_poll_failures_);
    }

    if (local_poll_fail_count_ > 1) {
      RCLCPP_INFO(node_->get_logger(),
                  "[Local map] Recovered after %d consecutive poll failures", local_poll_fail_count_);
    }
    local_poll_fail_count_ = 0;

    applyLocalMapParams(voxel_map_ptr, *resp);
    voxel_map_ptr->setMapData(resp->occupancy_buffer,
                              resp->occupancy_buffer_inflate,
                              resp->distance_buffer,
                              resp->distance_buffer_neg);

    std::lock_guard<std::mutex> lk_v(local_version_mtx_);
    ++local_map_version_;

    return true;
  }

  // --- Update dynamic local VoxelMap params from each GetLocalMapData response ---
  //   - map_origin_:        min corner of the local map in world frame (shifts with agent)
  //   - map_voxel_num_:     may shrink near global map boundaries due to clamping
  //   - All derived fields: map_size_, boundaries, buffer_size_, esdf bounds, box bounds
  // Static params (resolution, logit thresholds, local_map_size) are set once in updateMapParam().
  void ServiceManager::applyLocalMapParams(
    std::shared_ptr<VoxelMap> voxel_map_ptr,
    const quadrotor_msgs::srv::GetLocalMapData::Response& resp)
  {
    auto& p = voxel_map_ptr->map_params_;

    p.map_origin_ = Eigen::Vector3d(resp.local_origin.x, resp.local_origin.y, resp.local_origin.z);
    p.map_voxel_num_ = Eigen::Vector3i(resp.local_voxel_num[0], resp.local_voxel_num[1], resp.local_voxel_num[2]);

    p.map_size_ = p.map_voxel_num_.cast<double>() * p.resolution_;
    p.map_min_boundary_ = p.map_origin_;
    p.map_max_boundary_ = p.map_origin_ + p.map_size_;

    p.buffer_size_ = p.map_voxel_num_(0) * p.map_voxel_num_(1) * p.map_voxel_num_(2);
    p.min_esdf_ = Eigen::Vector3i::Zero();
    p.max_esdf_ = p.map_voxel_num_ - Eigen::Vector3i::Ones();

    p.box_min_ = Eigen::Vector3i::Zero();
    p.box_max_ = p.map_voxel_num_;
    p.box_mind_ = p.map_min_boundary_;
    p.box_maxd_ = p.map_max_boundary_;
  }

  bool ServiceManager::hasNewLocalMap(std::uint64_t since_version) const
  {
    std::lock_guard<std::mutex> lk(local_version_mtx_);
    return local_map_version_ > since_version;
  }

  std::uint64_t ServiceManager::currentLocalVersion() const
  {
    std::lock_guard<std::mutex> lk(local_version_mtx_);
    return local_map_version_;
  }

  std::string ServiceManager::computeMD5(const std::vector<double>& data)
  {
    EVP_MD_CTX* ctx = EVP_MD_CTX_new();
    EVP_DigestInit_ex(ctx, EVP_md5(), nullptr);
    EVP_DigestUpdate(ctx, data.data(), data.size() * sizeof(double));
    unsigned char digest[EVP_MAX_MD_SIZE];
    unsigned int digest_len = 0;
    EVP_DigestFinal_ex(ctx, digest, &digest_len);
    EVP_MD_CTX_free(ctx);

    std::ostringstream oss;
    for (unsigned int i = 0; i < digest_len; ++i)
      oss << std::hex << std::setw(2) << std::setfill('0') << (int)digest[i];
    return oss.str();
  }

  bool ServiceManager::hasNewMap(std::uint64_t since_version) const
  {
    std::lock_guard<std::mutex> lk(version_mtx_);
    return map_version_ > since_version;
  }

  std::uint64_t ServiceManager::currentVersion() const
  {
    std::lock_guard<std::mutex> lk(version_mtx_);
    return map_version_;
  }

}; // namespace ctrl_manager
