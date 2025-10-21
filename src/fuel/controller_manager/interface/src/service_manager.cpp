#include "controller_manager/service_manager.h"
#include <chrono>
#include <iomanip>
#include <iostream>
#include <memory>
#include <mutex>
#include <openssl/evp.h>
#include <sstream>

using namespace std::chrono_literals;

namespace ctrl_manager
{
  ServiceManager::ServiceManager(std::shared_ptr<rclcpp::Node> node)
  : node_(node)
  {
    // map_data_client_ = node->create_client<quadrotor_msgs::srv::GetMapData>("map_data_service");
    // map_param_client_ = node->create_client<quadrotor_msgs::srv::GetMapParam>("map_param_service");

    map_data_client_ = node->create_client<quadrotor_msgs::srv::GetMapData>(
      "/get_map_Data");
    map_param_client_ = node->create_client<quadrotor_msgs::srv::GetMapParam>(
      "/get_map_param");
  }

  bool ServiceManager::updateMapParam(std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    VoxelMapParam map_param;
    auto request = std::make_shared<quadrotor_msgs::srv::GetMapParam::Request>();

    while (!map_param_client_->wait_for_service(1s))
    {
      if (!rclcpp::ok())
      {
        RCLCPP_ERROR(node_->get_logger(), "Interrupted while waiting for the service. Exiting.");
        return false;
      }
      RCLCPP_INFO(node_->get_logger(), "map param service not available, waiting again...");
    }

    auto result = map_param_client_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, result) == rclcpp::FutureReturnCode::SUCCESS)
    {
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

      // store the map_param in the voxel_map_ptr
      voxel_map_ptr->map_params_ = map_param;

      RCLCPP_INFO(node_->get_logger(), "Map param updated successfully with map_size: [%.2f, %.2f, %.2f]",
                  map_param.map_size_.x(), map_param.map_size_.y(), map_param.map_size_.z());
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Map param service call failed");
      return false;
    }
    return true;
  }

  // Synchronous version of updateMapData with timeout and caching
  bool ServiceManager::syncUpdateMapData(std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    std::chrono::milliseconds timeout(100);
    auto req = std::make_shared<quadrotor_msgs::srv::GetMapData::Request>();

    std::vector<double> occupancy_buffer;
    std::vector<int8_t> occupancy_buffer_inflate;
    std::vector<double> distance_buffer;
    std::vector<double> distance_buffer_neg;

    // If service is not available, try using cached data
    if (!map_data_client_->wait_for_service(std::chrono::milliseconds(100)))
    {
      std::lock_guard<std::mutex> lk(cache_mtx_);
      if (!cache_valid_)
      {
        RCLCPP_ERROR(node_->get_logger(), "get_map_Data unavailable and no cache yet");
        return false;
      }
      occupancy_buffer = cache_raw_;
      occupancy_buffer_inflate = cache_inflate_;
      distance_buffer = cache_distance_;
      distance_buffer_neg = cache_distance_neg_;
      voxel_map_ptr->setMapData(occupancy_buffer, occupancy_buffer_inflate, distance_buffer, distance_buffer_neg);

      RCLCPP_WARN(node_->get_logger(), "Using cached map (service unavailable)");
      return true;
    }

    // // TODO: !!! Discard new request if previous one is still in flight
    // bool expected = false;
    // if (!request_in_flight_.compare_exchange_strong(expected, true))
    // {
    //   RCLCPP_WARN(node_->get_logger(), "Previous map data request still in flight, discarding new request.");
    //   return false;
    // }

    // Send request
    auto fut = map_data_client_->async_send_request(req);
    auto deadline = std::chrono::steady_clock::now() + timeout;
    bool ready = false;

    // Wait until ready or timeout
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline)
    {
      if (fut.wait_for(std::chrono::milliseconds(100)) == std::future_status::ready)
      {
        ready = true;
        break;
      }
      RCLCPP_WARN(node_->get_logger(), "wait_for timed out, no response yet");
    }

    // Timeout: use cached map
    if (!ready)
    {
      std::lock_guard<std::mutex> lk(cache_mtx_);
      if (!cache_valid_)
      {
        RCLCPP_WARN(node_->get_logger(), "MapData timeout and no cache yet");
        return false;
      }
      occupancy_buffer = cache_raw_;
      occupancy_buffer_inflate = cache_inflate_;
      distance_buffer = cache_distance_;
      distance_buffer_neg = cache_distance_neg_;
      voxel_map_ptr->setMapData(occupancy_buffer, occupancy_buffer_inflate, distance_buffer, distance_buffer_neg);
      RCLCPP_WARN(node_->get_logger(), "MapData timed out, used cached map");
      return true;
    }

    // fresh response
    // TODO move from resp instead of copying?
    // NOTE this may be unnecessary due to compiler optimizations
    auto resp = fut.get();
    std::lock_guard<std::mutex> lk(cache_mtx_);
    occupancy_buffer = resp->occupancy_buffer;
    occupancy_buffer_inflate = resp->occupancy_buffer_inflate;
    distance_buffer = resp->distance_buffer;
    // distance_buffer = voxel_map_ptr->rowMajorToColumnMajor(resp->distance_buffer, voxel_map_ptr); //!!! Serena MPC use column major, but Astar may use row major.
    distance_buffer_neg = resp->distance_buffer_neg;

    // checksum verification
    std::string local_checksum = computeMD5(distance_buffer);
    std::string distance_buffer_checksum_received = resp->checksum;
    if (local_checksum != distance_buffer_checksum_received)
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "distance_buffer Checksum mismatch! expected=%s, received=%s",
                   distance_buffer_checksum_received.c_str(), local_checksum.c_str());
    }

    cache_raw_ = occupancy_buffer;
    cache_inflate_ = occupancy_buffer_inflate;
    cache_distance_ = distance_buffer;
    cache_distance_neg_ = distance_buffer_neg;
    cache_valid_ = true;
    ++map_version_;

    // !!! Serena temporary workaround for map data issue
    // std::vector<double> occupancy_buffer_temp(occupancy_buffer.size(), 0);
    // std::vector<int8_t> occupancy_buffer_inflate_temp(occupancy_buffer_inflate.size(), 0);
    // std::vector<double> distance_buffer_temp(distance_buffer.size(), 0.15);
    // std::vector<double> distance_buffer_neg_temp(distance_buffer_neg.size(), 0);
    // voxel_map_ptr->setMapData(occupancy_buffer_temp,
    //                           occupancy_buffer_inflate_temp,
    //                           distance_buffer_temp,
    //                           distance_buffer_neg_temp);

    voxel_map_ptr->setMapData(occupancy_buffer,
                              occupancy_buffer_inflate,
                              distance_buffer,
                              distance_buffer_neg);
    // RCLCPP_INFO_THROTTLE(node_->get_logger(), *node_->get_clock(), 3000,
    //                      "MapData updated: raw=%zu inflate=%zu",
    //                      cache_raw_.size(), cache_inflate_.size());
    return true;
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

  // TODO: Not working yet, Asynchronous version of updateMapData with timeout and caching
  void ServiceManager::asyncUpdateMapData(std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    if (!map_data_client_->service_is_ready())
    {
      RCLCPP_WARN(node_->get_logger(), "get_map_Data not ready; skipping request");
      return;
    }

    // A request is already in flight; do not queue another.
    bool expected = false;
    if (!request_in_flight_.compare_exchange_strong(expected, true))
    {
      return;
    }

    auto request = std::make_shared<quadrotor_msgs::srv::GetMapData::Request>();

    map_data_client_->async_send_request(
      request,
      [this, voxel_map_ptr](
        rclcpp::Client<quadrotor_msgs::srv::GetMapData>::SharedFuture future)
      {
        this->onMapDataResponse(std::move(future), voxel_map_ptr);
      });
  }

  //  TODO Not working yet, use MultiThreadedExecutor (≥2 threads) so the service callback can run in parallel with other node callbacks (timers, subs)
  void ServiceManager::onMapDataResponse(
    rclcpp::Client<quadrotor_msgs::srv::GetMapData>::SharedFuture future,
    std::shared_ptr<VoxelMap> voxel_map_ptr)
  {
    request_in_flight_.store(false);

    try
    {
      quadrotor_msgs::srv::GetMapData::Response::SharedPtr resp_ptr = future.get();

      std::size_t occ_sz = resp_ptr->occupancy_buffer.size();
      std::size_t inf_sz = resp_ptr->occupancy_buffer_inflate.size();
      std::size_t dis_sz = resp_ptr->distance_buffer.size();
      std::size_t disneg_sz = resp_ptr->distance_buffer_neg.size();

      {
        std::lock_guard<std::mutex> g(voxel_map_ptr->mtx_);
        voxel_map_ptr->occupancy_buffer_ = std::move(resp_ptr->occupancy_buffer);
        voxel_map_ptr->occupancy_buffer_inflate_ = std::move(resp_ptr->occupancy_buffer_inflate);
        voxel_map_ptr->distance_buffer_ = std::move(resp_ptr->distance_buffer);
        voxel_map_ptr->distance_buffer_neg_ = std::move(resp_ptr->distance_buffer_neg);
      }

      {
        std::lock_guard<std::mutex> lk(version_mtx_);
        ++map_version_;
      }

      RCLCPP_INFO(node_->get_logger(),
                  "Async MapData applied (version=%llu, occupancy=%zu, occupancy_inflate=%zu, dis=%zu, dis_negative=%zu)",
                  static_cast<unsigned long long>(map_version_),
                  occ_sz,
                  inf_sz,
                  dis_sz,
                  disneg_sz);
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(node_->get_logger(), "Async MapData failed: %s", e.what());
    }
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
