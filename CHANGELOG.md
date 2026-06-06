# Changelog

# Running VINS

VINS-Fusion was initially integrated as the odometry source for FUEL. For debugging simplicity, odometry was switched to come directly from PX4 instead. VINS is not used and can be ignored for now. The VINS node can still be launched manually if needed:

```sh
ros2 run vins vins_node <ROS-workspace>/src/VINS-Fusion-ROS2/config/gazebo_x500/realsense_stereo_imu_config.yaml
```

# Update July 20th 2025
- The PX4 odometry converter now publishes to a ROS 2 topic in ROS coordinates.
- A clock topic is outputted from Gazebo.
    > **Note:** make sure that all ROS time follows this timestamp.
- The FUEL pipeline is mostly debugged. To trigger the FUEL algorithm, use the same method as the original repo by clicking a navigation goal on RViz.


# Update March 29th 2026

- Added 3D lidar to the drone, please see `env/model_with_lidar.sdf`, put this in the px4 model folder to use, the lidar topic is named `/lidar_points/points`. Make sure only only one of `cloud_topic` and `depth_topic` gets valid topic input when launch or it will cause problem. For example, if using lidar point cloud, make sure `depth_topic` in launch file is some null depth topic like `/depth_camera11`.

- Added a local map inside `/src/fuel/plan_env/src/sdf_map.cpp` and `sdf_map.h`.
```sh
#Variables added:
md_->occupancy_buffer_local_ = std::vector<double>(buffer_size, 0.0); 
md_->occupancy_buffer_local_inflate_ = std::vector<char>(buffer_size, 0); 
md_->distance_buffer_local_ = std::vector<double>(buffer_size, mp_->default_dist_); 
md_->distance_buffer_local_neg_ = std::vector<double>(buffer_size, mp_->default_dist_); 

#Functions added:
int getLocalOccupancy(const Eigen::Vector3d& pos);
int getLocalOccupancy(const Eigen::Vector3i& id);
int getLocalInflateOccupancy(const Eigen::Vector3d& pos);
int getLocalInflateOccupancy(const Eigen::Vector3i& id);
double getLocalDistance(const Eigen::Vector3d& pos);
double getLocalDistance(const Eigen::Vector3i& id);
```
- The static map is now dynamic awared. 
