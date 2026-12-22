cmake_minimum_required(VERSION 3.8)
project(px4_interface)

add_compile_options(-Ofast -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(px4_ros_com REQUIRED)
find_package(utilities REQUIRED)
find_package(Eigen3 REQUIRED)

# --- px4_command_node: translates ICON control output → PX4 MAVLink commands ---
add_executable(px4_command_node 
  src/px4_command_node.cpp
)
# Keep std::isfinite checks effective despite the package-wide -Ofast flag.
target_compile_options(px4_command_node PRIVATE -fno-finite-math-only)

ament_target_dependencies(px4_command_node
  rclcpp 
  std_msgs 
  px4_msgs 
  quadrotor_msgs 
  px4_ros_com 
  utilities
)

target_include_directories(px4_command_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

# --- px4_odom_node: converts PX4 VehicleOdometry (NED) → ROS Odometry (ENU) ---
add_executable(px4_odom_node 
  src/px4_odom_node.cpp
)
target_include_directories(px4_odom_node PRIVATE include)

ament_target_dependencies(px4_odom_node
  rclcpp 
  px4_msgs 
  nav_msgs 
  geometry_msgs 
  px4_ros_com 
  Eigen3
)

install(TARGETS px4_command_node px4_odom_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
