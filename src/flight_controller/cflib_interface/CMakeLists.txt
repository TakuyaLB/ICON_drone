cmake_minimum_required(VERSION 3.8)
project(cflib_interface)

add_compile_options(-Ofast -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(crazyflie_interfaces REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)

# --- cflib_command_node: translates ICON control output → crazyswarm2 setpoint commands ---
add_executable(cflib_command_node
  src/cflib_command_node.cpp
)

ament_target_dependencies(cflib_command_node
  rclcpp
  nav_msgs
  geometry_msgs
  crazyflie_interfaces
  quadrotor_msgs
  std_srvs
)

target_include_directories(cflib_command_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIRS}
)

# --- cflib_odom_node: relays /{cf_name}/odom → /odom for controller_manager ---
add_executable(cflib_odom_node
  src/cflib_odom_node.cpp
)

ament_target_dependencies(cflib_odom_node
  rclcpp
  nav_msgs
)

target_include_directories(cflib_odom_node PUBLIC
  ${EIGEN3_INCLUDE_DIRS}
)

install(TARGETS 
  cflib_command_node 
  cflib_odom_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
