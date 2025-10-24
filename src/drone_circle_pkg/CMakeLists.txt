cmake_minimum_required(VERSION 3.5)
project(drone_circle_pkg)

add_compile_options(-Ofast -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(px4_ros_com REQUIRED)
find_package(utilities REQUIRED)

add_executable(drone_circle_node src/drone_circle_node.cpp)

ament_target_dependencies(drone_circle_node
  rclcpp
  std_msgs
  px4_msgs
  quadrotor_msgs
  px4_ros_com
  utilities
)

target_include_directories(drone_circle_node
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

install(TARGETS drone_circle_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()