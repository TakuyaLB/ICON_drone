cmake_minimum_required(VERSION 3.5)
project(plan_env)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-Ofast -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)

add_library(plan_env SHARED
  src/sdf_map.cpp
  src/obj_predictor.cpp
  src/edt_environment.cpp
  src/raycast.cpp
  src/map_ros.cpp
  src/extended_kalman.cpp
)

target_include_directories(plan_env
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(plan_env
  rclcpp
  cv_bridge
  std_msgs
  visualization_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  Eigen3
  OpenCV
  PCL
)

add_executable(obj_generator
  src/obj_generator.cpp
)

target_link_libraries(obj_generator
  plan_env
)

ament_target_dependencies(obj_generator  
  rclcpp
  cv_bridge
  std_msgs
  visualization_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
  Eigen3
  OpenCV
  PCL
)

install(TARGETS plan_env
  EXPORT export_plan_env
  DESTINATION lib
)

install(TARGETS obj_generator
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_plan_env HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp
  cv_bridge
  std_msgs
  visualization_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  pcl_conversions
)
ament_package()
