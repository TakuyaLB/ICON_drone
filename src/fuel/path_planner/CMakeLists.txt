cmake_minimum_required(VERSION 3.8)
project(path_planner)

set(CMAKE_BUILD_TYPE "RelWithDebInfo")
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-O2 -g -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(utilities REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ompl REQUIRED)
find_package(rclcpp REQUIRED)

add_subdirectory(implement)
add_subdirectory(interface)
add_subdirectory(example)

ament_export_targets(export_path_planner HAS_LIBRARY_TARGET)
ament_export_dependencies(
  utilities
  rclcpp
  ompl
  Eigen3
)
ament_package()
