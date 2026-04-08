cmake_minimum_required(VERSION 3.8)
project(controller)

set(CMAKE_BUILD_TYPE "RelWithDebInfo")
set(CMAKE_CXX_STANDARD 14)
add_compile_options(-O2 -g -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(utilities REQUIRED)
find_package(dsm REQUIRED)
find_package(casadi REQUIRED)
find_package(rclcpp REQUIRED)

add_subdirectory(implement)
add_subdirectory(interface)
add_subdirectory(example)

ament_export_targets(export_controller HAS_LIBRARY_TARGET)
ament_export_dependencies(
  casadi
  dsm
  Eigen3
  utilities
  rclcpp
)
ament_package()