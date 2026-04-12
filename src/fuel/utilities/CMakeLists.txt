cmake_minimum_required(VERSION 3.8)
project(utilities)

set(CMAKE_BUILD_TYPE "RelWithDebInfo")
set(CMAKE_CXX_STANDARD 17)
add_compile_options(-O2 -g -Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(rclcpp REQUIRED)

message(WARNING ${Eigen3_DIR})

add_library(${PROJECT_NAME} SHARED
  src/yaml_loader.cpp
  src/voxel_map.cpp
)

target_link_libraries(${PROJECT_NAME}
  yaml-cpp
  rclcpp::rclcpp
  Eigen3::Eigen
)

target_include_directories(${PROJECT_NAME}
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  DESTINATION lib
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
