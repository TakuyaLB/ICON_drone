cmake_minimum_required(VERSION 3.8)
project(px4_ctrl_ros2)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

# ROS 2 Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(quadrotor_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(max_thrust_estimator REQUIRED)

# External Dependencies
find_package(Eigen3 REQUIRED)

# --- 1. Build Shared Library ---
add_library(px4ctrl_lib SHARED
  src/PX4CtrlFSM.cpp
  src/PX4CtrlParam.cpp
  src/controller.cpp
  src/input.cpp
)

# Expose include/ directory so <px4_ctrl_ros2/PX4CtrlFSM.h> resolves during build & after install
target_include_directories(px4ctrl_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(px4ctrl_lib
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  quadrotor_msgs
  px4_msgs
  max_thrust_estimator
)

target_link_libraries(px4ctrl_lib
  Eigen3::Eigen
)

# --- 2. Build Standalone Node (Optional / Calibration) ---
add_executable(px4ctrl_node
  src/px4ctrl_node.cpp
)

target_link_libraries(px4ctrl_node
  px4ctrl_lib
)

# --- 3. Exports for Downstream Packages (e.g. px4_interface) ---
ament_export_targets(export_px4ctrl_lib HAS_LIBRARY_TARGET)
ament_export_dependencies(
  max_thrust_estimator
  rclcpp
  geometry_msgs
  sensor_msgs
  nav_msgs
  quadrotor_msgs
  px4_msgs
)

# --- 4. Installation Rules ---
# Install the shared library target
install(TARGETS px4ctrl_lib
  EXPORT export_px4ctrl_lib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

# Install the standalone executable node
install(TARGETS px4ctrl_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install header files directly from include/
install(
  DIRECTORY include/
  DESTINATION include
)

# Install launch & config folders
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

# Install calibration scripts
install(PROGRAMS
  thrust_calibrate_scrips/thrust_calibrate.py
  DESTINATION lib/${PROJECT_NAME}
  OPTIONAL
)

ament_package()