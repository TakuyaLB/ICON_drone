cmake_minimum_required(VERSION 3.8)
project(max_thrust_estimator)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# -O3, the same as px4ctrl_lib, which compiled this code before, so its floating-point results stay
# identical. Not -Ofast (px4_interface's flag): fast-math may drop the NaN checks this code relies on.
add_compile_options(-Wall -Wextra -Wpedantic -O3)

find_package(ament_cmake REQUIRED)

# --- Library: used by px4_ctrl_ros2 (LinearControl) and px4_interface (px4_command_node) ---
add_library(${PROJECT_NAME} SHARED
  src/max_thrust_estimator.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
