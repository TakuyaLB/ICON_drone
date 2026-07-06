add_library(controller_algorithms SHARED
  src/lqr.cpp
  src/mpc.cpp
  src/mpc_casadi.cpp
  src/geo_ctrl.cpp
)

target_compile_definitions(controller_algorithms PRIVATE HAVE_CSTDDEF)

target_include_directories(controller_algorithms
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(controller_algorithms
  ipopt
  casadi::casadi
)

ament_target_dependencies(controller_algorithms
  Eigen3
  utilities
  dsm
  rclcpp
)