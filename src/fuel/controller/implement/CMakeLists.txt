add_library(controller_algorithms SHARED 
  src/lqr.cpp
  src/mpc.cpp
  src/mpc_casadi.cpp
  src/geo_ctrl.cpp
)

target_include_directories(controller_algorithms
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(controller_algorithms
  ipopt # this tells the linker to search for libipopt.so
  casadi::casadi # libraries linked with ament_target_dependencies
)                # don't seem to be transitive for unknown reasons

ament_target_dependencies(controller_algorithms
  Eigen3
  utilities
  dsm
  rclcpp
)