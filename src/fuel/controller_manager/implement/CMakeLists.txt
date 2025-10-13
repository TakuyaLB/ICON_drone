add_library(controller_manager_implement SHARED
  src/controller_manager.cpp
)

target_include_directories(controller_manager_implement
PUBLIC
  include
PRIVATE
  ../interface/include
)

ament_target_dependencies(controller_manager_implement
  rclcpp
  std_msgs
  geometry_msgs
  quadrotor_msgs
  path_planner
  utilities
  controller
  governor
  Eigen3  
  visualization_msgs
)

install(TARGETS controller_manager_implement
  DESTINATION lib
)
