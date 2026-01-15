add_executable(controller_manager
  controller_manager_main.cpp  
  src/topic_manager.cpp
  src/service_manager.cpp
  src/map_visual.cpp
)

target_include_directories(controller_manager
PUBLIC
  include
)

target_link_libraries(controller_manager
  controller_manager_implement
  OpenSSL::Crypto
)

ament_target_dependencies(controller_manager
  rclcpp
  std_msgs
  geometry_msgs
  quadrotor_msgs
  path_planner
  safe_flight_corridor
  controller
  governor
  utilities
  cv_bridge
  message_filters
  pcl_conversions
  OpenCV
  Eigen3
  PCL
)

install(TARGETS controller_manager
  DESTINATION lib/${PROJECT_NAME})