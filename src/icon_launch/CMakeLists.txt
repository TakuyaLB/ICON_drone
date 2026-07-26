cmake_minimum_required(VERSION 3.8)
project(icon_launch)

find_package(ament_cmake REQUIRED)

install(DIRECTORY
  launch
  config
  models
  DESTINATION share/${PROJECT_NAME}
)

# Python adapter nodes — installed to lib/ so `ros2 run` / launch can exec them.
install(PROGRAMS
  scripts/multiranger_scan_to_cloud.py
  scripts/triggered_bag_recorder.py
  scripts/plot_pathfg_debug.py
  scripts/move_person.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
