add_library(safe_flight_corridor_algorithms SHARED
  src/sfc_polyh.cpp
  src/sfc_box.cpp
  src/sfc_box_types.cpp
  src/sfc_box_generator.cpp
  src/sfc_box_bridge.cpp
)

target_include_directories(safe_flight_corridor_algorithms
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
PRIVATE
  ${EIGEN3_INCLUDE_DIR}
  ${OMPL_INCLUDE_DIRS}
)

target_link_libraries(safe_flight_corridor_algorithms
  ${OMPL_LIBRARIES}
)

ament_target_dependencies(safe_flight_corridor_algorithms
    rclcpp
    utilities
    ompl
)
