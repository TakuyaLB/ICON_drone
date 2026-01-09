add_library(safe_flight_corridor SHARED src/safe_flight_corridor_api.cpp)

target_link_libraries(safe_flight_corridor
  safe_flight_corridor_algorithms # internal target
)

ament_target_dependencies(safe_flight_corridor
  utilities
  rclcpp
)

target_include_directories(safe_flight_corridor
PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/../implement/include
  ${EIGEN3_INCLUDE_DIR}
)

install(
  DIRECTORY include/
  DESTINATION include
)

install(TARGETS
  safe_flight_corridor
  safe_flight_corridor_algorithms
  EXPORT export_safe_flight_corridor
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
