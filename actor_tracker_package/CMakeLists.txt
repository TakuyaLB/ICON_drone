cmake_minimum_required(VERSION 3.10)
project(actor_tracker_plugin VERSION 1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find packages globally without sub-components
find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(ActorTrackerPlugin SHARED ActorTrackerPlugin.cpp)

# Link directly to the overarching Gazebo Sim library target
target_link_libraries(ActorTrackerPlugin
    PUBLIC
        gz-sim8::gz-sim8
        gz-transport13::gz-transport13
)

target_include_directories(ActorTrackerPlugin PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})