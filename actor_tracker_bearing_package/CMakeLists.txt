cmake_minimum_required(VERSION 3.10)
project(ActorTrackerBearingPlugin VERSION 1.0)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Find packages globally without sub-components
find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(ActorTrackerBearingPlugin SHARED ActorTrackerBearingPlugin.cpp)

# Link directly to the overarching Gazebo Sim library target
target_link_libraries(ActorTrackerBearingPlugin
    PUBLIC
        gz-sim8::gz-sim8
        gz-transport13::gz-transport13
)

target_include_directories(ActorTrackerBearingPlugin PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})