cmake_minimum_required(VERSION 3.10)
project(icon_gz_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)

# Find packages globally without sub-components
find_package(gz-sim8 REQUIRED)
find_package(gz-transport13 REQUIRED)

add_library(ActorTrackerBearingPlugin SHARED src/ActorTrackerBearingPlugin.cpp)

# Link directly to the overarching Gazebo Sim library target
target_link_libraries(ActorTrackerBearingPlugin
    PUBLIC
        gz-sim8::gz-sim8
        gz-transport13::gz-transport13
)

# gz sim dlopen's this off GZ_SIM_SYSTEM_PLUGIN_PATH, so the .so has to land in lib/.
install(TARGETS ActorTrackerBearingPlugin
    LIBRARY DESTINATION lib
)

ament_package()
