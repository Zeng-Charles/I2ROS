cmake_minimum_required(VERSION 3.0.2)
project(waypoints_recorder)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  geometry_msgs
)

find_package(YAML-CPP REQUIRED)

catkin_package()

include_directories(
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIRS}
)

add_executable(waypoints_recorder src/waypoints_recorder.cpp)

target_link_libraries(waypoints_recorder
  ${catkin_LIBRARIES}
  yaml-cpp
)
