cmake_minimum_required(VERSION 3.0.2)
project(planning)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  message_generation
  visualization_msgs
)

find_package(YAML-CPP REQUIRED)
find_package(Eigen3 REQUIRED)

add_message_files(
  FILES
  trajectory.msg
  trajectoryPoint.msg
)

generate_messages(
  DEPENDENCIES
  std_msgs
)

catkin_package(CATKIN_DEPENDS message_runtime std_msgs)

include_directories(
  include              
  ${catkin_INCLUDE_DIRS}
  ${YAML_CPP_INCLUDE_DIR}  
)

install(DIRECTORY config/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)

## ===========================
## path_loader
add_executable(path_loader src/path_loader.cpp)

target_link_libraries(path_loader
  ${catkin_LIBRARIES}
  yaml-cpp             
)

## ===========================
## path_planner
add_executable(path_planner src/path_planner.cpp)

target_link_libraries(path_planner
  ${catkin_LIBRARIES}

)

## ===========================
## local_planner
add_executable(local_planner src/local_planner.cpp src/hybrid_astar.cpp)
target_link_libraries(local_planner
  ${catkin_LIBRARIES}
)

## ===========================
## local_planner_frenet
add_executable(local_planner_frenet src/local_planner_frenet.cpp)
target_link_libraries(local_planner_frenet
  ${catkin_LIBRARIES}
)

## ===========================
## local_planner_new
add_executable(local_planner_new src/local_planner_new.cpp)
target_link_libraries(local_planner_new
  ${catkin_LIBRARIES}
)
