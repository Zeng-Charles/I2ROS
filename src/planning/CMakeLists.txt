cmake_minimum_required(VERSION 3.0.2)
project(planning)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  message_generation
)

find_package(YAML-CPP REQUIRED)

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

