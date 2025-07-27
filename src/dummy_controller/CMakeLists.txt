cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)
add_compile_options(-std=c++17)

# add_compile_options(-std=c++14)

## Find dependencies
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  simulation
  planning
  geometry_msgs
  nav_msgs
  message_runtime
  planning
)

find_package(Eigen3 REQUIRED)
find_package(OsqpEigen REQUIRED)

## Catkin package
catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dummy_controller
#  CATKIN_DEPENDS mav_msgs roscpp std_msgs
#  DEPENDS system_lib
  CATKIN_DEPENDS simulation roscpp std_msgs planning
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs simulation planning message_runtime
)


## Include paths
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

## Executable: MPC controller node
add_executable(mpc_controller_node
  src/mpc_controller_node.cpp
  src/mpc_controller.cpp
)

target_link_libraries(mpc_controller_node
  ${catkin_LIBRARIES}
  OsqpEigen::OsqpEigen
)

## Optional: other nodes (not pushed, but compiled locally)
add_executable(dummy_controller_node src/dummy_controller_node.cpp)
target_link_libraries(dummy_controller_node ${catkin_LIBRARIES})

add_executable(pid_controller_node src/pid_controller_node.cpp)
target_link_libraries(pid_controller_node ${catkin_LIBRARIES})

## Install target
install(TARGETS mpc_controller_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
add_executable(pidController src/pidController.cpp)
target_link_libraries(pidController ${catkin_LIBRARIES})
