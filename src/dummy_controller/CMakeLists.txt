cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)

add_compile_options(-std=c++17)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf
  message_runtime
  simulation
  planning
)

find_package(Eigen3 REQUIRED)
find_package(OsqpEigen REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs tf simulation planning message_runtime
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIR}
)

add_executable(mpc_controller_node
  src/mpc_controller_node.cpp
  src/mpc_controller.cpp
)
target_link_libraries(mpc_controller_node
  ${catkin_LIBRARIES}
  OsqpEigen::OsqpEigen
)

# add_executable(pidController src/pidController.cpp)
# target_link_libraries(pidController ${catkin_LIBRARIES})

# install(TARGETS mpc_controller_node pidController
#  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )
