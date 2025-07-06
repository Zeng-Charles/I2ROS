cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)
add_compile_options(-std=c++11)

## add message_generation
find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  simulation
  message_generation
)

find_package(OsqpEigen REQUIRED) # used OsqpEigen

## for future .msg，
# add_message_files(
#   FILES
#   MyControl.msg
# )

# add messages
#generate_messages(
#  DEPENDENCIES
#  std_msgs
#)

catkin_package(
#  INCLUDE_DIRS include
#  LIBRARIES dummy_controller
#  CATKIN_DEPENDS mav_msgs roscpp std_msgs
#  DEPENDS system_lib
  CATKIN_DEPENDS simulation roscpp std_msgs message_runtime
)


include_directories(
  include # include mpc_controller.h
  ${catkin_INCLUDE_DIRS}
  ${OsqpEigen_INCLUDE_DIRS} # used OsqpEigen
)


add_executable(dummy_controller_node src/dummy_controller_node.cpp)
target_link_libraries(dummy_controller_node ${catkin_LIBRARIES})

add_executable(pid_controller_node src/pid_controller_node.cpp)
target_link_libraries(pid_controller_node ${catkin_LIBRARIES})


## mpc controller node
# add_executable(mpc_controller_node src/mpc_controller_node.cpp)
add_executable(mpc_controller_node
  src/mpc_controller_node.cpp
  src/mpc_controller.cpp     
)
target_link_libraries(mpc_controller_node
  ${catkin_LIBRARIES}
  OsqpEigen::OsqpEigen     # OsqpEigen
)

