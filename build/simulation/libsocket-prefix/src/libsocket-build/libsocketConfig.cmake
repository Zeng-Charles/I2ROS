set(libsocket_INCLUDE_DIRS "/home/cheng/Desktop/ros/ros_project/project/build/simulation/libsocket-prefix/src/libsocket/headers")

set(libsocket_BINARY_DIR "/home/cheng/Desktop/ros/ros_project/project/build/simulation/libsocket-prefix/src/libsocket-build")

include(${libsocket_BINARY_DIR}/libsocketTargets.cmake)

set(libsocket_LIBRARIES socket++)
