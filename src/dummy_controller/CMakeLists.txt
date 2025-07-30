cmake_minimum_required(VERSION 3.0.2)
project(dummy_controller)
add_compile_options(-std=c++17)

# Core ROS dependencies (always required)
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

# Eigen3 is required for basic math operations
find_package(Eigen3 REQUIRED)

# ============================================================================
# INTELLIGENT MPC DEPENDENCY DETECTION
# ============================================================================
# Try to find MPC-related dependencies quietly
find_package(osqp QUIET)
find_package(OsqpEigen QUIET)

# Determine MPC support based on available dependencies
if(osqp_FOUND AND OsqpEigen_FOUND)
    # Full MPC support available
    add_definitions(-DUSE_MPC_CONTROLLER)
    set(MPC_LIBRARIES osqp::osqp OsqpEigen::OsqpEigen)
    set(MPC_MODE "FULL_FEATURED")
    message(STATUS "===============================================")
    message(STATUS "[MPC] FULL-FEATURED MODE ENABLED")
    message(STATUS "[MPC] OSQP found: ${osqp_VERSION}")  
    message(STATUS "[MPC] OsqpEigen found: YES")
    message(STATUS "[MPC] Both PID and MPC algorithms available")
    message(STATUS "===============================================")
elseif(OsqpEigen_FOUND AND NOT osqp_FOUND)
    # Partial dependencies - use PID only
    set(MPC_LIBRARIES "")
    set(MPC_MODE "PID_ONLY")
    message(STATUS "===============================================")
    message(STATUS "[MPC] LIGHTWEIGHT MODE (Recommended)")
    message(STATUS "[MPC] OsqpEigen found: YES")
    message(STATUS "[MPC] OSQP not found - using optimized PID")
    message(STATUS "[MPC] PID algorithm optimized for performance")
    message(STATUS "===============================================")
else()
    # No MPC dependencies - pure PID mode
    set(MPC_LIBRARIES "")
    set(MPC_MODE "PID_ONLY")
    message(STATUS "===============================================")
    message(STATUS "[MPC] LIGHTWEIGHT MODE (Recommended)")
    message(STATUS "[MPC] MPC dependencies not found")
    if(NOT osqp_FOUND)
        message(STATUS "[MPC] Missing: osqp library")
    endif()
    if(NOT OsqpEigen_FOUND)
        message(STATUS "[MPC] Missing: OsqpEigen library")
    endif()
    message(STATUS "[MPC] Using optimized PID algorithm")
    message(STATUS "===============================================")
endif()

# ============================================================================
# CATKIN CONFIGURATION
# ============================================================================
catkin_package(
    INCLUDE_DIRS include
    CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs tf simulation planning message_runtime
)

# ============================================================================
# INCLUDE DIRECTORIES
# ============================================================================
include_directories(
    include
    ${catkin_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR}
)

# ============================================================================
# EXECUTABLE CONFIGURATION
# ============================================================================
add_executable(mpc_controller_node
    src/mpc_controller_node.cpp
    src/mpc_controller.cpp
)

# Link libraries based on available dependencies
target_link_libraries(mpc_controller_node
    ${catkin_LIBRARIES}
    ${MPC_LIBRARIES}
)

# ============================================================================
# INSTALLATION (Optional - uncommented if needed)
# ============================================================================
# add_executable(pidController src/pidController.cpp)
# target_link_libraries(pidController ${catkin_LIBRARIES})

# install(TARGETS mpc_controller_node pidController
#     RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
# )

install(TARGETS mpc_controller_node
    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# ============================================================================
# BUILD SUMMARY
# ============================================================================
message(STATUS "")
message(STATUS "   BUILD CONFIGURATION SUMMARY")
message(STATUS "   Project: ${PROJECT_NAME}")
message(STATUS "   Mode: ${MPC_MODE}")
message(STATUS "   C++ Standard: C++17")
message(STATUS "   Eigen3: ${EIGEN3_VERSION}")
if(MPC_LIBRARIES)
    message(STATUS "   MPC Libraries: ${MPC_LIBRARIES}")
endif()
message(STATUS "")