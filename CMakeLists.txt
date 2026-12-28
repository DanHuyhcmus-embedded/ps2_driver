cmake_minimum_required(VERSION 3.0.2)
project(ps2_driver)

# Default to C++14 (supported by GCC 7 on Ubuntu 18.04 / ROS1 Melodic)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(catkin REQUIRED COMPONENTS
  roscpp
  sensor_msgs
  std_msgs
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ps2_driver_core
  CATKIN_DEPENDS roscpp sensor_msgs std_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

# Core hardware/protocol/calibration/state library (ROS-independent)
add_library(ps2_driver_core
  src/ps2_hardware.cpp
  src/ps2_parser.cpp
  src/ps2_calibration.cpp
  src/ps2_controller.cpp
)

target_link_libraries(ps2_driver_core
  ${catkin_LIBRARIES}
)

# ROS1 node executable
add_executable(ps2_node
  src/ps2_ros_node.cpp
  src/ps2_node_main.cpp
)

add_dependencies(ps2_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(ps2_node
  ps2_driver_core
  ${catkin_LIBRARIES}
)

# Install rules
install(TARGETS ps2_driver_core ps2_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# Unit tests
if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(${PROJECT_NAME}_test
    test/test_ps2_driver.cpp
  )
  if(TARGET ${PROJECT_NAME}_test)
    target_link_libraries(${PROJECT_NAME}_test
      ps2_driver_core
    )
  endif()
endif()
