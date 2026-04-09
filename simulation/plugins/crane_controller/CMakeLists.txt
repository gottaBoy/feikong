cmake_minimum_required(VERSION 3.10)
project(crane_controller)

find_package(gazebo REQUIRED)
find_package(roscpp QUIET)

# Try ROS 2 if ROS 1 not found
if(NOT roscpp_FOUND)
  find_package(rclcpp QUIET)
  find_package(std_msgs QUIET)
  find_package(geometry_msgs QUIET)
endif()

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

set(CMAKE_CXX_STANDARD 17)

add_library(crane_controller SHARED crane_controller.cc)
target_link_libraries(crane_controller ${GAZEBO_LIBRARIES})

if(rclcpp_FOUND)
  target_link_libraries(crane_controller rclcpp::rclcpp ${std_msgs_TARGETS} ${geometry_msgs_TARGETS})
  target_compile_definitions(crane_controller PRIVATE USE_ROS2)
endif()

install(TARGETS crane_controller DESTINATION lib)
