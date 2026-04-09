cmake_minimum_required(VERSION 3.10)
project(coil_attach)

find_package(gazebo REQUIRED)

# Try ROS 2
find_package(rclcpp QUIET)
find_package(std_msgs QUIET)

include_directories(${GAZEBO_INCLUDE_DIRS})
link_directories(${GAZEBO_LIBRARY_DIRS})

set(CMAKE_CXX_STANDARD 17)

add_library(coil_attach SHARED coil_attach.cc)
target_link_libraries(coil_attach ${GAZEBO_LIBRARIES})

if(rclcpp_FOUND)
  target_link_libraries(coil_attach rclcpp::rclcpp ${std_msgs_TARGETS})
  target_compile_definitions(coil_attach PRIVATE USE_ROS2)
endif()

install(TARGETS coil_attach DESTINATION lib)
