cmake_minimum_required(VERSION 3.16)
project(rasptank_control LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(heading_hold src/heading_hold_node.cpp)
target_include_directories(heading_hold PRIVATE include)
ament_target_dependencies(heading_hold geometry_msgs rclcpp sensor_msgs)
install(TARGETS heading_hold DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_heading_controller test/test_heading_controller.cpp)
  target_include_directories(test_heading_controller PRIVATE include)
endif()

ament_package()
