cmake_minimum_required(VERSION 3.16)
project(rasptank_sim LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(rasptank_hardware REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(track_motors src/track_motors_node.cpp)
target_include_directories(track_motors PRIVATE include)
target_link_libraries(track_motors rasptank_hardware::rasptank_hardware)
ament_target_dependencies(track_motors hardware_interface rclcpp sensor_msgs std_msgs)

add_executable(scan_to_range src/scan_to_range_node.cpp)
ament_target_dependencies(scan_to_range rclcpp sensor_msgs)

install(TARGETS track_motors scan_to_range DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS test/check_sim.py test/check_obstacle.py test/check_objects.py test/check_face.py
  test/check_approach.py
  test/check_pick_up.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch worlds DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_track_motor test/test_track_motor.cpp)
  target_include_directories(test_track_motor PRIVATE include)
  target_link_libraries(test_track_motor rasptank_hardware::rasptank_hardware)
endif()

ament_package()
