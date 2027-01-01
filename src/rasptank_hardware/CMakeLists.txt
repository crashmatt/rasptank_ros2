cmake_minimum_required(VERSION 3.16)
project(rasptank_hardware LANGUAGES CXX)

if(CMAKE_CXX_COMPILER_ID MATCHES "(GNU|Clang)")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(sensor_msgs REQUIRED)

# lgpio is optional so the package builds anywhere; without it only mock mode works.
find_path(LGPIO_INCLUDE_DIR lgpio.h)
find_library(LGPIO_LIBRARY lgpio)

add_library(${PROJECT_NAME} SHARED
  src/gpio_chip.cpp
  src/mpu6050.cpp
  src/mpu6050_sensor.cpp
  src/pca9685.cpp
  src/track_drive_system.cpp
  src/pca9685_servo_system.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
)
ament_target_dependencies(${PROJECT_NAME} PUBLIC
  hardware_interface pluginlib rclcpp rclcpp_lifecycle)

add_executable(ultrasonic_node src/ultrasonic_node.cpp)
target_include_directories(ultrasonic_node PRIVATE include)
ament_target_dependencies(ultrasonic_node rclcpp sensor_msgs)

if(LGPIO_INCLUDE_DIR AND LGPIO_LIBRARY)
  message(STATUS "rasptank_hardware: lgpio found, real GPIO enabled")
  target_compile_definitions(${PROJECT_NAME} PRIVATE RASPTANK_HAVE_LGPIO)
  target_include_directories(${PROJECT_NAME} PRIVATE ${LGPIO_INCLUDE_DIR})
  target_link_libraries(${PROJECT_NAME} PRIVATE ${LGPIO_LIBRARY})
  target_compile_definitions(ultrasonic_node PRIVATE RASPTANK_HAVE_LGPIO)
  target_include_directories(ultrasonic_node PRIVATE ${LGPIO_INCLUDE_DIR})
  target_link_libraries(ultrasonic_node ${LGPIO_LIBRARY})
else()
  message(WARNING "rasptank_hardware: lgpio NOT found, track motors work in mock mode only "
    "(sudo apt install liblgpio-dev)")
endif()

pluginlib_export_plugin_description_file(hardware_interface rasptank_hardware.xml)

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS ${PROJECT_NAME}
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS ultrasonic_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mapping test/test_mapping.cpp)
  target_include_directories(test_mapping PRIVATE include)
  ament_add_gtest(test_mpu6050 test/test_mpu6050.cpp)
  target_include_directories(test_mpu6050 PRIVATE include)
  ament_add_gtest(test_servo_start test/test_servo_start.cpp)
  target_include_directories(test_servo_start PRIVATE include)
  ament_add_gtest(test_servo_memory test/test_servo_memory.cpp)
  target_include_directories(test_servo_memory PRIVATE include)
  ament_add_gtest(test_ultrasonic test/test_ultrasonic.cpp)
  target_include_directories(test_ultrasonic PRIVATE include)
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(hardware_interface pluginlib rclcpp rclcpp_lifecycle)
ament_package()
