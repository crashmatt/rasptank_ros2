cmake_minimum_required(VERSION 3.16)
project(rasptank_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/calibrate_tracks.py scripts/status_display.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_status_display test/test_status_display.py)
endif()

ament_package()
