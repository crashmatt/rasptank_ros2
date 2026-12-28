cmake_minimum_required(VERSION 3.16)
project(rasptank_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/calibrate_tracks.py scripts/measure_straight.py
  scripts/status_display.py scripts/status_leds.py scripts/find_objects.py scripts/face_object.py
  scripts/approach_object.py
  scripts/pick_up.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_status_display test/test_status_display.py)
  ament_add_pytest_test(test_find_objects test/test_find_objects.py)
  ament_add_pytest_test(test_face_object test/test_face_object.py)
  ament_add_pytest_test(test_approach_object test/test_approach_object.py)
  ament_add_pytest_test(test_pick_up test/test_pick_up.py)
  ament_add_pytest_test(test_status_leds test/test_status_leds.py)
endif()

ament_package()
