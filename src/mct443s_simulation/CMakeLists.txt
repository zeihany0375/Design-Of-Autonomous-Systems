cmake_minimum_required(VERSION 3.8)
project(mct443s_simulation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/sensor_measurements.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME sensor_measurements
)

install(
  PROGRAMS scripts/task1_lane_test.py scripts/task2_lane_test.py
  DESTINATION lib/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/run_course.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME run_course
)

ament_package()
