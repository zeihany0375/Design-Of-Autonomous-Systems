cmake_minimum_required(VERSION 3.8)
project(mct443s_bringup)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(
  PROGRAMS scripts/run_course.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME run_course
)

ament_package()
