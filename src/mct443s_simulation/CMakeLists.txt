cmake_minimum_required(VERSION 3.8)
project(mct443s_simulation)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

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
  PROGRAMS scripts/camera_measurements.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME camera_measurements
)

install(
  PROGRAMS scripts/run_course.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME run_course
)

install(
  PROGRAMS scripts/run_course.py scripts/score_course.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
