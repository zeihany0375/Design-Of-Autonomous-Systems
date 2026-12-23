cmake_minimum_required(VERSION 3.8)
project(amr_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LaneEstimate.msg"
  "msg/LaneInfo.msg"
  "msg/ObstacleInfo.msg"
  "msg/LaneStatus.msg"
  "msg/LaneOccupancy.msg"
  "msg/TrackState.msg"
  "msg/PathReference.msg"
  "msg/TaskState.msg"
  "msg/WheelCommand.msg"
  DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
