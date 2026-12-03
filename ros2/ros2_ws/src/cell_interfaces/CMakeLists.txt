cmake_minimum_required(VERSION 3.8)
project(cell_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/AmrState.msg"
  "msg/WorkpiecePose.msg"
  "action/NavigateToStation.action"
  "action/Dock.action"
  "action/Undock.action"
  "action/TransferPart.action"
  "action/Inspect.action"
  "srv/ApplyWorkOffset.srv"
  "srv/EvaluateFeedback.srv"
  "srv/MovePart.srv"
  "srv/GetPartTruth.srv"
  DEPENDENCIES std_msgs geometry_msgs action_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
