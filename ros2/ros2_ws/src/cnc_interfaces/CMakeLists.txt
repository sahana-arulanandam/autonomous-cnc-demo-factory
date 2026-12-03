cmake_minimum_required(VERSION 3.8)
project(cnc_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ControllerStatus.msg"
  "msg/ProgramState.msg"
  "msg/IoState.msg"
  "srv/SetDigitalOutput.srv"
  "srv/SetWorkOffset.srv"
  "srv/SetSimInputs.srv"
  "srv/SetToolOffset.srv"
  "srv/ValidateProgram.srv"
  "srv/SetProbeSurface.srv"
  "action/RunProgram.action"
  DEPENDENCIES std_msgs action_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
