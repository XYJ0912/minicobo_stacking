cmake_minimum_required(VERSION 3.8)
project(stacking_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/PixelBlock.msg"
  "msg/PixelScene.msg"
  "msg/Target.msg"
  "msg/TableScene.msg"
  "msg/RobotState.msg"
  "action/PickPlace.action"
  DEPENDENCIES std_msgs action_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
