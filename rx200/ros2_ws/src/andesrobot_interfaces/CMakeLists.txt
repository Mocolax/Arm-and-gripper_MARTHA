cmake_minimum_required(VERSION 3.8)
project(andesrobot_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(action_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Object.msg" "msg/ObjectArray.msg" "msg/GripperState.msg"
  "action/PickObject.action" "action/PlaceObject.action" "action/MoveArmToPose.action"
  DEPENDENCIES std_msgs geometry_msgs action_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
