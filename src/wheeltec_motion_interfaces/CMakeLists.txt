cmake_minimum_required(VERSION 3.8)
project(wheeltec_motion_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(nav_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "action/ExecuteMotion.action"
  "msg/MotionStatus.msg" "msg/NavigationPath.msg" "msg/ActionHeartbeat.msg"
  DEPENDENCIES builtin_interfaces nav_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
