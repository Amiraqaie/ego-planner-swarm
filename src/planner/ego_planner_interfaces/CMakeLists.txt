cmake_minimum_required(VERSION 3.8)
project(ego_planner_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/PreviewGoal.srv"
  "srv/ManageNextWaypoint.srv"
  "msg/GoalStatus.msg"
  "action/Scan360.action"
  "action/ScanYaw.action"
  DEPENDENCIES geometry_msgs nav_msgs action_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
