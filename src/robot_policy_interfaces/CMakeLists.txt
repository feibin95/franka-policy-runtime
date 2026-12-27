cmake_minimum_required(VERSION 3.16)
project(robot_policy_interfaces)
if(APPLE)
  set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
endif()
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ActionChunk.msg"
  "msg/ScheduledAction.msg"
  "msg/ObservationRequest.msg"
  "msg/PlanningObservation.msg"
  "msg/ExecutionFeedback.msg"
  "msg/TimedTrajectory.msg"
  "msg/DirectActionChunk.msg"
  "msg/DirectExecutionFeedback.msg"
  "msg/DirectPlanningObservation.msg"
  "action/MoveTo.action"
  "srv/SetMotion.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs action_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
