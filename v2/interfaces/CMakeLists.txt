cmake_minimum_required(VERSION 3.16)
project(robot_vla_interfaces)
if(APPLE)
  # Avoid rewriting already-installed Mach-O paths on incremental installs.
  set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
endif()
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ObservationKey.msg"
  "msg/Observation.msg"
  "msg/Action7.msg"
  "msg/ActionChunk.msg"
  DEPENDENCIES builtin_interfaces sensor_msgs
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
