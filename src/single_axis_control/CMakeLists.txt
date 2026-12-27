cmake_minimum_required(VERSION 3.16)
project(single_axis_control LANGUAGES CXX)
if(APPLE)
  # Avoid re-deleting build rpaths on successive colcon installs.
  set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
  set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)
endif()

find_package(ament_cmake REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(forward_command_controller 4.43.1 EXACT REQUIRED)
find_package(joint_trajectory_controller 4.43.1 EXACT REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(robot_policy_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(trajectory_msgs REQUIRED)

find_path(MUJOCO_INCLUDE_DIR mujoco/mujoco.h REQUIRED)
find_library(MUJOCO_LIBRARY NAMES mujoco REQUIRED)
add_library(axis_mujoco STATIC src/mujoco_plant.cpp)
set_target_properties(axis_mujoco PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(axis_mujoco PUBLIC cxx_std_17)
target_include_directories(axis_mujoco PUBLIC include PRIVATE "${MUJOCO_INCLUDE_DIR}")
target_link_libraries(axis_mujoco PUBLIC "${MUJOCO_LIBRARY}")

add_library(single_axis_hardware SHARED src/hardware.cpp)
target_compile_features(single_axis_hardware PUBLIC cxx_std_17)
target_include_directories(single_axis_hardware PRIVATE include)
target_link_libraries(single_axis_hardware PRIVATE
  axis_mujoco hardware_interface::hardware_interface pluginlib::pluginlib rclcpp::rclcpp)
pluginlib_export_plugin_description_file(hardware_interface hardware.xml)

add_library(single_axis_jtc SHARED src/controller.cpp)
target_compile_features(single_axis_jtc PUBLIC cxx_std_17)
target_include_directories(single_axis_jtc PRIVATE include)
target_link_libraries(single_axis_jtc PRIVATE
  forward_command_controller::forward_command_controller
  joint_trajectory_controller::joint_trajectory_controller
  realtime_tools::realtime_tools pluginlib::pluginlib rclcpp::rclcpp
  trajectory_msgs::trajectory_msgs__rosidl_typesupport_cpp
  robot_policy_interfaces::robot_policy_interfaces__rosidl_typesupport_cpp
  std_srvs::std_srvs__rosidl_typesupport_cpp std_msgs::std_msgs__rosidl_typesupport_cpp)
pluginlib_export_plugin_description_file(controller_interface controller.xml)
install(TARGETS single_axis_hardware single_axis_jtc LIBRARY DESTINATION lib)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  add_executable(plant_test test/plant_test.cpp)
  target_compile_features(plant_test PRIVATE cxx_std_17)
  target_include_directories(plant_test PRIVATE include)
  add_test(NAME plant_dynamics COMMAND plant_test)
  add_executable(mujoco_plant_test test/mujoco_plant_test.cpp)
  target_link_libraries(mujoco_plant_test PRIVATE axis_mujoco)
  add_test(NAME mujoco_dynamics COMMAND mujoco_plant_test "${CMAKE_CURRENT_SOURCE_DIR}/config")
  add_executable(mode_test test/mode_test.cpp)
  target_include_directories(mode_test PRIVATE include)
  target_compile_features(mode_test PRIVATE cxx_std_17)
  add_test(NAME joint_modes COMMAND mode_test)
endif()
ament_package()
